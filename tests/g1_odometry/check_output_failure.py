#!/usr/bin/env python3
"""Check real production node behavior with consumer_output_failure_stub.cpp.

The injected status-send failure follows an actual nonzero cmd_vel. The node must
attempt a final zero command and exit 1. This test does not link native libDora.
"""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--node", required=True, type=Path, help="production node linked with fault stub, not libDora")
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", type=Path, help="optional new evidence directory")
    args = parser.parse_args()
    node, config = args.node.resolve(), args.config.resolve()
    if not node.is_file() or not os.access(node, os.X_OK):
        parser.error("--node must be an executable file")
    if not config.is_file():
        parser.error("--config must be an existing guard configuration")
    output = args.output.resolve() if args.output else Path(tempfile.mkdtemp(prefix="consumer-output-failure-"))
    if args.output:
        output.mkdir(parents=True, exist_ok=False)
    result = {"scope": "synthetic_offline_production_node_C_API_fault_injection", "passed": False,
              "node": str(node), "config": str(config)}
    try:
        env = {key: value for key, value in os.environ.items() if not key.startswith("DORA_")}
        completed = subprocess.run([str(node), "--state-config", str(config)], env=env,
                                   capture_output=True, text=True, timeout=5)
        (output / "process.log").write_text(completed.stdout + completed.stderr)
        commands, failures = [], []
        for index, line in enumerate(completed.stdout.splitlines()):
            if line.startswith("fault_cmd:"):
                command = json.loads(line[len("fault_cmd:"):])
                v, w = command["linear"]["x"], command["angular"]["z"]
                if not number(v) or not number(w):
                    raise AssertionError("nonfinite/nonnumeric command")
                commands.append({"line": index, "linear_x": v, "angular_z": w})
            elif line == "fault_status_failure":
                failures.append(index)
        result.update(node_exit=completed.returncode, commands=commands,
                      failure_markers=failures)
        if completed.returncode != 1:
            raise AssertionError("node must exit 1 for injected output failure")
        if len(failures) != 1:
            raise AssertionError("status failure was not injected exactly once after motion")
        if not any(row["line"] < failures[0] and (row["linear_x"] != 0 or row["angular_z"] != 0)
                   for row in commands):
            raise AssertionError("test never exercised an actual nonzero command")
        after = [row for row in commands if row["line"] > failures[0]]
        if not after or any(row["linear_x"] != 0 or row["angular_z"] != 0 for row in after):
            raise AssertionError("status output failure left the last command nonzero; expected best-effort zero")
        result["passed"] = True
    except Exception as error:
        result["error"] = "%s: %s" % (type(error).__name__, error)
    (output / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(("PASS" if result["passed"] else "FAIL") + " consumer_output_failure" +
          ("" if result["passed"] else ": " + result["error"]))
    print("EVIDENCE " + str(output))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
