#!/usr/bin/env python3
"""Exercise the real guarded Pure Pursuit node through native Dora test events.

Synthetic offline evidence only: no SDK, hardware, G1 model, or arrival claim.
Every safety window requires actual zero cmd_vel records; an empty output stream
cannot pass. --output must name a new directory. All raw evidence is preserved.
"""

import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time


PATH = {"header": {"frame_id": "g1_odom"},
        "poses": [{"x": 0, "y": 2}, {"x": 4, "y": 2}]}
BENT_PATH = {"header": {"frame_id": "g1_odom"},
             "poses": [{"x": 1.0, "y": 2.0}, {"x": 1.8, "y": 2.2},
                       {"x": 2.8, "y": 2.3}, {"x": 4.0, "y": 2.8}]}
CASE_NAMES = ("missing_expired", "fresh_then_timeout", "source_invalid",
              "source_order", "invalid_path", "source_eof", "legacy_ignored", "velocity_used")
VALID_STATES = {"ready", "active", "blocked", "waiting", "goal_reached", "stopped"}
EPSILON = 1e-9


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def encode_event(offset, port, payload=None, raw=None):
    text = raw if raw is not None else json.dumps(payload, separators=(",", ":"), allow_nan=False)
    return {"time_offset_secs": offset, "type": "Input", "id": port,
            "data_type": "UInt8", "data": list(text.encode("utf-8"))}


def stamp(ns):
    sec, nanosec = divmod(ns, 1_000_000_000)
    return {"sec": sec, "nanosec": nanosec}


def state(base_ns, offset, seq=1, source=1, expired=False, poison=False, vx=0.2):
    # Native C API scheduler offsets start after initialization. Backdate 50ms
    # so a scheduled state is never in the future, while allowing startup cost.
    host_ns = base_ns + round((offset - 0.05) * 1_000_000_000)
    if expired:
        host_ns -= 2_000_000_000
    return {
        "header": {"seq": seq, "stamp": stamp(host_ns), "frame_id": "g1_odom"},
        "child_frame_id": "g1_base",
        "pose": {"position": {"x": 3.8 if poison else 1.0,
                               "y": 9.0 if poison else 2.0, "z": 0.8},
                 "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
        "twist": {"linear": {"x": 5.0 if poison else vx, "y": 0.0, "z": 0.0},
                  "angular": {"x": 0.0, "y": 0.0, "z": 0.0}},
        "metadata": {"source_stamp": {"sec": 123, "nanosec": source},
                     "source_clock_domain": "unknown",
                     "header_stamp_role": "host_receive_unix",
                     "validation_scope": "synthetic_offline"},
    }


def source_status(value, received_ns):
    return {"state": value, "reason": "synthetic_replay_" + value, "source": "replay",
            "published": 1, "rejected": int(value == "invalid"),
            "received_unix_ns": received_ns,
            "contract_verified_on_g1": False}


def make_events(name, base_ns):
    events = []

    def send(at, port, value=None, raw=None):
        events.append(encode_event(at, port, value, raw))

    def sample(at, seq=1, source=1, **kwargs):
        send(at, "navigation_state", state(base_ns, at, seq, source, **kwargs))

    def status(at, value="valid"):
        send(at, "state_status", source_status(value, base_ns + round((at - 0.05) * 1_000_000_000)))

    def ticks(*offsets):
        for at in offsets:
            send(at, "timer", {})

    send(0.03, "path", BENT_PATH if name == "velocity_used" else PATH)
    status(0.05)

    if name == "missing_expired":
        ticks(0.08, 0.15)
        sample(0.20, expired=True)
        ticks(0.23, 0.32)
        stop = 0.40
    elif name == "fresh_then_timeout":
        sample(0.08)
        ticks(0.10, 0.20, 0.30, 0.80, 0.90)
        status(0.95)
        ticks(1.00, 1.08)
        stop = 1.16
    elif name == "source_invalid":
        sample(0.08)
        ticks(0.10)
        status(0.16, "invalid")
        ticks(0.20)
        status(0.24)
        ticks(0.27)
        sample(0.32, seq=2, source=2)
        ticks(0.35, 0.40)
        stop = 0.48
    elif name == "source_order":
        sample(0.08, seq=10, source=100)
        ticks(0.10)
        # Each rejection carries an otherwise tempting later counter. A later
        # valid candidate reuses that counter to catch poisoned watermarks.
        sample(0.16, seq=10, source=101, poison=True)  # duplicate sequence
        ticks(0.20)
        sample(0.24, seq=11, source=101)
        ticks(0.27)
        sample(0.32, seq=99, source=100, poison=True)  # old source
        ticks(0.35)
        sample(0.40, seq=12, source=102)
        ticks(0.43)
        sample(0.48, seq=11, source=200, poison=True)  # old sequence
        ticks(0.51)
        sample(0.56, seq=13, source=103)
        ticks(0.59)
        sample(0.64, seq=14, source=103, poison=True)  # duplicate source
        ticks(0.67)
        sample(0.72, seq=14, source=104)
        ticks(0.75)
        stop = 0.83
    elif name == "invalid_path":
        sample(0.08)
        ticks(0.10)
        send(0.16, "path", {"header": {"frame_id": "g1_odom"}, "poses": []})
        ticks(0.20)
        sample(0.23, seq=2, source=2)
        ticks(0.26)
        send(0.30, "path", PATH)
        sample(0.33, seq=3, source=3)
        ticks(0.36)
        wrong = copy.deepcopy(PATH)
        wrong["header"]["frame_id"] = "map"
        send(0.42, "path", wrong)
        ticks(0.46)
        sample(0.49, seq=4, source=4)
        ticks(0.52)
        send(0.56, "path", PATH)
        sample(0.59, seq=5, source=5)
        ticks(0.62)
        send(0.68, "path", raw='{"header":')
        ticks(0.72)
        sample(0.75, seq=6, source=6)
        ticks(0.78)
        send(0.82, "path", PATH)
        sample(0.85, seq=7, source=7)
        ticks(0.88)
        stop = 0.96
    elif name == "source_eof":
        sample(0.08)
        ticks(0.10)
        status(0.16, "eof")
        ticks(0.20)
        status(0.24)
        ticks(0.27, 0.35, 0.60)
        stop = 0.68
    elif name == "legacy_ignored":
        initial = state(base_ns, 0.06)
        send(0.06, "pose", {"pose": initial["pose"]})
        send(0.07, "Odometry", {"twist": initial["twist"]})
        ticks(0.09)
        sample(0.14)
        ticks(0.17, 0.20)
        poison = state(base_ns, 0.24, poison=True)
        poison["pose"]["position"] = {"x": 4.0, "y": 2.0, "z": 0.8}
        send(0.24, "pose", {"pose": poison["pose"]})
        send(0.25, "Odometry", {"twist": poison["twist"]})
        ticks(0.28, 0.32)
        stop = 0.40
    elif name == "velocity_used":
        sample(0.08, vx=0.2)
        ticks(0.10, 0.12)
        sample(0.18, seq=2, source=2, vx=1.5)
        ticks(0.21, 0.24)
        stop = 0.32
    else:
        raise ValueError(name)
    events.sort(key=lambda item: item["time_offset_secs"])
    events.append({"time_offset_secs": stop, "type": "Stop"})
    return events


def decode_outputs(path):
    require(path.is_file(), "native Dora created no output file")
    rows = []
    for number, line in enumerate(path.read_text().splitlines(), 1):
        raw = json.loads(line)
        require(raw.get("data_type") == "UInt8", "output line %d is not UInt8" % number)
        when = raw.get("time_offset_secs")
        require(finite_number(when) and when >= 0, "invalid native HLC time offset")
        value = json.loads(bytes(raw["data"]).decode("utf-8"))
        rows.append({"index": number - 1, "port": raw["id"], "data": value,
                     "time_offset_secs": when})
    require(rows, "native Dora output stream is empty")
    return rows


def check_case(name, rows):
    commands, statuses = [], []
    for row in rows:
        data = row["data"]
        if row["port"] == "cmd_vel":
            v, w = data["linear"]["x"], data["angular"]["z"]
            require(finite_number(v) and finite_number(w), "cmd_vel must contain finite numeric v,w")
            commands.append(row)
        elif row["port"] == "status":
            require(data.get("state") in VALID_STATES, "unexpected consumer state: " + repr(data))
            require(isinstance(data.get("reason"), str), "status reason must be text")
            require("last_accepted_state" in data, "status lacks last_accepted_state")
            accepted = data["last_accepted_state"]
            if accepted is not None:
                require(isinstance(accepted["seq"], int) and not isinstance(accepted["seq"], bool),
                        "accepted seq must be an integer")
                expected_vx = 1.5 if name == "velocity_used" and accepted["seq"] == 2 else 0.2
                for actual, expected in ((accepted["pose"]["x"], 1.0),
                                         (accepted["pose"]["y"], 2.0),
                                         (accepted["pose"]["yaw"], 0.0),
                                         (accepted["vx"], expected_vx)):
                    require(finite_number(actual) and abs(actual - expected) < EPSILON,
                            "rejected/legacy state contaminated accepted pose or vx: " + repr(accepted))
            statuses.append(row)

    def is_zero(row):
        return (abs(row["data"]["linear"]["x"]) <= EPSILON and
                abs(row["data"]["angular"]["z"]) <= EPSILON)

    def zero(selected, label):
        require(selected, "expected real zero cmd_vel: " + label)
        require(all(is_zero(row) for row in selected), "unsafe nonzero command: " + label + repr(selected))

    def ready_segment(seq, moving=True, minimum=1):
        matches = [row for row in statuses if row["data"]["state"] == "ready" and
                   row["data"]["last_accepted_state"]["seq"] == seq]
        require(len(matches) == 1, "expected one ready transition for seq %d" % seq)
        begin = matches[0]["index"]
        boundary = next((row for row in statuses if row["index"] > begin and
                         row["data"]["state"] in {"ready", "blocked", "waiting", "stopped"}), None)
        end = boundary["index"] if boundary else len(rows)
        selected = [row for row in commands if begin < row["index"] < end]
        # haltGuard emits its zero immediately before blocked/stopped; that
        # command belongs to the stop transition, after the active interval.
        if moving and boundary and boundary["data"]["state"] in {"blocked", "waiting", "stopped"}:
            require(selected and selected[-1]["index"] == end - 1 and is_zero(selected[-1]),
                    "stop/wait transition lacks adjacent zero cmd_vel")
            selected = selected[:-1]
        require(len(selected) >= minimum, "insufficient real commands after ready seq %d: %r" % (seq, selected))
        if moving:
            require(all(row["data"]["linear"]["x"] > EPSILON for row in selected),
                    "ready seq %d did not command forward movement: %r" % (seq, selected))
        else:
            zero(selected, "path still invalid after ready seq %d" % seq)
        return selected

    def blocked_reason(fragment):
        matches = [row for row in statuses if row["data"]["state"] == "blocked" and
                   fragment in row["data"]["reason"].lower()]
        require(matches, "expected blocked status reason containing " + repr(fragment))
        return matches

    require(commands, "no real cmd_vel outputs")
    require(statuses, "no consumer status outputs")
    # Native test metadata uses HLC timestamps, not callback/send elapsed time.
    # Establish stop causality by the emitted command/status sequence instead.
    for blocked in (row for row in statuses if row["data"]["state"] == "blocked"):
        index = blocked["index"]
        require(index > 0 and rows[index - 1]["port"] == "cmd_vel" and is_zero(rows[index - 1]),
                "blocked transition must immediately follow a real zero cmd_vel")
        end = next((row["index"] for row in statuses if row["index"] > index and
                    row["data"]["state"] == "ready"), len(rows))
        zero([rows[index - 1]] + [row for row in commands if index < row["index"] < end],
             "blocked until next validated state")
    require(rows[-1]["port"] == "status" and rows[-1]["data"]["state"] == "stopped",
            "native Stop must finish with consumer stopped status")
    require(len(rows) >= 2 and rows[-2]["port"] == "cmd_vel" and is_zero(rows[-2]),
            "native Stop must emit final zero immediately before stopped status")

    if name == "missing_expired":
        zero(commands, "missing/expired state")
        require(len(commands) >= 5, "missing/expired timers and final stop must issue real zero")
        require(not any(row["data"]["last_accepted_state"] is not None for row in statuses),
                "expired state was accepted")
    elif name == "fresh_then_timeout":
        ready_segment(1)
        stale = blocked_reason("stale")[0]
        zero([row for row in commands if row["index"] > stale["index"]], "stale and valid-only cannot revive")
        require(len([row for row in commands if row["index"] > stale["index"]]) >= 4,
                "stale/valid-only timers and final stop must keep issuing zero")
    elif name == "source_invalid":
        ready_segment(1)
        ready_segment(2, minimum=2)
        blocked_reason("invalid")
    elif name == "source_order":
        for seq in (10, 11, 12, 13, 14):
            ready_segment(seq)
        rejected = [row for row in statuses if row["data"]["state"] == "blocked" and
                    row["data"]["last_accepted_state"] is not None]
        require(len(rejected) == 4, "four bad candidates must each block control")
    elif name == "invalid_path":
        for seq in (1, 3, 5, 7):
            ready_segment(seq)
        for seq in (2, 4, 6):
            ready_segment(seq, moving=False)
        require(len(blocked_reason("path")) == 3, "all three bad path updates must stop control")
    elif name == "source_eof":
        ready_segment(1)
        eof = blocked_reason("eof")[0]
        after = [row for row in commands if row["index"] > eof["index"]]
        zero(after, "EOF and valid-only cannot revive")
        require(len(after) >= 5, "EOF timers and final stop must keep issuing zero")
    elif name == "legacy_ignored":
        ready = next((row for row in statuses if row["data"]["state"] == "ready"), None)
        require(ready is not None, "guarded state never became ready")
        zero([row for row in commands if row["index"] < ready["index"]], "legacy pair cannot enable control")
        ready_segment(1, minimum=4)
    elif name == "velocity_used":
        slow = ready_segment(1, minimum=2)
        fast = ready_segment(2, minimum=2)
        # Same pose/path, only vx changes. On the bent path both commands turn
        # left, and the larger lookahead from vx=1.5 reduces turning magnitude.
        slow_w, fast_w = slow[0]["data"]["angular"]["z"], fast[0]["data"]["angular"]["z"]
        require(0.0 < fast_w < slow_w and slow_w - fast_w > 0.01,
                "changing accepted vx must alter curved-path steering: slow=%r fast=%r" % (slow_w, fast_w))

    expected = {"missing_expired": [], "fresh_then_timeout": [1],
                "source_invalid": [1, 2], "source_order": [10, 11, 12, 13, 14],
                "invalid_path": [1, 2, 3, 4, 5, 6, 7],
                "source_eof": [1], "legacy_ignored": [1], "velocity_used": [1, 2]}[name]
    seen = []
    for row in statuses:
        accepted = row["data"]["last_accepted_state"]
        if accepted is not None and (not seen or seen[-1] != accepted["seq"]):
            seen.append(accepted["seq"])
    require(seen == expected, "accepted sequence changed incorrectly: got %r, expected %r" % (seen, expected))
    return {"commands": len(commands), "statuses": len(statuses), "accepted_sequences": seen,
            "assertion_basis": "production_cmd_status_causal_order"}


def sha256(path):
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest() if hasattr(hashlib, "file_digest") else hashlib.sha256(handle.read()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--node", required=True, type=Path, help="real pure_pursuit_dora_node binary")
    parser.add_argument("--config", required=True, type=Path, help="guard config JSON with max_age_ms=500")
    parser.add_argument("--output", required=True, type=Path, help="new evidence directory (must not exist)")
    parser.add_argument("--case", action="append", choices=CASE_NAMES, help="run selected case(s), default all eight")
    args = parser.parse_args()
    node, config, output = args.node.resolve(), args.config.resolve(), args.output.resolve()
    if not node.is_file() or not os.access(node, os.X_OK):
        parser.error("--node must be an executable file")
    if not config.is_file():
        parser.error("--config must be a JSON file")
    actual_config = json.loads(config.read_text())
    require(actual_config == {"expected_frame_id": "g1_odom", "expected_child_frame_id": "g1_base",
                              "max_age_ms": 500, "allowed_validation_scopes": ["synthetic_offline"]},
            "this timing regression requires the documented 500ms synthetic guard config")
    output.mkdir(parents=True, exist_ok=False)
    (output / "config.json").write_text(config.read_text())
    summary = {"scope": "synthetic_offline_native_Dora_C_API", "node": str(node),
               "node_sha256": sha256(node), "config_sha256": sha256(config), "cases": []}
    for name in args.case or CASE_NAMES:
        folder = output / name
        folder.mkdir()
        result = {"case": name, "passed": False}
        try:
            # Generate host stamps immediately before writing and launching this
            # particular native scheduler, never once for the whole test suite.
            events = make_events(name, time.time_ns())
            inputs = folder / "inputs.json"
            outputs = folder / "outputs.jsonl"
            inputs.write_text(json.dumps({"id": "pure_pursuit", "outputs": ["cmd_vel", "status"],
                                          "events": events}, separators=(",", ":")) + "\n")
            env = {key: value for key, value in os.environ.items() if not key.startswith("DORA_")}
            env.update(DORA_TEST_WITH_INPUTS=str(inputs), DORA_TEST_WRITE_OUTPUTS_TO=str(outputs))
            completed = subprocess.run([str(node), "--state-config", str(config)], env=env,
                                       capture_output=True, text=True, timeout=12)
            (folder / "process.log").write_text(completed.stdout + completed.stderr)
            result["exit_code"] = completed.returncode
            require(completed.returncode == 0, "native node exited %d; see process.log" % completed.returncode)
            rows = decode_outputs(outputs)
            (folder / "decoded.jsonl").write_text("".join(json.dumps(row, allow_nan=False) + "\n" for row in rows))
            result.update(check_case(name, rows))
            result["passed"] = True
        except subprocess.TimeoutExpired as error:
            result["error"] = "native node exceeded 12s timeout"
            (folder / "process.log").write_bytes((error.stdout or b"") + (error.stderr or b""))
        except Exception as error:
            result["error"] = "%s: %s" % (type(error).__name__, error)
        (folder / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        summary["cases"].append(result)
        print(("PASS " if result["passed"] else "FAIL ") + name +
              ("" if result["passed"] else ": " + result["error"]), flush=True)
    summary["passed"] = all(case["passed"] for case in summary["cases"])
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print("EVIDENCE " + str(output))
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
