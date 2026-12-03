#include "g1_odometry/config.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>

using namespace g1_odometry;
namespace fs = std::filesystem;

namespace {
void Check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

struct Fixture {
  fs::path directory;
  fs::path config;
  Fixture() {
    static unsigned sequence = 0;
    directory = fs::temp_directory_path() /
        ("g1_config_test_" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()) +
         "_" + std::to_string(++sequence));
    fs::create_directories(directory / "config");
    config = directory / "config" / "node.yaml";
  }
  ~Fixture() { std::error_code ignored; fs::remove_all(directory, ignored); }
  NodeConfig Load(const std::string& text) const {
    { std::ofstream out(config); out << text; if (!out) throw std::runtime_error("cannot write fixture"); }
    return LoadConfig(config);
  }
};

std::string Replay(const std::string& extra = "") {
  return "source: replay\nvelocity_frame: body\nreplay:\n  file: ../samples.jsonl\n" + extra;
}
std::string Sdk(const std::string& extra = "") {
  return "source: sdk2\nvelocity_frame: odom\nsdk2:\n  topic: rt/explicit_sport_state\n  network_interface: enp2s0\n" + extra;
}
void Rejects(const std::string& text, const std::string& field) {
  Fixture f;
  try { f.Load(text); }
  catch (const std::invalid_argument& error) {
    Check(std::string(error.what()).find(field) != std::string::npos,
          "diagnostic does not identify invalid field");
    return;
  }
  throw std::runtime_error("invalid configuration was accepted");
}
}  // namespace

int main() {
  int passed = 0, failed = 0;
  auto Run = [&](const char* name, const std::function<void()>& test) {
    try { test(); ++passed; }
    catch (const std::exception& error) {
      ++failed;
      std::cerr << "FAIL " << name << ": " << error.what() << '\n';
    }
  };

  Run("replay_defaults_and_config_relative_file", [] {
    Fixture f; const auto c = f.Load(Replay());
    Check(c.source == SourceMode::Replay, "wrong source");
    Check(c.mapping.parent_frame == "g1_odom" && c.mapping.child_frame == "g1_base", "wrong default frames");
    Check(c.mapping.velocity_frame == VelocityFrame::Body, "body frame not selected");
    Check(c.mapping.sample_timeout_ns == 500000000, "wrong default timeout");
    Check(c.replay_period_ns == 100000000, "wrong default replay period");
    Check(c.replay_file == (f.directory / "samples.jsonl"), "replay path not relative to config directory");
  });
  Run("replay_absolute_file_preserved", [] {
    Fixture f; const auto c = f.Load("source: replay\nvelocity_frame: body\nreplay:\n  file: /tmp/g1-samples.jsonl\n");
    Check(c.replay_file == fs::path("/tmp/g1-samples.jsonl"), "absolute replay path changed");
  });
  Run("explicit_mapping_and_seconds_to_nanoseconds", [] {
    Fixture f; const auto c = f.Load(Replay("  period_s: 0.125\nframe_id: map\nchild_frame_id: torso\nsample_timeout_s: 1.25\n"));
    Check(c.mapping.parent_frame == "map" && c.mapping.child_frame == "torso", "custom frame IDs ignored");
    Check(c.mapping.sample_timeout_ns == 1250000000 && c.replay_period_ns == 125000000, "duration conversion incorrect");
  });
  Run("sdk_mode_requires_explicit_topic_and_interface", [] {
    Fixture f; const auto c = f.Load(Sdk());
    Check(c.source == SourceMode::Sdk2 && c.mapping.velocity_frame == VelocityFrame::Odom, "SDK mode or velocity frame incorrect");
    Check(c.sdk2.topic == "rt/explicit_sport_state" && c.sdk2.network_interface == "enp2s0", "SDK source settings changed");
    Check(c.sdk2.domain_id == 0, "SDK domain default incorrect");
  });
  Run("sdk_domain_upper_boundary_accepted", [] {
    Fixture f; Check(f.Load(Sdk("  domain_id: 232\n")).sdk2.domain_id == 232, "domain upper boundary rejected");
  });
  Run("duration_boundaries_accepted", [] {
    Fixture f;
    auto c = f.Load(Replay("  period_s: 0.001\nsample_timeout_s: 0.000000001\n"));
    Check(c.replay_period_ns == 1000000 && c.mapping.sample_timeout_ns == 1, "minimum duration rejected");
    c = f.Load(Replay("  period_s: 60\nsample_timeout_s: 60\n"));
    Check(c.replay_period_ns == 60000000000LL && c.mapping.sample_timeout_ns == 60000000000LL, "maximum duration rejected");
  });
  Run("inactive_sdk_values_are_not_validated", [] {
    Fixture f;
    Check(f.Load(Replay("sdk2:\n  domain_id: -1\n  topic: ''\n")).source == SourceMode::Replay, "inactive SDK branch affected replay");
  });
  Run("inactive_replay_values_are_not_validated", [] {
    Fixture f;
    Check(f.Load(Sdk("replay:\n  file: ''\n  period_s: .nan\n")).source == SourceMode::Sdk2, "inactive replay branch affected SDK");
  });
  Run("source_is_required", [] { Rejects("velocity_frame: body\nreplay: {file: x}\n", "source"); });
  Run("source_unknown_rejected", [] { Rejects("source: ros\nvelocity_frame: body\n", "source"); });
  Run("source_non_scalar_rejected", [] { Rejects("source: [replay]\nvelocity_frame: body\n", "source"); });
  Run("velocity_frame_is_required", [] { Rejects("source: replay\nreplay: {file: x}\n", "velocity_frame"); });
  Run("unknown_velocity_frame_never_guessed", [] { Rejects("source: sdk2\nvelocity_frame: unknown\n", "velocity_frame"); });
  Run("invalid_velocity_frame_rejected", [] { Rejects("source: replay\nvelocity_frame: world\n", "velocity_frame"); });
  Run("blank_frame_ids_rejected", [] {
    Rejects(Replay("frame_id: ''\n"), "frame_id");
    Rejects(Replay("child_frame_id: '   '\n"), "child_frame_id");
  });
  Run("equal_frame_ids_rejected", [] { Rejects(Replay("frame_id: robot\nchild_frame_id: robot\n"), "frame"); });
  Run("mapping_frame_non_scalar_rejected", [] { Rejects(Replay("frame_id: [map]\n"), "frame_id"); });
  Run("timeout_nonpositive_or_too_large_rejected", [] {
    for (const auto* value : {"0", "-0.1", "60.0001"}) Rejects(Replay(std::string("sample_timeout_s: ") + value + "\n"), "sample_timeout_s");
  });
  Run("timeout_nonfinite_nonnumeric_and_subnanosecond_rejected", [] {
    for (const auto* value : {".nan", ".inf", "-.inf", "invalid", "0.0000000001"}) Rejects(Replay(std::string("sample_timeout_s: ") + value + "\n"), "sample_timeout_s");
  });
  Run("replay_section_and_file_required", [] {
    Rejects("source: replay\nvelocity_frame: body\n", "replay");
    Rejects("source: replay\nvelocity_frame: body\nreplay: {}\n", "file");
    Rejects("source: replay\nvelocity_frame: body\nreplay: {file: '  '}\n", "file");
  });
  Run("replay_period_outside_range_rejected", [] {
    for (const auto* value : {"0", "-1", "0.0009999", "60.001"}) Rejects(Replay(std::string("  period_s: ") + value + "\n"), "period_s");
  });
  Run("replay_period_nonfinite_or_nonnumeric_rejected", [] {
    for (const auto* value : {".nan", ".inf", "-.inf", "slow", "[]"}) Rejects(Replay(std::string("  period_s: ") + value + "\n"), "period_s");
  });
  Run("sdk_section_required", [] { Rejects("source: sdk2\nvelocity_frame: body\n", "sdk2"); });
  Run("sdk_topic_required_and_nonblank", [] {
    Rejects("source: sdk2\nvelocity_frame: body\nsdk2: {network_interface: eth0}\n", "topic");
    Rejects("source: sdk2\nvelocity_frame: body\nsdk2: {topic: '', network_interface: eth0}\n", "topic");
  });
  Run("sdk_interface_required_and_nonblank", [] {
    Rejects("source: sdk2\nvelocity_frame: body\nsdk2: {topic: rt/test}\n", "network_interface");
    Rejects("source: sdk2\nvelocity_frame: body\nsdk2: {topic: rt/test, network_interface: '  '}\n", "network_interface");
  });
  Run("sdk_domain_range_and_integer_required", [] {
    for (const auto* value : {"-1", "233", "1.5", "true", "abc", "999999999999999999999"}) Rejects(Sdk(std::string("  domain_id: ") + value + "\n"), "domain_id");
  });
  Run("root_map_required", [] {
    Rejects("[]\n", "root"); Rejects("scalar\n", "root"); Rejects("\n", "root");
  });
  Run("active_sections_must_be_maps", [] {
    Rejects("source: replay\nvelocity_frame: body\nreplay: [file]\n", "replay");
    Rejects("source: sdk2\nvelocity_frame: body\nsdk2: ''\n", "sdk2");
  });
  Run("root_typo_rejected", [] { Rejects(Replay("sample_timout_s: 0.5\n"), "sample_timout_s"); });
  Run("replay_typo_rejected", [] { Rejects(Replay("  peroid_s: 0.1\n"), "peroid_s"); });
  Run("sdk_typo_rejected", [] { Rejects(Sdk("  domain: 0\n"), "domain"); });
  Run("duplicate_root_key_rejected", [] { Rejects(Replay("source: sdk2\n"), "source"); });
  Run("duplicate_replay_key_rejected", [] { Rejects(Replay("  file: other.jsonl\n"), "file"); });
  Run("duplicate_sdk_key_rejected", [] { Rejects(Sdk("  network_interface: other0\n"), "network_interface"); });
  Run("yaml_parse_errors_are_invalid_argument", [] { Rejects("source: [\n", "YAML"); });
  Run("missing_file_is_invalid_argument_with_path", [] {
    Fixture f;
    try { LoadConfig(f.config); }
    catch (const std::invalid_argument& error) {
      Check(std::string(error.what()).find("node.yaml") != std::string::npos, "missing file diagnostic omits path");
      return;
    }
    throw std::runtime_error("missing file accepted");
  });
  std::cout << "g1_odometry config tests: passed=" << passed << " failed=" << failed << '\n';
  return failed ? 1 : 0;
}
