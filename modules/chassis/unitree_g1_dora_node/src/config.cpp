#include "g1_odometry/config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <initializer_list>
#include <set>
#include <stdexcept>
#include <string>

namespace g1_odometry {
namespace {

[[noreturn]] void Invalid(const std::string& field, const std::string& reason) {
  throw std::invalid_argument(field + ": " + reason);
}

// YAML maps permit duplicates; accepting them would make a typo dependent on
// the parser's lookup order. Validate before using operator[].
void CheckMap(const YAML::Node& node, const std::string& field,
              std::initializer_list<const char*> allowed) {
  if (!node.IsDefined() || !node.IsMap()) Invalid(field, "must be a YAML map");
  std::set<std::string> seen;
  for (const auto& entry : node) {
    if (!entry.first.IsScalar()) Invalid(field, "keys must be scalar strings");
    const auto key = entry.first.as<std::string>();
    if (!seen.insert(key).second) Invalid(field + "." + key, "duplicate key");
    if (std::none_of(allowed.begin(), allowed.end(),
                     [&](const char* item) { return key == item; })) {
      Invalid(field + "." + key, "unknown key");
    }
  }
}

std::string Text(const YAML::Node& node, const std::string& field) {
  if (!node.IsDefined()) Invalid(field, "is required");
  if (!node.IsScalar()) Invalid(field, "must be a nonblank scalar string");
  const auto value = node.as<std::string>();
  if (value.empty() || std::all_of(value.begin(), value.end(), [](unsigned char c) {
        return std::isspace(c) != 0;
      })) {
    Invalid(field, "must not be blank");
  }
  return value;
}

std::int64_t Duration(const YAML::Node& node, const std::string& field,
                      double minimum, bool minimum_inclusive) {
  if (!node.IsScalar()) Invalid(field, "must be a finite number of seconds");
  double seconds;
  try { seconds = node.as<double>(); }
  catch (const YAML::Exception&) { Invalid(field, "must be a finite number of seconds"); }
  if (!std::isfinite(seconds) || seconds > 60.0 ||
      (minimum_inclusive ? seconds < minimum : seconds <= minimum)) {
    Invalid(field, minimum_inclusive ? "must be finite and between 0.001 and 60 seconds"
                                    : "must be finite, positive and at most 60 seconds");
  }
  const double nanoseconds = seconds * 1000000000.0;
  if (nanoseconds < 1.0) Invalid(field, "must be at least one nanosecond");
  return std::llround(nanoseconds);
}

std::uint32_t Domain(const YAML::Node& node) {
  constexpr const char* field = "sdk2.domain_id";
  if (!node.IsScalar()) Invalid(field, "must be an integer from 0 to 232");
  long long value;
  try { value = node.as<long long>(); }
  catch (const YAML::Exception&) { Invalid(field, "must be an integer from 0 to 232"); }
  if (value < 0 || value > 232) Invalid(field, "must be an integer from 0 to 232");
  return static_cast<std::uint32_t>(value);
}

}  // namespace

NodeConfig LoadConfig(const std::filesystem::path& path) {
  try {
    const auto root = YAML::LoadFile(path.string());
    CheckMap(root, "root", {"source", "frame_id", "child_frame_id", "velocity_frame",
                            "sample_timeout_s", "replay", "sdk2"});
    NodeConfig config;
    const auto source = Text(root["source"], "source");
    if (source == "replay") config.source = SourceMode::Replay;
    else if (source == "sdk2") config.source = SourceMode::Sdk2;
    else Invalid("source", "must be replay or sdk2");

    const auto velocity_frame = Text(root["velocity_frame"], "velocity_frame");
    if (velocity_frame == "body") config.mapping.velocity_frame = VelocityFrame::Body;
    else if (velocity_frame == "odom") config.mapping.velocity_frame = VelocityFrame::Odom;
    else Invalid("velocity_frame", "must be explicitly set to body or odom");

    if (root["frame_id"].IsDefined()) {
      config.mapping.parent_frame = Text(root["frame_id"], "frame_id");
    }
    if (root["child_frame_id"].IsDefined()) {
      config.mapping.child_frame = Text(root["child_frame_id"], "child_frame_id");
    }
    if (config.mapping.parent_frame == config.mapping.child_frame) {
      Invalid("frame_id and child_frame_id", "must differ");
    }
    if (root["sample_timeout_s"].IsDefined()) {
      config.mapping.sample_timeout_ns = Duration(root["sample_timeout_s"], "sample_timeout_s", 0.0, false);
    }

    if (config.source == SourceMode::Replay) {
      const auto replay = root["replay"];
      CheckMap(replay, "replay", {"file", "period_s"});
      const auto file = std::filesystem::path(Text(replay["file"], "replay.file"));
      config.replay_file = (file.is_absolute() ? file : std::filesystem::absolute(path).parent_path() / file)
                               .lexically_normal();
      if (replay["period_s"].IsDefined()) {
        config.replay_period_ns = Duration(replay["period_s"], "replay.period_s", 0.001, true);
      }
    } else {
      const auto sdk2 = root["sdk2"];
      CheckMap(sdk2, "sdk2", {"topic", "network_interface", "domain_id"});
      config.sdk2.topic = Text(sdk2["topic"], "sdk2.topic");
      config.sdk2.network_interface = Text(sdk2["network_interface"], "sdk2.network_interface");
      if (sdk2["domain_id"].IsDefined()) config.sdk2.domain_id = Domain(sdk2["domain_id"]);
    }
    return config;
  } catch (const YAML::Exception& error) {
    throw std::invalid_argument("YAML configuration " + path.string() + ": " + error.what());
  } catch (const std::filesystem::filesystem_error& error) {
    throw std::invalid_argument("configuration path " + path.string() + ": " + error.what());
  }
}

}  // namespace g1_odometry
