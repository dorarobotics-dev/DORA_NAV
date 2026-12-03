#pragma once

#include "pure_pursuit/pure_pursuit_component.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace pure_pursuit {
namespace odometry_guard_detail {
using Json = nlohmann::json;
constexpr std::int64_t kBillion = 1000000000;
constexpr std::int64_t kMaxTimeoutNs = 60000000000;

inline bool Blank(const std::string& value) {
  return std::all_of(value.begin(), value.end(), [](unsigned char c) { return std::isspace(c); });
}
inline const Json& Object(const Json& value) {
  if (!value.is_object()) throw std::invalid_argument("expected object");
  return value;
}
inline std::string Text(const Json& value) {
  if (!value.is_string()) throw std::invalid_argument("expected nonblank string");
  auto result = value.get<std::string>();
  if (Blank(result)) throw std::invalid_argument("expected nonblank string");
  return result;
}
inline double Number(const Json& value) {
  if (!value.is_number()) throw std::invalid_argument("expected finite number, not bool");
  const double number = value.get<double>();
  if (!std::isfinite(number)) throw std::invalid_argument("nonfinite state component");
  return number;
}
inline std::uint64_t Integer(const Json& value, std::uint64_t maximum) {
  if (!value.is_number_integer() ||
      (!value.is_number_unsigned() && value.get<std::int64_t>() < 0))
    throw std::invalid_argument("expected nonnegative integer");
  const auto result = value.get<std::uint64_t>();
  if (result > maximum) throw std::invalid_argument("integer outside message range");
  return result;
}
inline std::int64_t Stamp(const Json& value) {
  const auto& object = Object(value);
  const auto sec = Integer(object.at("sec"), std::numeric_limits<std::int32_t>::max());
  const auto ns = Integer(object.at("nanosec"), kBillion - 1);
  // The nonnegative int32 seconds bound makes multiplication and addition safe.
  return static_cast<std::int64_t>(sec) * kBillion + static_cast<std::int64_t>(ns);
}
inline void Vector3(const Json& value) {
  const auto& object = Object(value);
  for (const auto* key : {"x", "y", "z"}) (void)Number(object.at(key));
}
inline void ValidateConfig(const std::string& parent, const std::string& child,
                           std::int64_t timeout_ns, const std::vector<std::string>& scopes) {
  if (Blank(parent) || Blank(child) || parent == child)
    throw std::invalid_argument("parent and child frames must be nonblank and different");
  if (timeout_ns <= 0 || timeout_ns > kMaxTimeoutNs)
    throw std::invalid_argument("timeout must be positive and at most 60000 ms");
  if (scopes.empty() || std::any_of(scopes.begin(), scopes.end(), Blank))
    throw std::invalid_argument("allowed validation scopes must be nonempty and nonblank");
}
}  // namespace odometry_guard_detail

struct OdometryGuardConfig {
  std::string parent_frame;
  std::string child_frame;
  std::int64_t timeout_ns;
  std::vector<std::string> allowed_scopes;

  static OdometryGuardConfig FromJson(const nlohmann::json& value) {
    using namespace odometry_guard_detail;
    try {
      const auto& object = Object(value);
      const std::vector<std::string> keys = {"expected_frame_id", "expected_child_frame_id",
                                           "max_age_ms", "allowed_validation_scopes"};
      for (auto it = object.begin(); it != object.end(); ++it)
        if (std::find(keys.begin(), keys.end(), it.key()) == keys.end())
          throw std::invalid_argument("unknown state config key: " + it.key());
      OdometryGuardConfig config;
      config.parent_frame = Text(object.at("expected_frame_id"));
      config.child_frame = Text(object.at("expected_child_frame_id"));
      const double ms = Number(object.at("max_age_ms"));
      if (ms <= 0 || ms > 60000)
        throw std::invalid_argument("max_age_ms must be positive and at most 60000");
      const long double ns = static_cast<long double>(ms) * 1000000;
      if (ns < 1 || ns > kMaxTimeoutNs)
        throw std::invalid_argument("max_age_ms outside supported nanosecond resolution");
      config.timeout_ns = static_cast<std::int64_t>(ns);
      const auto& scopes = object.at("allowed_validation_scopes");
      if (!scopes.is_array()) throw std::invalid_argument("allowed_validation_scopes must be an array");
      for (const auto& scope : scopes) config.allowed_scopes.push_back(Text(scope));
      ValidateConfig(config.parent_frame, config.child_frame, config.timeout_ns, config.allowed_scopes);
      return config;
    } catch (const nlohmann::json::exception& error) {
      throw std::invalid_argument(std::string("invalid state config: ") + error.what());
    }
  }
};

struct GuardedOdometry {
  Pose2D pose;
  double vx = 0;
  std::uint32_t seq = 0;
  std::int64_t source_stamp_ns = 0;
};

class OdometryGuard {
 public:
  explicit OdometryGuard(OdometryGuardConfig config) : config_(std::move(config)) {
    odometry_guard_detail::ValidateConfig(config_.parent_frame, config_.child_frame,
                                         config_.timeout_ns, config_.allowed_scopes);
  }

  bool Accept(const nlohmann::json& value, std::int64_t now_wall_ns, std::int64_t now_steady_ns) {
    using namespace odometry_guard_detail;
    if (restart_required_) { Invalidate("source clock domain changed; consumer restart required"); return false; }
    if (!ObserveSteady(now_steady_ns)) return false;
    try {
      if (now_wall_ns < 0) throw std::invalid_argument("negative wall receive clock");
      const auto& object = Object(value);
      const auto& header = Object(object.at("header"));
      if (Text(header.at("frame_id")) != config_.parent_frame ||
          Text(object.at("child_frame_id")) != config_.child_frame)
        throw std::invalid_argument("odometry frame mismatch");
      const auto header_stamp = Stamp(header.at("stamp"));
      if (header_stamp > now_wall_ns) throw std::invalid_argument("future host receive stamp");
      const auto initial_age = now_wall_ns - header_stamp;
      if (initial_age > config_.timeout_ns) throw std::invalid_argument("host receive stamp timeout");

      GuardedOdometry next;
      next.seq = static_cast<std::uint32_t>(Integer(header.at("seq"), std::numeric_limits<std::uint32_t>::max()));
      const auto& pose = Object(object.at("pose"));
      const auto& position = pose.at("position");
      Vector3(position);
      next.pose.x = Number(position.at("x")); next.pose.y = Number(position.at("y"));
      const auto& orientation = Object(pose.at("orientation"));
      double x = Number(orientation.at("x")), y = Number(orientation.at("y")),
             z = Number(orientation.at("z")), w = Number(orientation.at("w"));
      const double norm = std::hypot(std::hypot(x, y), std::hypot(z, w));
      if (!std::isfinite(norm) || norm == 0 || std::abs(norm - 1.0) > 0.01)
        throw std::invalid_argument("invalid quaternion norm");
      x /= norm; y /= norm; z /= norm; w /= norm;
      next.pose.yaw = std::atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z));
      const auto& twist = Object(object.at("twist"));
      Vector3(twist.at("linear")); Vector3(twist.at("angular"));
      next.vx = Number(twist.at("linear").at("x"));

      const auto& metadata = Object(object.at("metadata"));
      next.source_stamp_ns = Stamp(metadata.at("source_stamp"));
      const auto domain = Text(metadata.at("source_clock_domain"));
      if (Text(metadata.at("header_stamp_role")) != "host_receive_unix")
        throw std::invalid_argument("unsupported header stamp role");
      const auto scope = Text(metadata.at("validation_scope"));
      if (std::find(config_.allowed_scopes.begin(), config_.allowed_scopes.end(), scope) == config_.allowed_scopes.end())
        throw std::invalid_argument("validation scope not allowed");

      // Compare source times only within the first successfully accepted domain.
      // Malformed candidates cannot select a domain or advance accepted counters.
      if (has_accepted_ && domain != source_clock_domain_) {
        restart_required_ = true;
        throw std::invalid_argument("source clock domain changed; consumer restart required");
      }
      if (has_accepted_ && (next.seq <= state_.seq || next.source_stamp_ns <= state_.source_stamp_ns))
        throw std::invalid_argument("sequence and source stamp must each strictly increase");

      state_ = next;
      source_clock_domain_ = domain;
      has_accepted_ = true;
      receive_steady_ns_ = now_steady_ns;
      initial_age_ns_ = initial_age;
      ready_ = true;
      reason_ = "valid odometry";
      return true;
    } catch (const nlohmann::json::exception& error) {
      Invalidate(std::string("invalid odometry: ") + error.what());
    } catch (const std::invalid_argument& error) {
      Invalidate(error.what());
    }
    return false;
  }

  void AcceptStatus(const nlohmann::json& value) {
    using namespace odometry_guard_detail;
    try {
      const auto& object = Object(value);
      const auto status = Text(object.at("state"));
      for (const auto* key : {"reason", "source"})
        if (object.contains(key)) (void)Text(object.at(key));
      if (object.contains("received_unix_ns"))
        (void)Integer(object.at("received_unix_ns"), std::numeric_limits<std::int64_t>::max());
      for (const auto* key : {"published", "rejected"})
        if (object.contains(key)) (void)Integer(object.at(key), std::numeric_limits<std::uint64_t>::max());
      if (object.contains("contract_verified_on_g1") && !object.at("contract_verified_on_g1").is_boolean())
        throw std::invalid_argument("contract_verified_on_g1 must be bool");
      if (status == "valid") return;  // Status cannot arm or refresh feedback.
      if (status == "waiting" || status == "invalid" || status == "stale" || status == "eof" || status == "stopped") {
        Invalidate("source status " + status);
        return;
      }
      throw std::invalid_argument("unknown source state: " + status);
    } catch (const nlohmann::json::exception& error) {
      Invalidate(std::string("malformed source status: ") + error.what());
    } catch (const std::invalid_argument& error) {
      Invalidate(std::string("malformed source status: ") + error.what());
    }
  }

  void Invalidate(const std::string& reason) {
    ready_ = false;
    reason_ = reason.empty() ? "invalid odometry" : reason;
  }

  bool Ready(std::int64_t now_steady_ns) {
    if (restart_required_) { Invalidate("source clock domain changed; consumer restart required"); return false; }
    if (!ObserveSteady(now_steady_ns) || !ready_) return false;
    // Both times are nonnegative and monotonically ordered. Subtract remaining
    // lifetime instead of adding initial age to elapsed time (which can overflow).
    if (now_steady_ns - receive_steady_ns_ > config_.timeout_ns - initial_age_ns_) {
      Invalidate("stale odometry timeout"); return false;
    }
    return true;
  }

  // State is the last accepted atomic sample; consumers must call Ready first.
  const GuardedOdometry& state() const { return state_; }
  const std::string& reason() const { return reason_; }
  const OdometryGuardConfig& config() const { return config_; }

 private:
  bool ObserveSteady(std::int64_t now_ns) {
    if (now_ns < 0 || (has_clock_ && now_ns < last_steady_ns_)) {
      Invalidate("negative or backwards monotonic clock"); return false;
    }
    has_clock_ = true;
    last_steady_ns_ = now_ns;
    return true;
  }
  OdometryGuardConfig config_;
  GuardedOdometry state_{};
  bool ready_ = false;
  bool has_accepted_ = false;
  bool has_clock_ = false;
  bool restart_required_ = false;
  std::int64_t initial_age_ns_ = 0;
  std::int64_t receive_steady_ns_ = 0;
  std::int64_t last_steady_ns_ = 0;
  std::string source_clock_domain_;
  std::string reason_ = "waiting for odometry";
};
}  // namespace pure_pursuit
