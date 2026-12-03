#pragma once

#include <array>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>

namespace g1_odometry {
enum class VelocityFrame { Unknown, Body, Odom };

// Plain snapshot of the explicitly configured source. Frame/topic semantics
// must be established by the deployment; this type makes no G1 firmware claim.
struct Sample {
  std::int32_t source_sec = 0;
  std::uint32_t source_nanosec = 0;
  std::array<double, 3> position{};
  std::array<double, 3> linear_velocity{};
  std::array<double, 3> angular_velocity{};
  std::array<double, 4> orientation_wxyz{};
  std::int64_t received_unix_ns = 0;
  std::int64_t received_steady_ns = 0;
  bool synthetic = false;
};

struct MappingConfig {
  std::string parent_frame = "g1_odom";
  std::string child_frame = "g1_base";
  VelocityFrame velocity_frame = VelocityFrame::Unknown;
  std::int64_t sample_timeout_ns = 500000000;
};

// Emits the repository's flat OdomMessage JSON or throws std::invalid_argument.
// Header time is host receipt time; source clock is explicitly unknown.
nlohmann::json Convert(const Sample &sample, const MappingConfig &config,
                       std::int64_t now_steady_ns, std::uint32_t seq);

// SDK-shaped replay JSON is synthetic evidence, never live G1 acceptance.
// Gyroscope vectors are declared body-frame by this replay contract.
Sample ReadReplaySample(const nlohmann::json &raw, std::int64_t wall_ns,
                        std::int64_t steady_ns);
} // namespace g1_odometry
