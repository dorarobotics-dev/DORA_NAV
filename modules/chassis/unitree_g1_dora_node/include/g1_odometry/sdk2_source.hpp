#pragma once

#include "g1_odometry/adapter.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace g1_odometry {

class SampleSource {
 public:
  virtual ~SampleSource() = default;
  virtual std::optional<Sample> Take() = 0;
  virtual void Stop() noexcept = 0;
};

struct Sdk2Settings {
  std::string topic;
  std::string network_interface;
  std::uint32_t domain_id = 0;
};

// Receives the official unitree_go SportModeState_ schema. The caller must
// explicitly configure and verify its topic and frame semantics for the robot.
std::unique_ptr<SampleSource> OpenSdk2Source(const Sdk2Settings& settings);

}  // namespace g1_odometry
