#pragma once

#include "g1_odometry/adapter.hpp"
#include "g1_odometry/sdk2_source.hpp"

#include <cstdint>
#include <filesystem>

namespace g1_odometry {

enum class SourceMode { Replay, Sdk2 };

struct NodeConfig {
  MappingConfig mapping;
  SourceMode source = SourceMode::Replay;
  std::filesystem::path replay_file;
  std::int64_t replay_period_ns = 100000000;
  Sdk2Settings sdk2;
};

// Paths in replay.file are resolved relative to the configuration file.
// Invalid configuration, including YAML errors, throws std::invalid_argument.
NodeConfig LoadConfig(const std::filesystem::path& path);

}  // namespace g1_odometry
