extern "C" {
#include "node_api.h"
}
#include "g1_odometry/config.hpp"
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <string>

namespace {
using namespace g1_odometry;
using Json = nlohmann::json;
struct OutputError : std::runtime_error { using std::runtime_error::runtime_error; };
std::int64_t Wall() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}
std::int64_t Steady() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
void Send(void *context, const std::string &port, const Json &value) {
  const auto text = value.dump();
  if (dora_send_output(context, port.data(), port.size(), text.data(), text.size()) != 0)
    throw OutputError("Dora output failed: " + port);
}
void Status(void *context, const char *state, const std::string &reason, bool replay,
            std::uint32_t published, std::uint64_t rejected) {
  Send(context, "status", {{"state", state}, {"reason", reason},
       {"source", replay ? "replay" : "sdk2"}, {"published", published},
       {"rejected", rejected}, {"received_unix_ns", Wall()},
       {"contract_verified_on_g1", false}});
}
std::filesystem::path Arguments(int argc, char **argv) {
  if (argc == 3 && std::string(argv[1]) == "--config") return argv[2];
  if (argc != 1) throw std::invalid_argument("expected --config FILE; use --help");
  if (const char *path = std::getenv("G1_ODOMETRY_CONFIG_FILE"))
    if (*path) return path;
  throw std::invalid_argument("supply --config FILE or G1_ODOMETRY_CONFIG_FILE");
}
}
int main(int argc, char **argv) {
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "G1 read-only odometry: --config FILE\n"
                 "Sources: replay, or official SDK2 when enabled at build time.\n"
                 "Output: Odometry (existing flat OdomMessage), status. No motion API.\n";
    return 0;
  }
  void *context = nullptr;
  std::unique_ptr<g1_odometry::SampleSource> sdk;
  try {
    const auto config = g1_odometry::LoadConfig(Arguments(argc, argv));
    const bool replay = config.source == g1_odometry::SourceMode::Replay;
#ifndef G1_WITH_UNITREE_SDK2
    if (!replay) throw std::runtime_error("SDK2 input is not built; enable G1_WITH_UNITREE_SDK2");
#endif
    std::ifstream file;
    if (replay) {
      file.open(config.replay_file);
      if (!file) throw std::runtime_error("cannot open replay file: " + config.replay_file.string());
    }
    context = init_dora_context_from_env();
    if (!context) throw std::runtime_error("Dora 1.1 context is unavailable");
#ifdef G1_WITH_UNITREE_SDK2
    if (!replay) sdk = g1_odometry::OpenSdk2Source(config.sdk2);
#endif
    std::uint32_t published = 0;
    std::uint64_t rejected = 0;
    std::int64_t next_replay = 0, last_received = -1;
    std::optional<std::int64_t> last_source_stamp;
    bool eof = false;
    std::string previous_state;
    auto status = [&](const char *state, const std::string &reason) {
      const std::string key = std::string(state) + ":" + reason;
      if (key != previous_state) {
        Status(context, state, reason, replay, published, rejected);
        previous_state = key;
      }
    };
    status("waiting", "no_sample_received");
    while (void *raw_event = dora_next_event(context)) {
      const auto event = std::unique_ptr<void, decltype(&free_dora_event)>(raw_event, free_dora_event);
      const auto type = read_dora_event_type(raw_event);
      if (type == DoraEventType_Stop || type == DoraEventType_InputClosed) break;
      if (type == DoraEventType_Error) throw std::runtime_error("Dora event stream error");
      if (type != DoraEventType_Input) continue;
      char *id = nullptr; std::size_t length = 0;
      read_dora_input_id(raw_event, &id, &length);
      if (std::string(id, length) != "tick") continue;
      const auto now = Steady();
      std::optional<g1_odometry::Sample> sample;
      std::optional<Json> message;
      std::int64_t source_stamp = 0;
      try {
        if (replay && !eof && now >= next_replay) {
          next_replay = now + config.replay_period_ns;
          std::string line;
          while (std::getline(file, line) && line.find_first_not_of(" \t\r") == std::string::npos) {}
          if (!file && line.empty()) { eof = true; status("eof", "replay_complete"); }
          else {
            if (line.size() > 65536) throw std::invalid_argument("replay record exceeds 64 KiB");
            sample = g1_odometry::ReadReplaySample(Json::parse(line), Wall(), Steady());
          }
        } else if (!replay && sdk) sample = sdk->Take();
        if (sample) {
          message = g1_odometry::Convert(*sample, config.mapping, Steady(), published);
          source_stamp = static_cast<std::int64_t>(sample->source_sec) * 1000000000 + sample->source_nanosec;
          if (last_source_stamp && source_stamp <= *last_source_stamp)
            throw std::invalid_argument("duplicate or out-of-order source stamp; restart node after source clock reset");
        } else if (!eof && last_received >= 0 && now - last_received > config.mapping.sample_timeout_ns)
          status("stale", "no_fresh_sample");
      } catch (const OutputError &) {
        throw;
      } catch (const std::exception &error) {
        message.reset();
        ++rejected;
        last_received = -1;
        status("invalid", error.what());
      }
      // Transport failures are fatal; never relabel an undelivered valid sample
      // as an input error or continue silently without downstream odometry.
      if (message) {
        Send(context, "Odometry", *message);
        last_source_stamp = source_stamp;
        last_received = sample->received_steady_ns;
        ++published;
        status("valid", replay ? "synthetic_replay_sample" : "sdk2_sample_unverified_g1_contract");
      }
    }
    if (sdk) sdk->Stop();
    Status(context, "stopped", "Dora_stop_or_input_closed", replay, published, rejected);
    free_dora_context(context);
    return 0;
  } catch (const std::exception &error) {
    if (sdk) sdk->Stop();
    std::cerr << "g1_odometry: " << error.what() << '\n';
    if (context) free_dora_context(context);
    return 1;
  }
}
