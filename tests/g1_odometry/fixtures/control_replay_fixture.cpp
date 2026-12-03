// Synthetic offline graph fixtures. No Unitree SDK or robot motion interface.
extern "C" {
#include "node_api.h"
}

#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
using Json = nlohmann::json;

double CommandNumber(const Json &value, const char *name) {
  if (!value.is_number())
    throw std::runtime_error(std::string("cmd_vel ") + name + " must be numeric (not bool)");
  const double number = value.get<double>();
  if (!std::isfinite(number))
    throw std::runtime_error(std::string("cmd_vel ") + name + " must be finite");
  return number;
}

void ValidateCommand(const Json &value) {
  (void)CommandNumber(value.at("linear").at("x"), "linear.x");
  (void)CommandNumber(value.at("angular").at("z"), "angular.z");
}

void SendPath(void *context) {
  const Json path = {
      {"header", {{"frame_id", "g1_odom"}}},
      {"poses", Json::array({{{"x", 0}, {"y", 2}}, {{"x", 4}, {"y", 2}}})}};
  std::string port = "path";
  std::string bytes = path.dump();
  const int result = dora_send_output(context, port.data(), port.size(), bytes.data(), bytes.size());
  if (result != 0)
    throw std::runtime_error("dora_send_output(path) failed: " + std::to_string(result));
  std::cout << "control_replay_fixture: published synthetic path once" << std::endl;
}

std::int64_t UnixNanoseconds() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}
} // namespace

int main(int argc, char **argv) {
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "Synthetic offline fixture; no SDK, robot, or arrival acceptance.\n"
                 "--path: input tick; publish one path; wait for Stop/InputClosed.\n"
                 "--sink: inputs cmd_vel/status; require CONTROL_REPLAY_LOG_FILE.\n";
    return 0;
  }
  if (argc != 2 || (std::string(argv[1]) != "--path" && std::string(argv[1]) != "--sink")) {
    std::cerr << "usage: g1_control_replay_fixture --path|--sink\n";
    return 2;
  }
  const bool is_path = std::string(argv[1]) == "--path";
  void *context = nullptr;
  try {
    std::ofstream file;
    if (!is_path) {
      const char *path = std::getenv("CONTROL_REPLAY_LOG_FILE");
      if (!path || !*path)
        throw std::runtime_error("--sink requires CONTROL_REPLAY_LOG_FILE");
      file.open(path, std::ios::out | std::ios::trunc);
      if (!file) throw std::runtime_error("cannot open CONTROL_REPLAY_LOG_FILE");
    }
    context = init_dora_context_from_env();
    if (!context) throw std::runtime_error("Dora context unavailable");
    bool sent = false;
    std::size_t commands = 0, statuses = 0;
    while (void *raw_event = dora_next_event(context)) {
      const std::unique_ptr<void, decltype(&free_dora_event)> event(raw_event, free_dora_event);
      const auto type = read_dora_event_type(raw_event);
      if (type == DoraEventType_Stop || type == DoraEventType_InputClosed) break;
      if (type == DoraEventType_Error) throw std::runtime_error("Dora event stream error");
      if (type != DoraEventType_Input) continue;
      char *id = nullptr, *data = nullptr;
      std::size_t id_size = 0, data_size = 0;
      read_dora_input_id(raw_event, &id, &id_size);
      const std::string port(id, id_size);
      if (is_path) {
        if (port == "tick" && !sent) {
          SendPath(context);
          sent = true;
        }
        continue;
      }
      if (port != "cmd_vel" && port != "status") continue;
      read_dora_input_data(raw_event, &data, &data_size);
      if (!data || data_size == 0) throw std::runtime_error("empty sink input on " + port);
      const Json value = Json::parse(data, data + data_size);
      if (port == "cmd_vel") {
        ValidateCommand(value);
        ++commands;
      } else {
        ++statuses;
      }
      const std::string line = Json{{"port", port}, {"data", value},
                                    {"received_unix_ns", UnixNanoseconds()}}.dump();
      file << line << '\n';
      file.flush();
      if (!file) throw std::runtime_error("CONTROL_REPLAY_LOG_FILE write/flush failed");
      std::cout << line << std::endl;
    }
    if (file.is_open()) {
      file.close();
      if (!file) throw std::runtime_error("CONTROL_REPLAY_LOG_FILE close failed");
    }
    free_dora_context(context);
    context = nullptr;
    std::cout << "control_replay_fixture: commands=" << commands
              << " statuses=" << statuses << " path_sent=" << sent << std::endl;
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "control_replay_fixture: " << error.what() << '\n';
    if (context) free_dora_context(context);
    return 1;
  }
}
