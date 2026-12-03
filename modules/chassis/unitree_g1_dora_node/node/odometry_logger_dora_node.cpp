extern "C" {
#include "node_api.h"
}
#include "nav_msgs/odom_message.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>

int main(int argc, char **argv) {
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "Odometry receiver: input Odometry, optional status.\n"
                 "Prints JSONL; ODOMETRY_LOG_FILE additionally records received odometry.\n";
    return 0;
  }
  if (argc != 1) return 2;
  void *context = nullptr;
  try {
    std::ofstream file;
    if (const char *path = std::getenv("ODOMETRY_LOG_FILE")) {
      file.open(path);
      if (!file) throw std::runtime_error("cannot open ODOMETRY_LOG_FILE");
    }
    context = init_dora_context_from_env();
    if (!context) throw std::runtime_error("Dora context unavailable");
    while (void *raw_event = dora_next_event(context)) {
      const auto event = std::unique_ptr<void, decltype(&free_dora_event)>(raw_event, free_dora_event);
      const auto type = read_dora_event_type(raw_event);
      if (type == DoraEventType_Stop) break;
      if (type == DoraEventType_Error) throw std::runtime_error("Dora event stream error");
      if (type != DoraEventType_Input) continue;
      char *id = nullptr, *data = nullptr; std::size_t id_size = 0, size = 0;
      read_dora_input_id(raw_event, &id, &id_size);
      read_dora_input_data(raw_event, &data, &size);
      const std::string port(id, id_size);
      const auto value = nlohmann::json::parse(data, data + size);
      if (port == "Odometry") {
        (void)value.get<OdomMessage>();
        const auto text = value.dump();
        std::cout << text << std::endl;
        if (file.is_open()) { file << text << '\n'; file.flush(); if (!file) throw std::runtime_error("odometry log write failed"); }
      } else if (port == "status") std::cerr << "g1_status: " << value.dump() << '\n';
    }
    free_dora_context(context);
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "odometry_logger: " << error.what() << '\n';
    if (context) free_dora_context(context);
    return 1;
  }
}
