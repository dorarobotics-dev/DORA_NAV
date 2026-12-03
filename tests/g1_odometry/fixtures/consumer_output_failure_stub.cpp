// C API fault injection only. Link this with the real production node/main and
// component instead of libDora. No control algorithm is implemented here.
extern "C" {
#include "node_api.h"
}

#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

namespace {
using Json = nlohmann::json;

struct Event {
  DoraEventType type;
  std::string id;
  std::string data;
};

struct Context {
  std::vector<Event> events;
  std::size_t cursor = 0;
  bool nonzero_command = false;
  bool failure_reported = false;
};

Json State() {
  const std::int64_t ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count() - 1000000;
  return {
      {"header", {{"seq", 1}, {"frame_id", "g1_odom"},
                   {"stamp", {{"sec", ns / 1000000000}, {"nanosec", ns % 1000000000}}}}},
      {"child_frame_id", "g1_base"},
      {"pose", {{"position", {{"x", 1.0}, {"y", 2.0}, {"z", 0.8}}},
                 {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}, {"w", 1.0}}}}},
      {"twist", {{"linear", {{"x", 0.2}, {"y", 0.0}, {"z", 0.0}}},
                  {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}}}},
      {"metadata", {{"source_stamp", {{"sec", 123}, {"nanosec", 1}}},
                     {"source_clock_domain", "unknown"}, {"header_stamp_role", "host_receive_unix"},
                     {"validation_scope", "synthetic_offline"}}}};
}
} // namespace

extern "C" {
void *init_dora_context_from_env() {
  auto *context = new Context;
  const Json path = {{"header", {{"frame_id", "g1_odom"}}},
                     {"poses", Json::array({{{"x", 0}, {"y", 2}}, {{"x", 4}, {"y", 2}}})}};
  context->events = {{DoraEventType_Input, "path", path.dump()},
                     {DoraEventType_Input, "navigation_state", State().dump()},
                     {DoraEventType_Input, "timer", "{}"},
                     {DoraEventType_Stop, "", ""}};
  return context;
}

void free_dora_context(void *context) { delete static_cast<Context *>(context); }

void *dora_next_event(void *raw_context) {
  auto *context = static_cast<Context *>(raw_context);
  if (context->cursor == context->events.size()) return nullptr;
  return new Event(context->events[context->cursor++]);
}

void free_dora_event(void *event) { delete static_cast<Event *>(event); }

DoraEventType read_dora_event_type(void *event) { return static_cast<Event *>(event)->type; }

void read_dora_input_id(void *event, char **out_ptr, std::size_t *out_len) {
  auto &id = static_cast<Event *>(event)->id;
  *out_ptr = id.data();
  *out_len = id.size();
}

void read_dora_input_data(void *event, char **out_ptr, std::size_t *out_len) {
  auto &data = static_cast<Event *>(event)->data;
  *out_ptr = data.data();
  *out_len = data.size();
}

unsigned long long read_dora_input_timestamp(void *) { return 0; }

int dora_send_output(void *raw_context, const char *id_ptr, std::size_t id_len,
                     const char *data_ptr, std::size_t data_len) {
  auto *context = static_cast<Context *>(raw_context);
  const std::string port(id_ptr, id_len);
  if (port == "cmd_vel") {
    try {
      const Json command = Json::parse(data_ptr, data_ptr + data_len);
      const auto &linear = command.at("linear").at("x");
      const auto &angular = command.at("angular").at("z");
      if (!linear.is_number() || !angular.is_number()) return 2;
      const double v = linear.get<double>(), w = angular.get<double>();
      if (!std::isfinite(v) || !std::isfinite(w)) return 2;
      context->nonzero_command = context->nonzero_command || v != 0.0 || w != 0.0;
      std::cout << "fault_cmd:" << command.dump() << std::endl;
      return 0;
    } catch (const std::exception &error) {
      std::cerr << "fault_stub_error:" << error.what() << std::endl;
      return 2;
    }
  }
  if (port == "status" && context->nonzero_command) {
    if (!context->failure_reported) {
      std::cout << "fault_status_failure" << std::endl;
      context->failure_reported = true;
    }
    return 1;
  }
  return 0;
}

int dora_log(void *, const char *, std::size_t, const char *, std::size_t) { return 0; }
} // extern "C"
