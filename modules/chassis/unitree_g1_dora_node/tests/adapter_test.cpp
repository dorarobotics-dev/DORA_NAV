#include "g1_odometry/adapter.hpp"
#include "nav_msgs/odom_message.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace g1_odometry;
using Json = nlohmann::json;
namespace {
constexpr std::int64_t wall = 1796097600123456789LL;
constexpr std::int64_t steady = 1000000000;
Sample Valid() {
  Sample s;
  s.source_sec = 123; s.source_nanosec = 456;
  s.position = {{1.0, -2.0, 3.0}};
  s.linear_velocity = {{4.0, -5.0, 6.0}};
  s.angular_velocity = {{.1, -.2, .3}};
  s.orientation_wxyz = {{.5, .5, -.5, .5}};
  s.received_unix_ns = wall; s.received_steady_ns = steady; s.synthetic = true;
  return s;
}
MappingConfig Body() {
  MappingConfig c; c.velocity_frame = VelocityFrame::Body; return c;
}
Json Raw() {
  return {{"stamp", {{"sec", 123}, {"nanosec", 456}}},
          {"position", {1.0, -2.0, 3.0}}, {"velocity", {4.0, -5.0, 6.0}},
          {"imu_state", {{"quaternion", {.5, .5, -.5, .5}},
                         {"gyroscope", {.1, -.2, .3}}}}, {"yaw_speed", 999.0}};
}
void Check(bool ok, const char *why) { if (!ok) throw std::runtime_error(why); }
void Near(const Json &value, double expected) {
  Check(value.is_number() && std::abs(value.get<double>() - expected) < 1e-12,
        "number differs from independent expected result");
}
void Rejects(const std::function<void()> &call) {
  try { call(); } catch (const std::invalid_argument &) { return; }
  throw std::runtime_error("invalid input was accepted");
}
void BadSample(const std::function<void(Sample &)> &mutate) {
  auto s = Valid(); mutate(s); Rejects([&] { Convert(s, Body(), steady, 1); });
}
void BadRaw(const std::function<void(Json &)> &mutate) {
  auto j = Raw(); mutate(j); Rejects([&] { ReadReplaySample(j, wall, steady); });
}
} // namespace

int main() {
  int passed = 0, failed = 0;
  auto Run = [&](const char *name, const std::function<void()> &test) {
    try { test(); ++passed; }
    catch (const std::exception &e) { ++failed; std::cerr << "FAIL " << name << ": " << e.what() << '\n'; }
  };
  Run("full_xyz_flat_message_and_host_receive_clock", [] {
    auto out = Convert(Valid(), Body(), steady + 1, 7);
    Check(out.at("header") == Json({{"stamp", {{"sec", 1796097600}, {"nanosec", 123456789}}},
                                    {"frame_id", "g1_odom"}, {"seq", 7}}), "header is not host receive time/frame/sequence");
    Check(out.at("child_frame_id") == "g1_base", "child frame missing");
    Check(out.at("pose").at("position") == Json({{"x", 1.0}, {"y", -2.0}, {"z", 3.0}}), "position or flat layout changed");
    Check(out.at("pose").at("orientation") == Json({{"x", .5}, {"y", -.5}, {"z", .5}, {"w", .5}}), "wxyz mapping wrong");
    Check(out.at("twist").at("linear") == Json({{"x", 4.0}, {"y", -5.0}, {"z", 6.0}}), "body velocity changed");
    Check(out.at("twist").at("angular") == Json({{"x", .1}, {"y", -.2}, {"z", .3}}), "angular XYZ lost");
    const OdomMessage decoded = out.get<OdomMessage>();
    Check(decoded.pose.position.z == 3.0 && decoded.twist.linear.z == 6.0, "not baseline OdomMessage");
    Check(out.at("metadata") == Json({{"source_stamp", {{"sec", 123}, {"nanosec", 456}}},
                                      {"source_clock_domain", "unknown"}, {"header_stamp_role", "host_receive_unix"},
                                      {"validation_scope", "synthetic_offline"}}), "source clock or scope misrepresented");
  });
  Run("live_scope_keeps_sdk_semantics_unverified", [] {
    auto s = Valid(); s.synthetic = false;
    auto out = Convert(s, Body(), steady, 1);
    Check(out.at("metadata").at("validation_scope") == "live_sdk2_unverified", "live sample mislabeled as verified");
  });
  Run("inverse_yaw_rotation_of_odom_linear_velocity", [] {
    auto s = Valid(); s.orientation_wxyz = {{std::sqrt(.5), 0, 0, std::sqrt(.5)}};
    s.linear_velocity = {{1, 0, 2}}; auto c = Body(); c.velocity_frame = VelocityFrame::Odom;
    const auto out = Convert(s, c, steady, 1);
    Near(out.at("twist").at("linear").at("x"), 0);
    Near(out.at("twist").at("linear").at("y"), -1);
    Near(out.at("twist").at("linear").at("z"), 2);
    Near(out.at("twist").at("angular").at("x"), .1);
  });
  Run("inverse_full_3d_pitch_rotation", [] {
    auto s = Valid(); s.orientation_wxyz = {{std::sqrt(.5), 0, std::sqrt(.5), 0}};
    s.linear_velocity = {{1, 0, 0}}; auto c = Body(); c.velocity_frame = VelocityFrame::Odom;
    const auto out = Convert(s, c, steady, 1);
    Near(out.at("twist").at("linear").at("x"), 0);
    Near(out.at("twist").at("linear").at("y"), 0);
    Near(out.at("twist").at("linear").at("z"), 1);
  });
  Run("near_unit_quaternion_normalized", [] {
    auto s = Valid(); s.orientation_wxyz = {{1.005, 0, 0, 0}};
    Near(Convert(s, Body(), steady, 1).at("pose").at("orientation").at("w"), 1);
  });
  Run("unknown_velocity_frame_is_default_and_rejected", [] { Rejects([] { Convert(Valid(), MappingConfig{}, steady, 1); }); });
  Run("empty_or_blank_frames_rejected", [] {
    for (int i = 0; i < 2; ++i) {
      auto c = Body(); (i ? c.parent_frame : c.child_frame) = i ? "" : " \t";
      Rejects([&] { Convert(Valid(), c, steady, 1); });
    }
  });
  Run("equal_frames_rejected", [] { auto c = Body(); c.child_frame = c.parent_frame; Rejects([&] { Convert(Valid(), c, steady, 1); }); });
  Run("nonpositive_timeout_rejected", [] {
    for (auto timeout : {0LL, -1LL}) { auto c = Body(); c.sample_timeout_ns = timeout; Rejects([&] { Convert(Valid(), c, steady, 1); }); }
  });
  Run("negative_monotonic_now_rejected", [] { Rejects([] { Convert(Valid(), Body(), -1, 1); }); });
  Run("negative_monotonic_arrival_rejected", [] { BadSample([](Sample &s) { s.received_steady_ns = -1; }); });
  Run("future_arrival_rejected", [] { BadSample([](Sample &s) { s.received_steady_ns = steady + 1; }); });
  Run("stale_sample_rejected", [] { Rejects([] { Convert(Valid(), Body(), steady + 500000001, 1); }); });
  Run("timeout_boundary_is_accepted_without_refreshing_stamp", [] {
    auto out = Convert(Valid(), Body(), steady + 500000000, 1);
    Check(out.at("header").at("stamp").at("nanosec") == 123456789, "stale check rewrote source receive time");
  });
  Run("negative_host_receive_time_rejected", [] { BadSample([](Sample &s) { s.received_unix_ns = -1; }); });
  Run("host_receive_seconds_outside_message_type_rejected", [] { BadSample([](Sample &s) { s.received_unix_ns = 2147483648000000000LL; }); });
  Run("negative_source_seconds_rejected", [] { BadSample([](Sample &s) { s.source_sec = -1; }); });
  Run("source_nanoseconds_at_1e9_rejected", [] { BadSample([](Sample &s) { s.source_nanosec = 1000000000; }); });
  Run("zero_quaternion_rejected", [] { BadSample([](Sample &s) { s.orientation_wxyz = {{0, 0, 0, 0}}; }); });
  Run("nonunit_quaternion_rejected", [] { BadSample([](Sample &s) { s.orientation_wxyz = {{2, 0, 0, 0}}; }); });
  Run("nonfinite_position_components_rejected", [] {
    for (int i = 0; i < 3; ++i) BadSample([&](Sample &s) { s.position[i] = std::numeric_limits<double>::quiet_NaN(); });
  });
  Run("nonfinite_velocity_components_rejected", [] {
    for (int i = 0; i < 3; ++i) BadSample([&](Sample &s) { s.linear_velocity[i] = std::numeric_limits<double>::infinity(); });
  });
  Run("nonfinite_angular_velocity_components_rejected", [] {
    for (int i = 0; i < 3; ++i) BadSample([&](Sample &s) { s.angular_velocity[i] = std::numeric_limits<double>::quiet_NaN(); });
  });
  Run("nonfinite_quaternion_components_rejected", [] {
    for (int i = 0; i < 4; ++i) BadSample([&](Sample &s) { s.orientation_wxyz[i] = std::numeric_limits<double>::infinity(); });
  });
  Run("replay_reader_preserves_fields_and_declares_synthetic", [] {
    auto s = ReadReplaySample(Raw(), wall, steady);
    Check(s.synthetic && s.received_unix_ns == wall && s.received_steady_ns == steady,
          "replay scope or captured clocks changed");
    Check(s.source_sec == 123 && s.source_nanosec == 456 && s.position[2] == 3 &&
          s.linear_velocity[2] == 6 && s.orientation_wxyz[2] == -.5 && s.angular_velocity[2] == .3,
          "required replay fields not copied or yaw_speed replaced body gyro");
  });
  Run("replay_missing_required_fields_rejected", [] {
    for (const auto *key : {"stamp", "position", "velocity", "imu_state"}) BadRaw([&](Json &j) { j.erase(key); });
    for (const auto *key : {"quaternion", "gyroscope"}) BadRaw([&](Json &j) { j["imu_state"].erase(key); });
  });
  Run("replay_vector_lengths_are_exact", [] {
    BadRaw([](Json &j) { j["position"] = {1, 2}; });
    BadRaw([](Json &j) { j["velocity"] = {1, 2, 3, 4}; });
    BadRaw([](Json &j) { j["imu_state"]["quaternion"] = {1, 0, 0}; });
    BadRaw([](Json &j) { j["imu_state"]["gyroscope"] = {}; });
  });
  Run("replay_nonnumeric_or_nonfinite_values_rejected", [] {
    BadRaw([](Json &j) { j["position"][0] = "1"; });
    BadRaw([](Json &j) { j["velocity"][0] = true; });
    BadRaw([](Json &j) { j["imu_state"]["gyroscope"][0] = nullptr; });
    BadRaw([](Json &j) { j["imu_state"]["quaternion"][0] = std::numeric_limits<double>::quiet_NaN(); });
  });
  Run("replay_source_seconds_obey_sdk_int32", [] {
    BadRaw([](Json &j) { j["stamp"]["sec"] = 2147483648LL; });
    BadRaw([](Json &j) { j["stamp"]["sec"] = -1; });
    BadRaw([](Json &j) { j["stamp"]["sec"] = 1.5; });
  });
  Run("replay_source_nanoseconds_are_bounded_integer", [] {
    BadRaw([](Json &j) { j["stamp"]["nanosec"] = 1000000000; });
    BadRaw([](Json &j) { j["stamp"]["nanosec"] = -1; });
    BadRaw([](Json &j) { j["stamp"]["nanosec"] = .5; });
  });
  Run("replay_wrong_root_or_stamp_type_rejected", [] {
    BadRaw([](Json &j) { j = Json::array(); });
    BadRaw([](Json &j) { j["stamp"] = "not-a-clock"; });
  });
  Run("replay_invalid_receive_clocks_rejected", [] {
    Rejects([] { ReadReplaySample(Raw(), -1, steady); });
    Rejects([] { ReadReplaySample(Raw(), wall, -1); });
    Rejects([] { ReadReplaySample(Raw(), 2147483648000000000LL, steady); });
  });
  Run("clock_zero_and_final_int32_second_boundaries_valid", [] {
    auto s = Valid(); s.received_unix_ns = 0; s.received_steady_ns = 0; s.source_sec = 0; s.source_nanosec = 0;
    Check(Convert(s, Body(), 0, 0).at("header").at("stamp") == Json({{"sec", 0}, {"nanosec", 0}}), "zero clock boundary rejected");
    s.received_unix_ns = 2147483647999999999LL; s.source_sec = 2147483647; s.source_nanosec = 999999999;
    Check(Convert(s, Body(), 0, 0).at("header").at("stamp") == Json({{"sec", 2147483647}, {"nanosec", 999999999}}), "int32 final valid second rejected");
  });
  Run("replay_zero_quaternion_is_not_a_valid_default", [] {
    BadRaw([](Json &j) { j["imu_state"]["quaternion"] = {0, 0, 0, 0}; });
  });
  Run("derived_rotation_overflow_rejected", [] {
    auto s = Valid(); const double v = std::numeric_limits<double>::max();
    s.orientation_wxyz = {{std::cos(.39269908169872414), 0, 0, std::sin(.39269908169872414)}};
    s.linear_velocity = {{v, v, 0}}; auto c = Body(); c.velocity_frame = VelocityFrame::Odom;
    Rejects([&] { Convert(s, c, steady, 1); });
  });
  std::cout << "g1_odometry adapter tests: passed=" << passed << " failed=" << failed << '\n';
  return failed ? 1 : 0;
}
