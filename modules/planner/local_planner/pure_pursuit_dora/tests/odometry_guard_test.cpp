#include "pure_pursuit/odometry_guard.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using Json = nlohmann::json;
using pure_pursuit::OdometryGuard;
using pure_pursuit::OdometryGuardConfig;
constexpr std::int64_t wall = 100000000000;
constexpr std::int64_t steady = 1000000000;
constexpr std::int64_t age = 40000000;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}
OdometryGuardConfig Config() {
  return {"odom", "base_link", 100000000, {"synthetic_offline"}};
}
Json ConfigJson() {
  return {{"expected_frame_id", "odom"}, {"expected_child_frame_id", "base_link"},
          {"max_age_ms", 100}, {"allowed_validation_scopes", {"synthetic_offline"}}};
}
Json Sample(std::uint32_t seq = 1, std::int64_t source_sec = 7) {
  return {{"header", {{"stamp", {{"sec", 100}, {"nanosec", 0}}},
                       {"seq", seq}, {"frame_id", "odom"}}},
          {"child_frame_id", "base_link"},
          {"pose", {{"position", {{"x", 1.25}, {"y", -2.5}, {"z", 0.75}}},
                    {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}, {"w", 1.0}}}}},
          {"twist", {{"linear", {{"x", -0.2}, {"y", 0.3}, {"z", 0.4}}},
                     {"angular", {{"x", 0.5}, {"y", 0.6}, {"z", 0.7}}}}},
          {"metadata", {{"source_stamp", {{"sec", source_sec}, {"nanosec", 123}}},
                        {"source_clock_domain", "unknown"},
                        {"header_stamp_role", "host_receive_unix"},
                        {"validation_scope", "synthetic_offline"}}}};
}
void InvalidConfig(const Json& json) {
  bool rejected = false;
  try { (void)OdometryGuardConfig::FromJson(json); }
  catch (const std::invalid_argument&) { rejected = true; }
  Check(rejected, "configuration must throw invalid_argument");
}
void InvalidCandidate(const Json& candidate) {
  OdometryGuard guard(Config());
  Check(guard.Accept(Sample(), wall + age, steady), "baseline rejected");
  Check(!guard.Accept(candidate, wall + age, steady + 10), "bad candidate accepted");
  Check(!guard.Ready(steady + 10), "bad candidate retained readiness");
  Check(!guard.reason().empty(), "missing rejection reason");
  Check(guard.state().seq == 1 && guard.state().pose.x == 1.25 && guard.state().vx == -0.2,
        "rejected candidate modified accepted atomic state");
  Check(guard.Accept(Sample(2, 8), wall + age, steady + 20), "bad candidate poisoned watermarks");
}
using Test = std::pair<std::string, std::function<void()>>;
}  // namespace

int main() {
  std::vector<Test> tests;
  const auto add = [&](std::string name, std::function<void()> run) {
    tests.emplace_back(std::move(name), std::move(run));
  };
  add("fresh sample atomically exposes pose and body velocity without status prerequisite", [] {
    OdometryGuard guard(Config());
    Check(!guard.Ready(steady) && !guard.reason().empty(), "initial waiting state wrong");
    Check(guard.Accept(Sample(), wall + age, steady), "fresh sample rejected");
    Check(guard.Ready(steady), "accepted state not ready");
    const auto& s = guard.state();
    Check(s.pose.x == 1.25 && s.pose.y == -2.5 && s.pose.yaw == 0 && s.vx == -0.2 &&
          s.seq == 1 && s.source_stamp_ns == 7000000123, "atomic state mapped incorrectly");
  });
  add("config derives nanoseconds from positive fractional milliseconds", [] {
    auto json = ConfigJson(); json["max_age_ms"] = 0.125;
    auto config = OdometryGuardConfig::FromJson(json);
    Check(config.timeout_ns == 125000 && config.parent_frame == "odom" &&
          config.child_frame == "base_link" && config.allowed_scopes ==
              std::vector<std::string>{"synthetic_offline"}, "config mapping incorrect");
    OdometryGuard guard(config);
    Check(guard.config().timeout_ns == 125000, "guard config changed");
    json["max_age_ms"] = 60000;
    Check(OdometryGuardConfig::FromJson(json).timeout_ns == 60000000000, "max timeout wrong");
  });
  for (const auto& key : {"expected_frame_id", "expected_child_frame_id", "max_age_ms",
                          "allowed_validation_scopes"}) {
    add(std::string("config requires ") + key, [key] {
      auto json = ConfigJson(); json.erase(key); InvalidConfig(json);
    });
  }
  const std::vector<std::pair<std::string, Json>> bad_config = {
      {"scalar", 7}, {"array", Json::array()},
      {"blank parent", {{"expected_frame_id", " \t\r\n\v\f"}}},
      {"parent type", {{"expected_frame_id", 1}}},
      {"blank child", {{"expected_child_frame_id", ""}}},
      {"same frames", {{"expected_child_frame_id", "odom"}}}, {"unknown key", {{"extra", 1}}},
      {"empty scopes", {{"allowed_validation_scopes", Json::array()}}},
      {"blank scope", {{"allowed_validation_scopes", {"synthetic_offline", "  "}}}},
      {"scope item type", {{"allowed_validation_scopes", {1}}}},
      {"scope scalar", {{"allowed_validation_scopes", "synthetic_offline"}}},
      {"timeout bool", {{"max_age_ms", true}}}, {"timeout text", {{"max_age_ms", "100"}}},
      {"timeout zero", {{"max_age_ms", 0}}}, {"timeout negative", {{"max_age_ms", -1}}},
      {"timeout excessive", {{"max_age_ms", 60000.001}}},
      {"timeout overflow", {{"max_age_ms", std::numeric_limits<std::uint64_t>::max()}}},
      {"timeout infinity", {{"max_age_ms", std::numeric_limits<double>::infinity()}}},
      {"timeout NaN", {{"max_age_ms", std::numeric_limits<double>::quiet_NaN()}}},
      {"timeout below ns", {{"max_age_ms", 0.0000001}}}};
  for (const auto& entry : bad_config) {
    add("config rejects " + entry.first, [entry] {
      if (!entry.second.is_object()) { InvalidConfig(entry.second); return; }
      auto json = ConfigJson(); json.update(entry.second); InvalidConfig(json);
    });
  }
  add("invalid first sample cannot poison ordering or clock domain", [] {
    OdometryGuard guard(Config());
    auto bad = Sample(99, 999); bad["twist"]["linear"].erase("z");
    bad["metadata"]["source_clock_domain"] = "other_epoch";
    Check(!guard.Accept(bad, wall + age, steady), "incomplete state accepted");
    Check(guard.Accept(Sample(), wall + age, steady + 1), "bad first sample poisoned guard");
  });
  for (const auto& pointer : {
      "/header", "/header/stamp", "/header/stamp/sec", "/header/stamp/nanosec", "/header/seq",
      "/header/frame_id", "/child_frame_id", "/pose", "/pose/position", "/pose/position/x",
      "/pose/position/y", "/pose/position/z", "/pose/orientation", "/pose/orientation/x",
      "/pose/orientation/y", "/pose/orientation/z", "/pose/orientation/w", "/twist", "/twist/linear",
      "/twist/linear/x", "/twist/linear/y", "/twist/linear/z", "/twist/angular", "/twist/angular/x",
      "/twist/angular/y", "/twist/angular/z", "/metadata", "/metadata/source_stamp",
      "/metadata/source_stamp/sec", "/metadata/source_stamp/nanosec", "/metadata/source_clock_domain",
      "/metadata/header_stamp_role", "/metadata/validation_scope"}) {
    add(std::string("flat message requires ") + pointer, [pointer] {
      auto json = Sample(99, 999);
      InvalidCandidate(json.patch(Json::array({{{"op", "remove"}, {"path", pointer}}})));
    });
  }
  const std::vector<std::pair<std::string, Json>> bad_fields = {
      {"/header", Json::array()}, {"/header/stamp", 100}, {"/header/stamp/sec", -1},
      {"/header/stamp/sec", 2147483648ULL}, {"/header/stamp/sec", 100.0},
      {"/header/stamp/sec", true}, {"/header/stamp/nanosec", -1},
      {"/header/stamp/nanosec", 1000000000}, {"/header/stamp/nanosec", false},
      {"/header/stamp/nanosec", 0.0}, {"/header/seq", -1}, {"/header/seq", 4294967296ULL},
      {"/header/seq", 99.0}, {"/header/seq", true}, {"/header/frame_id", "map"},
      {"/header/frame_id", true}, {"/child_frame_id", "other"}, {"/child_frame_id", 0},
      {"/pose", Json::array()}, {"/pose/position", Json::array({1, 2, 3})},
      {"/pose/orientation", Json::array({0, 0, 0, 1})}, {"/pose/orientation/w", 0.0},
      {"/pose/orientation/w", 1.02}, {"/pose/orientation/w", std::numeric_limits<double>::max()},
      {"/twist/linear", Json::array()}, {"/twist/angular", nullptr}, {"/metadata", Json::array()},
      {"/metadata/source_stamp/sec", -1}, {"/metadata/source_stamp/sec", 2147483648ULL},
      {"/metadata/source_stamp/sec", std::numeric_limits<std::uint64_t>::max()},
      {"/metadata/source_stamp/sec", 999.0}, {"/metadata/source_stamp/sec", true},
      {"/metadata/source_stamp/nanosec", -1}, {"/metadata/source_stamp/nanosec", 1000000000},
      {"/metadata/source_stamp/nanosec", 123.0}, {"/metadata/source_stamp/nanosec", false},
      {"/metadata/source_clock_domain", " \t"}, {"/metadata/source_clock_domain", 1},
      {"/metadata/header_stamp_role", "source_unix"}, {"/metadata/header_stamp_role", nullptr},
      {"/metadata/validation_scope", "live_sdk2_unverified"},
      {"/metadata/validation_scope", ""}, {"/metadata/validation_scope", true}};
  for (std::size_t i = 0; i < bad_fields.size(); ++i) {
    const auto entry = bad_fields[i];
    add("invalid field " + entry.first + " case " + std::to_string(i), [entry] {
      auto json = Sample(99, 999); json[Json::json_pointer(entry.first)] = entry.second;
      InvalidCandidate(json);
    });
  }
  for (const auto& pointer : {
      "/pose/position/x", "/pose/position/y", "/pose/position/z", "/pose/orientation/x",
      "/pose/orientation/y", "/pose/orientation/z", "/pose/orientation/w", "/twist/linear/x",
      "/twist/linear/y", "/twist/linear/z", "/twist/angular/x", "/twist/angular/y", "/twist/angular/z"}) {
    const std::vector<Json> values = {true, "1", nullptr, std::numeric_limits<double>::infinity(),
                                    std::numeric_limits<double>::quiet_NaN()};
    for (std::size_t i = 0; i < values.size(); ++i) {
      const auto value = values[i];
      add(std::string("finite numeric ") + pointer + " case " + std::to_string(i), [pointer, value] {
        auto json = Sample(99, 999); json[Json::json_pointer(pointer)] = value; InvalidCandidate(json);
      });
    }
  }
  add("nonobject odometry fails closed", [] { InvalidCandidate(Json::array()); });
  add("near-unit full quaternion normalizes before yaw", [] {
    auto json = Sample();
    // roll=90, pitch=30, yaw=60 degrees; scale by 1.005 to require normalization.
    json["pose"]["orientation"] = {{"x", 0.5025}, {"y", 0.5025},
        {"z", 0.183927765401144}, {"w", 0.686427765401144}};
    OdometryGuard guard(Config());
    Check(guard.Accept(json, wall + age, steady), "near-unit quaternion rejected");
    Check(std::abs(guard.state().pose.yaw - 1.0471975511965976) < 1e-12,
          "quaternion normalization or full yaw formula incorrect");
  });
  add("explicit additional scope and unknown source epoch are allowed", [] {
    auto config = Config(); config.allowed_scopes.push_back("approved_fixture");
    auto json = Sample(); json["metadata"]["validation_scope"] = "approved_fixture";
    json["metadata"]["source_clock_domain"] = "unknown_epoch";
    OdometryGuard guard(config);
    Check(guard.Accept(json, wall + age, steady), "declared scope or source epoch rejected");
  });
  for (const auto& order : std::vector<std::pair<std::uint32_t, std::int64_t>>{{1, 8}, {0, 8}, {2, 7}, {2, 6}}) {
    add("strict sequence and source order " + std::to_string(order.first) + "/" +
        std::to_string(order.second), [order] { InvalidCandidate(Sample(order.first, order.second)); });
  }
  add("zero initial sequence and source with nanosecond increase are valid", [] {
    OdometryGuard guard(Config()); auto json = Sample(0, 0);
    json["metadata"]["source_stamp"]["nanosec"] = 0;
    Check(guard.Accept(json, wall + age, steady), "zero first stamp/seq rejected");
    json["header"]["seq"] = 1; json["metadata"]["source_stamp"]["nanosec"] = 1;
    Check(guard.Accept(json, wall + age, steady + 1), "source nanosecond increase rejected");
  });
  add("maximum message time and sequence do not overflow or wrap", [] {
    auto json = Sample(std::numeric_limits<std::uint32_t>::max(), 2147483647);
    json["header"]["stamp"] = {{"sec", 2147483647}, {"nanosec", 999999999}};
    json["metadata"]["source_stamp"]["nanosec"] = 999999999;
    OdometryGuard guard(Config());
    Check(guard.Accept(json, 2147483647999999999, steady), "max fields rejected");
    Check(guard.state().source_stamp_ns == 2147483647999999999, "source stamp overflowed");
    Check(!guard.Accept(Sample(0, 0), 2147483647999999999, steady + 1), "counter reset allowed");
  });
  add("clock domain change requires restart even when old domain returns", [] {
    OdometryGuard guard(Config());
    Check(guard.Accept(Sample(), wall, steady), "baseline rejected");
    auto changed = Sample(99, 999); changed["metadata"]["source_clock_domain"] = "other_epoch";
    Check(!guard.Accept(changed, wall, steady + 1), "mixed source domain accepted");
    Check(guard.reason().find("restart") != std::string::npos, "domain reason omitted restart");
    guard.AcceptStatus({{"state", "valid"}});
    Check(!guard.Ready(steady + 2), "valid status bypassed domain latch");
    Check(!guard.Accept(Sample(2, 8), wall, steady + 3), "domain change recovered without restart");
    OdometryGuard restarted(Config());
    Check(restarted.Accept(changed, wall, steady + 4), "restart cannot choose new source domain");
  });
  add("initial age carries to inclusive monotonic expiry boundary", [] {
    OdometryGuard guard(Config());
    Check(guard.Accept(Sample(), wall + age, steady), "initial aged sample rejected");
    Check(guard.Ready(steady + 60000000), "exact combined age boundary rejected");
    Check(!guard.Ready(steady + 60000001), "initial age discarded at expiry");
    Check(guard.reason().find("timeout") != std::string::npos, "timeout reason missing");
    Check(!guard.Ready(steady + 60000002), "old state reused after timeout");
    Check(guard.Accept(Sample(2, 8), wall + age, steady + 60000003), "fresh timeout recovery failed");
  });
  add("initial age boundary valid and one nanosecond later expired", [] {
    OdometryGuard guard(Config());
    Check(guard.Accept(Sample(), wall + 100000000, steady), "initial age boundary rejected");
    Check(guard.Ready(steady) && !guard.Ready(steady + 1), "initial boundary expiry incorrect");
  });
  add("initially expired candidate cannot poison counters", [] {
    OdometryGuard guard(Config());
    Check(!guard.Accept(Sample(99, 999), wall + 100000001, steady), "initially expired accepted");
    Check(guard.Accept(Sample(), wall, steady + 1), "expired candidate poisoned counters");
  });
  add("future header after wall rollback invalidates and allows fresh recovery", [] {
    OdometryGuard guard(Config());
    Check(guard.Accept(Sample(), wall, steady), "baseline rejected");
    Check(!guard.Accept(Sample(99, 999), wall - 1, steady + 1), "future header accepted");
    Check(!guard.Ready(steady + 2), "future header retained old state");
    Check(guard.Accept(Sample(2, 8), wall, steady + 3), "future header poisoned counters");
    Check(!guard.Ready(steady + 100000004), "wall rollback extended monotonic lifetime");
  });
  add("negative receive clocks cannot enable or poison state", [] {
    for (bool negative_wall : {false, true}) {
      OdometryGuard guard(Config());
      Check(!guard.Accept(Sample(99, 999), negative_wall ? -1 : wall,
                          negative_wall ? steady : -1), "negative clock accepted");
      Check(!guard.Ready(steady), "negative clock enabled state");
      Check(guard.Accept(Sample(), wall, steady + 1), "negative clock poisoned ordering");
    }
  });
  for (bool during_accept : {false, true}) {
    add(during_accept ? "backwards Accept fails closed" : "backwards Ready fails closed", [during_accept] {
      OdometryGuard guard(Config());
      Check(guard.Accept(Sample(), wall, steady) && guard.Ready(steady + 10), "baseline rejected");
      Check(during_accept ? !guard.Accept(Sample(99, 999), wall, steady + 9) :
                            !guard.Ready(steady + 9), "backwards steady time accepted");
      Check(!guard.Ready(steady + 11), "steady recovery reused cached state");
      Check(guard.Accept(Sample(2, 8), wall, steady + 12), "fresh clock recovery failed");
    });
  }
  add("negative Ready clock invalidates irreversibly until new data", [] {
    OdometryGuard guard(Config());
    Check(guard.Accept(Sample(), wall, steady), "baseline rejected");
    Check(!guard.Ready(-1) && !guard.Ready(steady + 1), "negative Ready reused cached state");
  });
  add("extreme elapsed time safely expires without addition overflow", [] {
    OdometryGuard guard(Config());
    Check(guard.Accept(Sample(), wall + age, 0), "zero steady clock rejected");
    Check(!guard.Ready(std::numeric_limits<std::int64_t>::max()), "elapsed overflow extended age");
  });
  add("source valid cannot enable refresh or rearm feedback", [] {
    OdometryGuard guard(Config()); guard.AcceptStatus({{"state", "valid"}});
    Check(!guard.Ready(steady), "source valid enabled missing data");
    Check(guard.Accept(Sample(), wall + age, steady), "data rejected");
    guard.AcceptStatus({{"state", "valid"}});
    Check(!guard.Ready(steady + 60000001), "source valid refreshed cached age");
    guard.AcceptStatus({{"state", "valid"}});
    Check(!guard.Ready(steady + 60000002), "source valid rearmed expired state");
  });
  for (const auto& state : {"waiting", "invalid", "stale", "eof", "stopped"}) {
    add(std::string("source status stops and retains ordering ") + state, [state] {
      OdometryGuard guard(Config());
      Check(guard.Accept(Sample(), wall, steady), "baseline rejected");
      guard.AcceptStatus({{"state", state}, {"reason", "upstream detail"}});
      Check(!guard.Ready(steady + 1), "source invalid status retained readiness");
      Check(guard.reason().find(state) != std::string::npos, "reason omitted source state");
      guard.AcceptStatus({{"state", "valid"}});
      Check(!guard.Ready(steady + 2), "valid status rearmed feedback");
      Check(!guard.Accept(Sample(), wall, steady + 3), "status reset watermarks");
      Check(guard.Accept(Sample(2, 8), wall, steady + 4), "fresh status recovery failed");
    });
  }
  const std::vector<Json> bad_status = {
      nullptr, Json::array(), "valid", Json::object(), {{"state", nullptr}}, {{"state", true}},
      {{"state", ""}}, {{"state", "VALID"}}, {{"state", "unknown"}},
      {{"state", "valid"}, {"reason", 7}}, {{"state", "valid"}, {"source", Json::array()}},
      {{"state", "valid"}, {"received_unix_ns", -1}},
      {{"state", "valid"}, {"received_unix_ns", 1.5}},
      {{"state", "valid"}, {"received_unix_ns", std::numeric_limits<std::uint64_t>::max()}},
      {{"state", "valid"}, {"published", false}}, {{"state", "valid"}, {"rejected", -1}},
      {{"state", "valid"}, {"contract_verified_on_g1", "false"}}};
  for (std::size_t i = 0; i < bad_status.size(); ++i) {
    const auto status = bad_status[i];
    add("malformed source status " + std::to_string(i), [status] {
      OdometryGuard guard(Config());
      Check(guard.Accept(Sample(), wall, steady), "baseline rejected"); guard.AcceptStatus(status);
      Check(!guard.Ready(steady + 1), "malformed source status retained readiness");
      Check(guard.Accept(Sample(2, 8), wall, steady + 2), "malformed status recovery failed");
    });
  }
  add("manual invalidation cannot reset ordering or accept source restart", [] {
    OdometryGuard guard(Config());
    Check(guard.Accept(Sample(), wall, steady), "baseline rejected"); guard.Invalidate("invalid path");
    Check(!guard.Ready(steady + 1) && guard.reason() == "invalid path", "manual invalidation lost");
    Check(!guard.Accept(Sample(2, 1), wall, steady + 2), "source restart allowed");
    Check(guard.Accept(Sample(2, 8), wall, steady + 3), "fresh manual recovery failed");
  });
  std::size_t failures = 0;
  for (const auto& test : tests) {
    try { test.second(); std::cout << "PASS " << test.first << '\n'; }
    catch (const std::exception& error) {
      ++failures; std::cerr << "FAIL " << test.first << ": " << error.what() << '\n';
    }
  }
  std::cout << tests.size() - failures << "/" << tests.size() << " tests passed\n";
  return failures == 0 ? 0 : 1;
}
