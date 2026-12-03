#include "g1_odometry/adapter.hpp"
#include "nav_msgs/odom_message.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

namespace g1_odometry {
namespace {
using Json = nlohmann::json;
constexpr std::int64_t billion = 1000000000;

void ValidateReceiveClocks(std::int64_t wall_ns, std::int64_t steady_ns) {
  if (wall_ns < 0 || wall_ns / billion > std::numeric_limits<std::int32_t>::max())
    throw std::invalid_argument("host receive timestamp outside message range");
  if (steady_ns < 0)
    throw std::invalid_argument("negative monotonic receive timestamp");
}

template <std::size_t N> void ValidateFinite(const std::array<double, N> &values) {
  for (double value : values)
    if (!std::isfinite(value)) throw std::invalid_argument("nonfinite state component");
}

double ValidateSample(const Sample &sample) {
  ValidateReceiveClocks(sample.received_unix_ns, sample.received_steady_ns);
  if (sample.source_sec < 0 || sample.source_nanosec >= billion)
    throw std::invalid_argument("invalid source timestamp components");
  ValidateFinite(sample.position);
  ValidateFinite(sample.linear_velocity);
  ValidateFinite(sample.angular_velocity);
  ValidateFinite(sample.orientation_wxyz);
  const auto &q = sample.orientation_wxyz;
  const double norm = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
  if (!std::isfinite(norm) || norm == 0 || std::abs(norm - 1.0) > 1e-2)
    throw std::invalid_argument("invalid quaternion norm");
  return norm;
}

bool Blank(const std::string &frame) {
  return frame.find_first_not_of(" \t\r\n") == std::string::npos;
}

std::uint64_t Integer(const Json &value, std::uint64_t maximum) {
  if (!value.is_number_integer() ||
      (!value.is_number_unsigned() && value.get<std::int64_t>() < 0))
    throw std::invalid_argument("source timestamp must contain nonnegative integers");
  const auto number = value.get<std::uint64_t>();
  if (number > maximum) throw std::invalid_argument("source timestamp component outside range");
  return number;
}

template <std::size_t N> std::array<double, N> Vector(const Json &value) {
  if (!value.is_array() || value.size() != N)
    throw std::invalid_argument("wrong state vector length");
  std::array<double, N> result{};
  for (std::size_t i = 0; i < N; ++i) {
    if (!value[i].is_number()) throw std::invalid_argument("nonnumeric state component");
    result[i] = value[i].get<double>();
  }
  ValidateFinite(result);
  return result;
}
} // namespace

nlohmann::json Convert(const Sample &sample, const MappingConfig &config,
                       std::int64_t now_steady_ns, std::uint32_t seq) {
  if (config.velocity_frame != VelocityFrame::Body && config.velocity_frame != VelocityFrame::Odom)
    throw std::invalid_argument("velocity frame must explicitly be body or odom");
  if (Blank(config.parent_frame) || Blank(config.child_frame) || config.parent_frame == config.child_frame)
    throw std::invalid_argument("parent and child frames must be nonempty and different");
  if (config.sample_timeout_ns <= 0)
    throw std::invalid_argument("sample timeout must be positive");
  const double norm = ValidateSample(sample);
  if (now_steady_ns < 0 || now_steady_ns < sample.received_steady_ns)
    throw std::invalid_argument("invalid monotonic clock or future sample arrival");
  if (now_steady_ns - sample.received_steady_ns > config.sample_timeout_ns)
    throw std::invalid_argument("stale sample");

  const double w = sample.orientation_wxyz[0] / norm, x = sample.orientation_wxyz[1] / norm,
               y = sample.orientation_wxyz[2] / norm, z = sample.orientation_wxyz[3] / norm;
  auto velocity = sample.linear_velocity;
  if (config.velocity_frame == VelocityFrame::Odom) {
    // Inverse orientation maps a caller-declared parent-frame velocity to the
    // child frame. The configured convention is not inferred from an SDK type.
    const auto v = velocity;
    velocity = {{(1 - 2 * (y*y + z*z)) * v[0] + 2 * (x*y + w*z) * v[1] + 2 * (x*z - w*y) * v[2],
                 2 * (x*y - w*z) * v[0] + (1 - 2 * (x*x + z*z)) * v[1] + 2 * (y*z + w*x) * v[2],
                 2 * (x*z + w*y) * v[0] + 2 * (y*z - w*x) * v[1] + (1 - 2 * (x*x + y*y)) * v[2]}};
    ValidateFinite(velocity);
  }

  OdomMessage message;
  message.header = HeaderMessage(
      Time(static_cast<std::int32_t>(sample.received_unix_ns / billion),
           static_cast<std::uint32_t>(sample.received_unix_ns % billion)),
      config.parent_frame, seq);
  message.child_frame_id = config.child_frame;
  message.pose = PoseMessage(sample.position[0], sample.position[1], sample.position[2], x, y, z, w);
  message.twist = TwistDataMessage(Vector3(velocity[0], velocity[1], velocity[2]),
                                  Vector3(sample.angular_velocity[0], sample.angular_velocity[1],
                                          sample.angular_velocity[2]));
  Json result = message;
  result["metadata"] = {{"source_stamp", {{"sec", sample.source_sec}, {"nanosec", sample.source_nanosec}}},
                        {"source_clock_domain", "unknown"},
                        {"header_stamp_role", "host_receive_unix"},
                        {"validation_scope", sample.synthetic ? "synthetic_offline" : "live_sdk2_unverified"}};
  return result;
}

Sample ReadReplaySample(const nlohmann::json &raw, std::int64_t wall_ns, std::int64_t steady_ns) {
  try {
    if (!raw.is_object()) throw std::invalid_argument("replay sample must be an object");
    const auto &stamp = raw.at("stamp");
    const auto &imu = raw.at("imu_state");
    if (!stamp.is_object() || !imu.is_object())
      throw std::invalid_argument("replay stamp and imu_state must be objects");
    Sample sample;
    sample.source_sec = static_cast<std::int32_t>(Integer(stamp.at("sec"), std::numeric_limits<std::int32_t>::max()));
    sample.source_nanosec = static_cast<std::uint32_t>(Integer(stamp.at("nanosec"), 999999999));
    sample.position = Vector<3>(raw.at("position"));
    sample.linear_velocity = Vector<3>(raw.at("velocity"));
    sample.orientation_wxyz = Vector<4>(imu.at("quaternion"));
    // This replay format explicitly declares gyro as child/body-frame values.
    sample.angular_velocity = Vector<3>(imu.at("gyroscope"));
    sample.received_unix_ns = wall_ns;
    sample.received_steady_ns = steady_ns;
    sample.synthetic = true;
    ValidateSample(sample);
    return sample;
  } catch (const Json::exception &error) {
    throw std::invalid_argument(std::string("invalid replay sample: ") + error.what());
  }
}
} // namespace g1_odometry
