#include "g1_odometry/sdk2_source.hpp"

#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace g1_odometry {
namespace {

using SportModeState = unitree_go::msg::dds_::SportModeState_;
using Subscriber = unitree::robot::ChannelSubscriber<SportModeState>;

struct Inbox {
  std::mutex mutex;
  std::optional<Sample> latest;
  std::atomic<bool> closed{false};
  std::atomic<bool> callback_failed{false};
};

// This callback only copies SDK fields and arrival clocks into a single slot.
// Validation, serialization, and Dora operations belong to the consumer thread.
void Receive(const std::shared_ptr<Inbox>& inbox, const void* message) noexcept {
  if (inbox->closed.load() || inbox->callback_failed.load()) {
    return;
  }

  try {
    const auto received_unix_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch())
            .count();
    const auto received_steady_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count();
    if (message == nullptr) {
      throw std::runtime_error("Unitree SDK2 delivered a null state sample");
    }

    const auto& state = *static_cast<const SportModeState*>(message);
    Sample sample{};
    sample.source_sec = state.stamp().sec();
    sample.source_nanosec = state.stamp().nanosec();
    for (std::size_t axis = 0; axis < 3; ++axis) {
      sample.position[axis] = state.position()[axis];
      sample.linear_velocity[axis] = state.velocity()[axis];
      sample.angular_velocity[axis] = state.imu_state().gyroscope()[axis];
    }
    for (std::size_t component = 0; component < 4; ++component) {
      sample.orientation_wxyz[component] =
          state.imu_state().quaternion()[component];
    }
    sample.received_unix_ns = received_unix_ns;
    sample.received_steady_ns = received_steady_ns;
    sample.synthetic = false;

    std::lock_guard<std::mutex> lock(inbox->mutex);
    if (!inbox->closed.load() && !inbox->callback_failed.load()) {
      // Replace even an invalid sample: an older valid pose must not hide it.
      inbox->latest = std::move(sample);
    }
  } catch (...) {
    inbox->callback_failed.store(true);
    try {
      std::lock_guard<std::mutex> lock(inbox->mutex);
      inbox->latest.reset();
    } catch (...) {
      // Take() checks the latched failure before it can return an older sample.
    }
  }
}

class Sdk2Source final : public SampleSource {
 public:
  explicit Sdk2Source(const Sdk2Settings& settings)
      : inbox_(std::make_shared<Inbox>()),
        subscriber_(std::make_unique<Subscriber>(settings.topic)) {
    unitree::robot::ChannelFactory::Instance()->Init(
        static_cast<std::int32_t>(settings.domain_id),
        settings.network_interface);
    subscriber_->InitChannel(
        [inbox = inbox_](const void* message) noexcept { Receive(inbox, message); },
        1);
  }

  ~Sdk2Source() override { Stop(); }

  std::optional<Sample> Take() override {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    if (inbox_->closed.load()) {
      return std::nullopt;
    }
    if (inbox_->callback_failed.load()) {
      inbox_->latest.reset();
      throw std::runtime_error(
          "Unitree SDK2 odometry receive callback failed; source is stopped");
    }
    return std::exchange(inbox_->latest, std::nullopt);
  }

  void Stop() noexcept override {
    if (inbox_->closed.exchange(true)) {
      return;
    }
    try {
      std::lock_guard<std::mutex> lock(inbox_->mutex);
      inbox_->latest.reset();
    } catch (...) {
      // The closed flag also prevents any later Take() from returning data.
    }
    try {
      // Closing can wait for a callback, so never hold the inbox mutex here.
      subscriber_->CloseChannel();
    } catch (...) {
      // Stop and destruction must not propagate an SDK shutdown exception.
    }
  }

 private:
  std::shared_ptr<Inbox> inbox_;
  std::unique_ptr<Subscriber> subscriber_;
};

}  // namespace

std::unique_ptr<SampleSource> OpenSdk2Source(const Sdk2Settings& settings) {
  if (settings.topic.empty()) {
    throw std::invalid_argument("Unitree SDK2 topic must be nonempty");
  }
  if (settings.network_interface.empty()) {
    throw std::invalid_argument("Unitree SDK2 network interface must be nonempty");
  }
  if (settings.domain_id >
      static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max())) {
    throw std::invalid_argument("Unitree SDK2 domain_id exceeds int32 range");
  }
  return std::make_unique<Sdk2Source>(settings);
}

}  // namespace g1_odometry
