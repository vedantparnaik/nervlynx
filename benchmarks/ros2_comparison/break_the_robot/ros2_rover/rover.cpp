// The rover on ROS 2 in C++: `rover [node ...]` (default: every node).
// BENCH_GUARD picks the protections: none, timeouts (hand-written age checks), or qos
// (deadline and liveliness events). The limits match NervLynx's defaults.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "board.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/range.hpp"

using geometry_msgs::msg::TwistStamped;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::Range;
using namespace std::chrono_literals;

constexpr int kBeams = 360;
constexpr std::chrono::milliseconds kCommandTimeout = 250ms;
constexpr std::chrono::milliseconds kSensorTimeout = 1000ms;

const std::string& guard() {
  static const std::string value = std::getenv("BENCH_GUARD") ? std::getenv("BENCH_GUARD") : "none";
  return value;
}

rclcpp::QoS qos(std::chrono::milliseconds timeout) {
  rclcpp::QoS profile(10);
  if (guard() == "qos") profile.deadline(timeout).liveliness_lease_duration(timeout);
  return profile;
}

// Calls `callback` when a topic misses its deadline or loses its last live publisher.
template <typename Callback>
rclcpp::SubscriptionOptions on_silence(Callback callback) {
  rclcpp::SubscriptionOptions options;
  if (guard() == "qos") {
    options.event_callbacks.deadline_callback = [callback](rclcpp::QOSDeadlineRequestedInfo&) { callback(); };
    options.event_callbacks.liveliness_callback = [callback](rclcpp::QOSLivelinessChangedInfo& event) {
      if (event.alive_count == 0) callback();
    };
  }
  return options;
}

class ImuSource : public rclcpp::Node {
 public:
  explicit ImuSource(const rclcpp::NodeOptions& options) : Node("imu", options) {
    pub_ = create_publisher<Imu>("imu", qos(kSensorTimeout));
    timer_ = create_wall_timer(10ms, [this] {
      if (fault_now("imu_silent")) return;
      auto msg = std::make_unique<Imu>();
      msg->header.stamp = now();
      msg->linear_acceleration.z = 9.81;
      msg->angular_velocity.z = 0.1 * std::sin(++n_ * 0.01);
      pub_->publish(std::move(msg));
    });
  }

 private:
  int n_ = 0;
  rclcpp::Publisher<Imu>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class LidarSource : public rclcpp::Node {
 public:
  explicit LidarSource(const rclcpp::NodeOptions& options) : Node("lidar", options) {
    pub_ = create_publisher<LaserScan>("scan", 10);
    timer_ = create_wall_timer(100ms, [this] {
      if (fault_now("lidar_silent")) return;
      auto msg = std::make_unique<LaserScan>();
      msg->header.stamp = now();
      msg->ranges.resize(kBeams);
      for (int i = 0; i < kBeams; ++i) msg->ranges[i] = static_cast<float>(2.0 + 0.5 * std::sin((i * 3 + n_ * 20) * M_PI / 180.0));
      ++n_;
      pub_->publish(std::move(msg));
    });
  }

 private:
  int n_ = 0;
  rclcpp::Publisher<LaserScan>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class ObstacleFilter : public rclcpp::Node {
 public:
  explicit ObstacleFilter(const rclcpp::NodeOptions& options) : Node("obstacle", options) {
    pub_ = create_publisher<Range>("obstacle", qos(kSensorTimeout));
    sub_ = create_subscription<LaserScan>("scan", 10, [this](LaserScan::ConstSharedPtr scan) {
      auto msg = std::make_unique<Range>();
      msg->header.stamp = scan->header.stamp;
      msg->range = *std::min_element(scan->ranges.begin() + 150, scan->ranges.begin() + 210);
      pub_->publish(std::move(msg));
    });
  }

 private:
  rclcpp::Publisher<Range>::SharedPtr pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr sub_;
};

class Controller : public rclcpp::Node {
 public:
  explicit Controller(const rclcpp::NodeOptions& options) : Node("controller", options) {
    pub_ = create_publisher<TwistStamped>("cmd_drive", qos(kCommandTimeout));
    obstacle_sub_ = create_subscription<Range>("obstacle", qos(kSensorTimeout), [this](Range::ConstSharedPtr msg) {
      distance_m_ = msg->range;
      obstacle_at_ = now();
    }, on_silence([this] { obstacle_at_.reset(); }));
    imu_sub_ = create_subscription<Imu>("imu", qos(kSensorTimeout), [this](Imu::ConstSharedPtr imu) { on_imu(*imu); });
  }

 private:
  void on_imu(const Imu& imu) {
    if (fault_now("controller_raises")) throw std::runtime_error("injected fault");
    if (fault_now("controller_hangs")) {
      for (volatile bool forever = true; forever;) {
      }
    }
    if (guard() != "none" && !obstacle_at_) return;
    if (guard() == "timeouts" && now() - *obstacle_at_ > rclcpp::Duration(kSensorTimeout)) return;
    auto msg = std::make_unique<TwistStamped>();
    msg->header.stamp = now();
    msg->twist.linear.x = distance_m_ > 0.8f ? 0.5 : 0.1;
    msg->twist.angular.z = -0.8 * imu.angular_velocity.z;
    pub_->publish(std::move(msg));
  }

  float distance_m_ = std::numeric_limits<float>::infinity();
  std::optional<rclcpp::Time> obstacle_at_;
  rclcpp::Publisher<TwistStamped>::SharedPtr pub_;
  rclcpp::Subscription<Range>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
};

// A hand-written motor driver: each command sets the PWM pins, and a normal exit clears them.
class MotorDriver : public rclcpp::Node {
 public:
  explicit MotorDriver(const rclcpp::NodeOptions& options) : Node("motors", options) {
    motors_.stop();
    sub_ = create_subscription<TwistStamped>("cmd_drive", qos(kCommandTimeout), [this](TwistStamped::ConstSharedPtr msg) {
      command_at_ = now();
      motors_.drive(msg->twist.linear.x - msg->twist.angular.z, msg->twist.linear.x + msg->twist.angular.z);
    }, on_silence([this] { motors_.stop(); }));
    if (guard() == "timeouts") {
      timer_ = create_wall_timer(20ms, [this] {
        if (command_at_ && now() - *command_at_ > rclcpp::Duration(kCommandTimeout)) motors_.stop();
      });
    }
  }
  ~MotorDriver() override { motors_.stop(); }

 private:
  Motors motors_;
  std::optional<rclcpp::Time> command_at_;
  rclcpp::Subscription<TwistStamped>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::vector<std::string> names(argv + 1, std::find(argv + 1, argv + argc, std::string("--ros-args")));
  const bool composed = names.empty();
  if (composed) names = {"imu", "lidar", "obstacle", "controller", "motors"};
  const auto options = rclcpp::NodeOptions().use_intra_process_comms(composed);

  // With guards on, nodes sharing a process get threads, so one hung callback cannot block the rest.
  std::unique_ptr<rclcpp::Executor> executor;
  if (guard() == "none") executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  else executor = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
  std::vector<rclcpp::Node::SharedPtr> nodes;
  for (const auto& name : names) {
    if (name == "imu") nodes.push_back(std::make_shared<ImuSource>(options));
    else if (name == "lidar") nodes.push_back(std::make_shared<LidarSource>(options));
    else if (name == "obstacle") nodes.push_back(std::make_shared<ObstacleFilter>(options));
    else if (name == "controller") nodes.push_back(std::make_shared<Controller>(options));
    else if (name == "motors") nodes.push_back(std::make_shared<MotorDriver>(options));
    else return 2;
    executor->add_node(nodes.back());
  }
  executor->spin();
  rclcpp::shutdown();
  return 0;
}
