// The comparison workload on ROS 2 in C++: `rover [node ...]` (default: every node).
// With every node in one process, messages are passed by pointer (intra-process comms).
#include <time.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/experimental/executors/events_executor/events_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/range.hpp"

using geometry_msgs::msg::TwistStamped;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::Range;

constexpr int kBeams = 360;

double scale() {
  const char* value = std::getenv("BENCH_SCALE");
  return value ? std::atof(value) : 1.0;
}

std::chrono::nanoseconds period(double hz) { return std::chrono::nanoseconds(static_cast<int64_t>(1e9 / (hz * scale()))); }

// CLOCK_MONOTONIC, the clock Python's time.monotonic_ns() reads.
int64_t now_ns() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

template <typename Header>
void set_stamp(Header& header, int64_t ns) {
  header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
  header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
}

template <typename Header>
int64_t get_stamp(const Header& header) {
  return header.stamp.sec * 1000000000LL + header.stamp.nanosec;
}

class ImuSource : public rclcpp::Node {
 public:
  explicit ImuSource(const rclcpp::NodeOptions& options) : Node("imu", options) {
    pub_ = create_publisher<Imu>("imu", 10);
    timer_ = create_wall_timer(period(100), [this] {
      const int64_t stamp = now_ns();
      auto msg = std::make_unique<Imu>();
      set_stamp(msg->header, stamp);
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
    for (int k = 0; k < 18; ++k) {
      std::vector<float> scan(kBeams);
      for (int i = 0; i < kBeams; ++i) scan[i] = static_cast<float>(2.0 + 0.5 * std::sin((i * 3 + k * 20) * M_PI / 180.0));
      scans_.push_back(std::move(scan));
    }
    pub_ = create_publisher<LaserScan>("scan", 10);
    timer_ = create_wall_timer(period(10), [this] {
      const int64_t stamp = now_ns();
      auto msg = std::make_unique<LaserScan>();
      set_stamp(msg->header, stamp);
      msg->angle_min = static_cast<float>(-M_PI);
      msg->angle_increment = static_cast<float>(2 * M_PI / kBeams);
      msg->range_min = 0.05f;
      msg->range_max = 12.0f;
      msg->ranges = scans_[++n_ % scans_.size()];
      pub_->publish(std::move(msg));
    });
  }

 private:
  size_t n_ = 0;
  std::vector<std::vector<float>> scans_;
  rclcpp::Publisher<LaserScan>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class ObstacleFilter : public rclcpp::Node {
 public:
  explicit ObstacleFilter(const rclcpp::NodeOptions& options) : Node("obstacle", options) {
    pub_ = create_publisher<Range>("obstacle", 10);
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
    pub_ = create_publisher<TwistStamped>("cmd_drive", 10);
    obstacle_sub_ = create_subscription<Range>("obstacle", 10, [this](Range::ConstSharedPtr msg) { distance_m_ = msg->range; });
    imu_sub_ = create_subscription<Imu>("imu", 10, [this](Imu::ConstSharedPtr imu) {
      auto msg = std::make_unique<TwistStamped>();
      msg->header.stamp = imu->header.stamp;
      msg->twist.linear.x = distance_m_ > 0.8f ? 0.5 : 0.1;
      msg->twist.angular.z = -0.8 * imu->angular_velocity.z;
      pub_->publish(std::move(msg));
    });
  }

 private:
  float distance_m_ = std::numeric_limits<float>::infinity();
  rclcpp::Publisher<TwistStamped>::SharedPtr pub_;
  rclcpp::Subscription<Range>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
};

class MotorSink : public rclcpp::Node {
 public:
  explicit MotorSink(const rclcpp::NodeOptions& options) : Node("motors", options) {
    cmd_sub_ = create_subscription<TwistStamped>("cmd_drive", 10, [this](TwistStamped::ConstSharedPtr msg) { cmd_.add(msg->header); });
    obstacle_sub_ = create_subscription<Range>("obstacle", 10, [this](Range::ConstSharedPtr msg) { obstacle_.add(msg->header); });
  }

  void save() const {
    std::ofstream out(std::getenv("BENCH_OUT"));
    out << "{\"cmd\": ";
    cmd_.write(out);
    out << ", \"obstacle\": ";
    obstacle_.write(out);
    out << "}\n";
  }

 private:
  struct Log {
    std::vector<int64_t> received, latency;
    template <typename Header>
    void add(const Header& header) {
      const int64_t now = now_ns();
      received.push_back(now);
      latency.push_back(now - get_stamp(header));
    }
    static void write_list(std::ofstream& out, const std::vector<int64_t>& values) {
      out << "[";
      for (size_t i = 0; i < values.size(); ++i) out << (i ? "," : "") << values[i];
      out << "]";
    }
    void write(std::ofstream& out) const {
      out << "{\"received_ns\": ";
      write_list(out, received);
      out << ", \"latency_ns\": ";
      write_list(out, latency);
      out << "}";
    }
  };
  Log cmd_, obstacle_;
  rclcpp::Subscription<TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<Range>::SharedPtr obstacle_sub_;
};

std::unique_ptr<rclcpp::Executor> make_executor() {
  const char* choice = std::getenv("BENCH_EXECUTOR");
  if (choice && std::string(choice) == "events") return std::make_unique<rclcpp::experimental::executors::EventsExecutor>();
  return std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::vector<std::string> names(argv + 1, argv + argc);
  const bool composed = names.empty();
  if (composed) names = {"imu", "lidar", "obstacle", "controller", "motors"};
  const auto options = rclcpp::NodeOptions().use_intra_process_comms(composed);

  const auto executor = make_executor();
  std::vector<rclcpp::Node::SharedPtr> nodes;
  std::shared_ptr<MotorSink> sink;
  for (const auto& name : names) {
    if (name == "imu") nodes.push_back(std::make_shared<ImuSource>(options));
    else if (name == "lidar") nodes.push_back(std::make_shared<LidarSource>(options));
    else if (name == "obstacle") nodes.push_back(std::make_shared<ObstacleFilter>(options));
    else if (name == "controller") nodes.push_back(std::make_shared<Controller>(options));
    else if (name == "motors") nodes.push_back(sink = std::make_shared<MotorSink>(options));
    else return 2;
    executor->add_node(nodes.back());
  }
  executor->spin();
  if (sink) sink->save();
  rclcpp::shutdown();
  return 0;
}
