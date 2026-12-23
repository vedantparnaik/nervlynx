// ROBOTIS's turtlebot3_obstacle_detection example, rewritten in C++ for the tuned ROS 2 setup.
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class ObstacleDetection : public rclcpp::Node {
public:
  ObstacleDetection() : Node("turtlebot3_obstacle_detection") {
    pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { scan_ = msg; });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { tick(); });
  }

private:
  void tick() {
    if (!scan_) return;
    const auto & r = scan_->ranges;
    float nearest = std::numeric_limits<float>::infinity();
    for (size_t i = 0; i < r.size(); ++i) {
      if ((i < r.size() / 4 || i >= r.size() * 3 / 4) && !std::isnan(r[i])) nearest = std::min(nearest, r[i]);
    }
    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now();
    out.twist.linear.x = nearest < 0.5f ? 0.0 : 0.2;
    pub_->publish(out);
  }

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleDetection>());
  rclcpp::shutdown();
}
