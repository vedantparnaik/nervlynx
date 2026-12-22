// The motor board as a ros2_control hardware component, for diff_drive_controller.
#include "board.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace break_rover {

class BoardHardware : public hardware_interface::SystemInterface {
 public:
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    for (const char* side : {"left", "right"}) {
      const std::string joint = std::string(side) + "_wheel_joint/";
      set_state(joint + "position", 0.0);
      set_state(joint + "velocity", 0.0);
      set_command(joint + "velocity", 0.0);
    }
    motors_.stop();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    motors_.stop();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration& period) override {
    for (const char* side : {"left", "right"}) {  // perfect wheels: they turn as commanded
      const std::string joint = std::string(side) + "_wheel_joint/";
      const double speed = command(joint);
      set_state(joint + "velocity", speed);
      set_state(joint + "position", get_state(joint + "position") + speed * period.seconds());
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override {
    constexpr double kFullSpeed = 20.0;  // rad/s at 100% duty
    motors_.drive(command("left_wheel_joint/") / kFullSpeed, command("right_wheel_joint/") / kFullSpeed);
    return hardware_interface::return_type::OK;
  }

 private:
  double command(const std::string& joint) const {
    const double speed = get_command(joint + "velocity");
    return std::isfinite(speed) ? speed : 0.0;
  }
  Motors motors_;
};

}  // namespace break_rover

PLUGINLIB_EXPORT_CLASS(break_rover::BoardHardware, hardware_interface::SystemInterface)
