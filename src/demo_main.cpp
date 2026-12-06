#include "ros2_velocity_inspector/demo_node.hpp"
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<ros2_velocity_inspector::DemoNode>());
  } catch (const rclcpp::exceptions::RCLError & error) {
    // Ctrl-C may invalidate the context while a demo node is still starting.
    if (rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("velocity_demo"), "%s", error.what());
      result = 1;
    }
  }
  rclcpp::shutdown(); return result;
}
