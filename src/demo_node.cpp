#include "ros2_velocity_inspector/demo_node.hpp"
namespace ros2_velocity_inspector
{
DemoNode::DemoNode(const rclcpp::NodeOptions & options)
: Node("velocity_demo", options)
{
  const auto role = declare_parameter<std::string>("role", "source");
  if (role == "source") {
    declare_parameter<bool>("active", true);
    velocity_ = create_publisher<geometry_msgs::msg::Twist>("/velocity_inspector_demo/raw", 10);
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
          if (!get_parameter("active").as_bool()) {return;}
          auto message = std::make_unique<geometry_msgs::msg::Twist>();
          message->linear.x = 0.4; message->linear.y = 0.1; message->angular.z = 0.2;
          velocity_->publish(std::move(message));
    });
  } else if (role == "filter") {
    declare_parameter<double>("gain", 1.0); declare_parameter<bool>("suppress", false);
    velocity_ = create_publisher<geometry_msgs::msg::Twist>("/velocity_inspector_demo/base_input",
        10);
    input_ = create_subscription<geometry_msgs::msg::Twist>("/velocity_inspector_demo/raw", 10,
        [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
          auto output = std::make_unique<geometry_msgs::msg::Twist>(*message);
          const double gain =
          get_parameter("suppress").as_bool() ? 0.0 : get_parameter("gain").as_double();
          output->linear.x *= gain; output->linear.y *= gain; output->angular.z *= gain;
          velocity_->publish(std::move(output));
      });
  } else if (role == "base") {
    odometry_ = create_publisher<nav_msgs::msg::Odometry>("/velocity_inspector_demo/odom", 10);
    input_ = create_subscription<geometry_msgs::msg::Twist>("/velocity_inspector_demo/base_input",
        10,
        [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
          auto output = std::make_unique<nav_msgs::msg::Odometry>();
          output->header.stamp = now(); output->header.frame_id = "velocity_inspector_demo/odom";
          output->child_frame_id = "velocity_inspector_demo/base_link";
          output->pose.pose.orientation.w = 1.0; output->twist.twist = *message;
          odometry_->publish(std::move(output));
      });
  } else {throw std::invalid_argument("Demo role must be source, filter or base");}
}
}  // namespace ros2_velocity_inspector
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(ros2_velocity_inspector::DemoNode)
