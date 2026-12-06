#pragma once
#include "ros2_velocity_inspector/model.hpp"
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace ros2_velocity_inspector
{
struct Snapshot
{
  Steady::time_point captured_at{};
  Graph graph;
  std::vector<Endpoint> inventory;
  std::map<std::string, Statistics> statistics;
  std::map<std::string, std::vector<Sample>> histories;
  std::vector<std::string> errors;
  Options options;
  Settings settings;
  bool connected{false};
};
// Executor ownership belongs to the host; the component only monitors topics.
class Monitor : public rclcpp::Node
{
public:
  explicit Monitor(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  void configure(Options options);
  void disconnect();
  void request_refresh();
  Snapshot snapshot(bool include_history = true) const;

private:
  void tick();
  void refresh();
  void receive(Sample sample, const rclcpp::MessageInfo & info, bool odometry = false);
  Sample normalize(const geometry_msgs::msg::Twist & twist) const;
  mutable std::mutex mutex_;
  Snapshot state_;
  std::map<std::string, Stream> streams_;
  std::map<std::string, rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::optional<Options> pending_;
  bool disconnect_requested_{false}, refresh_requested_{true};
  Steady::time_point last_refresh_{};
  rclcpp::TimerBase::SharedPtr timer_;
};
std::string identify_publisher(
  const rmw_gid_t & gid, const std::vector<Endpoint> & endpoints,
  const std::string & topic, const std::string & type);
}  // namespace ros2_velocity_inspector
