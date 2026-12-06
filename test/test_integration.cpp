#include <gtest/gtest.h>
#include "ros2_velocity_inspector/monitor.hpp"
#include <thread>
using namespace ros2_velocity_inspector;
TEST(Integration, DiscoveryIdentityMixedRestartAndOdometry)
{
  rclcpp::init(0, nullptr);
  {
    auto monitor = std::make_shared<Monitor>();
    auto source = std::make_shared<rclcpp::Node>("source", "/inspector_test");
    auto filter = std::make_shared<rclcpp::Node>("filter", "/inspector_test");
    auto base = std::make_shared<rclcpp::Node>("base", "/inspector_test");
    auto pub1 = source->create_publisher<geometry_msgs::msg::Twist>("input",
      rclcpp::QoS(10).reliable());
    auto pub2 = source->create_publisher<geometry_msgs::msg::Twist>("input",
      rclcpp::QoS(10).best_effort());
    auto out = filter->create_publisher<geometry_msgs::msg::TwistStamped>("final", 10);
    auto sub = filter->create_subscription<geometry_msgs::msg::Twist>("input",
      rclcpp::QoS(10).best_effort(),
        [out](geometry_msgs::msg::Twist::ConstSharedPtr m) {
          geometry_msgs::msg::TwistStamped s; s.twist = *m; s.header.frame_id = "base_link";
          out->publish(s);
      });
    auto sink = base->create_subscription<geometry_msgs::msg::TwistStamped>("final", 10,
        [](geometry_msgs::msg::TwistStamped::ConstSharedPtr) {});
    auto odom = base->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    rclcpp::executors::SingleThreadedExecutor executor;
    for (auto node : std::vector<rclcpp::Node::SharedPtr>{monitor, source, filter, base}) {
      executor.add_node(node);
    }
    auto spin = [&](double seconds) {
        const auto end = Steady::now() + std::chrono::duration<double>(seconds);
        while (Steady::now() < end) {
          geometry_msgs::msg::Twist m; m.linear.x = 0.4; pub1->publish(m); if (pub2) {
            pub2->publish(m);
          }
          nav_msgs::msg::Odometry o; o.child_frame_id = "base_link"; o.twist.twist = m;
          odom->publish(o);
          executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      };
    Options p; p.cmd_vel_topic = "/inspector_test/final"; p.odom_topic = "/inspector_test/odom";
    p.namespace_filter = "/inspector_test";
    monitor->configure(p); spin(3); auto snap = monitor->snapshot();
    EXPECT_EQ(snap.graph.endpoints.size(), 5u);
    EXPECT_TRUE(snap.statistics.count(topic_id("/inspector_test/input",
      "geometry_msgs/msg/Twist")));
    ASSERT_TRUE(snap.statistics.count("odometry"));
    EXPECT_GT(snap.statistics.at("odometry").count, 5u);
    size_t identified = 0; std::set<std::string> original;
    for (const auto & e : snap.graph.endpoints) {
      if (e.second.publisher && e.second.topic == "/inspector_test/input") {
        original.insert(e.first);
        if (snap.statistics.count(e.first) && snap.statistics.at(e.first).count > 5) {++identified;}
      }
    }
    const char * rmw = std::getenv("RMW_IMPLEMENTATION");
    if (rmw && std::string(rmw) == "rmw_cyclonedds_cpp") {
      EXPECT_EQ(identified,
        0u) << "Revisit documented publication-handle limitation if middleware changes";
      EXPECT_GT(snap.statistics.at("unknown:" + topic_id("/inspector_test/input",
        "geometry_msgs/msg/Twist")).count, 5u);
    } else {EXPECT_EQ(identified, 2u);}
    pub2.reset(); spin(1);
    pub2 = source->create_publisher<geometry_msgs::msg::Twist>("input",
      rclcpp::QoS(10).best_effort());
    spin(2); snap = monitor->snapshot(); bool new_gid = false;
    for (const auto & e : snap.graph.endpoints) {
      if (e.second.publisher && e.second.topic == "/inspector_test/input" &&
        !original.count(e.first)) {new_gid = true;}
    }
    EXPECT_TRUE(new_gid);
    p.cmd_vel_topic = "/inspector_test/not_yet_available"; p.odom_topic.clear();
    monitor->configure(p); spin(0.5); snap = monitor->snapshot();
    EXPECT_TRUE(snap.statistics.empty()); EXPECT_EQ(snap.graph.vertices.size(), 1u);
    monitor->disconnect(); spin(0.3); EXPECT_FALSE(monitor->snapshot().connected);
    executor.cancel();
  }
  rclcpp::shutdown();
}
