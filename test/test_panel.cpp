#include <gtest/gtest.h>
#include "ros2_velocity_inspector/velocity_panel.hpp"
#include <QApplication>
#include <QDialogButtonBox>
#include <QPointer>
#include <QLineEdit>
#include <pluginlib/class_loader.hpp>
#include <cstdlib>
#include <thread>
using namespace ros2_velocity_inspector;
TEST(Panel, PluginLoadLiveSummaryPopupsPersistenceAndUnload)
{
  int argc = 1; char name[] = "test_panel"; char * argv[] = {name, nullptr};
  QApplication app(argc, argv); rclcpp::init(0, nullptr);
  {
    auto source = std::make_shared<rclcpp::Node>("operator", "/inspector_panel_test");
    auto publisher = source->create_publisher<geometry_msgs::msg::Twist>("input", 10);
    auto subscriber = source->create_subscription<geometry_msgs::msg::Twist>("input", 10,
        [](geometry_msgs::msg::Twist::ConstSharedPtr) {});
    auto odometry = source->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(source);
    double velocity = 0.4;
    auto spin = [&](int millis) {
        const auto end = Steady::now() + std::chrono::milliseconds(millis);
        while (Steady::now() < end) {
          geometry_msgs::msg::Twist command; command.linear.x = velocity;
          publisher->publish(command);
          nav_msgs::msg::Odometry o; o.child_frame_id = "base_link"; o.twist.twist = command;
          odometry->publish(o);
          executor.spin_some(); app.processEvents();
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      };
    pluginlib::ClassLoader<rviz_common::Panel> loader("rviz_common", "rviz_common::Panel");
    auto panel = loader.createUniqueInstance("ros2_velocity_inspector/VelocityInspector");
    // RViz supplies a display context in production; nullptr exercises the default ROS context.
    panel->initialize(nullptr); panel->resize(340, 210); panel->show();
    rviz_common::Config saved;
    saved.mapSetValue("CommandTopic", "/inspector_panel_test/input");
    saved.mapSetValue("OdometryTopic", "/inspector_panel_test/odom");
    saved.mapSetValue("Monitoring", true);
    panel->load(saved); spin(1600);
    auto * widget = panel->findChild<InspectorWidget *>(); ASSERT_NE(widget, nullptr);
    EXPECT_TRUE(widget->is_monitoring());
    auto * summary = panel->findChild<QLabel *>("monitor_status"); ASSERT_NE(summary, nullptr);
    EXPECT_TRUE(summary->text().contains("Hz"));
    auto * details = panel->findChild<QDialog *>("velocity_details");
    auto * settings = panel->findChild<QDialog *>("velocity_settings");
    ASSERT_NE(details, nullptr); ASSERT_NE(settings, nullptr);
    EXPECT_FALSE(details->isVisible()); EXPECT_FALSE(settings->isVisible());
    EXPECT_LT(panel->sizeHint().height(), 300);
    auto * details_button = panel->findChild<QPushButton *>("details_button");
    ASSERT_NE(details_button, nullptr);
    details_button->click(); spin(200); EXPECT_TRUE(details->isVisible());
    auto * tree = details->findChild<QTreeWidget *>(); ASSERT_NE(tree, nullptr);
    EXPECT_EQ(tree->topLevelItemCount(), 1); EXPECT_GT(tree->topLevelItem(0)->childCount(), 0);
    auto * freeze = details->findChild<QCheckBox *>(); ASSERT_NE(freeze, nullptr);
    freeze->setChecked(true); velocity = 0; spin(200);
    EXPECT_TRUE(summary->text().contains("Zero"));
    EXPECT_EQ(tree->topLevelItem(0)->text(2),
      "0.400") << "Freezing details must leave the panel live";
    velocity = 0.4; spin(100);
    if (const char * path = std::getenv("INSPECTOR_PANEL_SCREENSHOT")) {
      EXPECT_TRUE(panel->grab().save(path));
    }
    if (const char * path = std::getenv("INSPECTOR_DETAILS_SCREENSHOT")) {
      EXPECT_TRUE(details->grab().save(path));
    }
    details->close(); details_button->click(); EXPECT_TRUE(details->isVisible());
    EXPECT_EQ(panel->findChildren<QDialog *>("velocity_details").size(), 1);
    auto * settings_button = panel->findChild<QPushButton *>("settings_button");
    settings_button->click();
    EXPECT_TRUE(settings->isVisible());
    auto * odometry_topic = settings->findChild<QComboBox *>("odometry_topic");
    ASSERT_NE(odometry_topic, nullptr);
    odometry_topic->setEditText("/cancelled"); settings->reject();
    EXPECT_EQ(widget->options().odom_topic, "/inspector_panel_test/odom");
    rviz_common::Config restored; panel->save(restored); QString topic; bool monitoring = false;
    EXPECT_TRUE(restored.mapGetString("CommandTopic", &topic));
    EXPECT_EQ(topic, "/inspector_panel_test/input");
    EXPECT_TRUE(restored.mapGetBool("Monitoring", &monitoring)); EXPECT_TRUE(monitoring);
    auto * command_topic = panel->findChild<QComboBox *>("command_topic");
    ASSERT_NE(command_topic, nullptr);
    command_topic->setEditText("missing-slash");
    QMetaObject::invokeMethod(command_topic->lineEdit(), "editingFinished");
    EXPECT_FALSE(widget->is_monitoring()); EXPECT_TRUE(summary->text().contains("absolute"));
    panel->load(restored); spin(200); EXPECT_TRUE(widget->is_monitoring());
    QPointer<QDialog> details_guard(details), settings_guard(settings);
    panel.reset(); app.processEvents();
    EXPECT_TRUE(details_guard.isNull()); EXPECT_TRUE(settings_guard.isNull());
    EXPECT_TRUE(rclcpp::ok()) << "Removing a panel must not shut down the RViz context";
    executor.cancel();
  }
  rclcpp::shutdown();
}
