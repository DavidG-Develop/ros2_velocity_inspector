#include <gtest/gtest.h>
#include <QApplication>
#include <pluginlib/class_loader.hpp>
#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <filesystem>

// Do not link velocity_panel: exercise the installed library lookup used by RViz.
TEST(InstalledPlugin, ResolvesAndLoadsWithoutPrelinking)
{
  int argc = 1; char name[] = "test_plugin_load"; char * argv[] = {name, nullptr};
  QApplication app(argc, argv); rclcpp::init(0, nullptr);
  {
    pluginlib::ClassLoader<rviz_common::Panel> loader("rviz_common", "rviz_common::Panel");
    const std::string alias = "ros2_velocity_inspector/VelocityInspector";
    EXPECT_FALSE(loader.isClassLoaded(alias));
    EXPECT_EQ(loader.getClassPackage(alias), "ros2_velocity_inspector");
    const auto manifest = std::filesystem::path(loader.getPluginManifestPath(alias));
    const auto expected = std::filesystem::path(INSPECTOR_INSTALL_PREFIX) / "share" /
      "ros2_velocity_inspector";
    ASSERT_EQ(manifest.parent_path(), expected)
      <<
      "A different installation is shadowing the package under test. Source the current workspace in a clean terminal.";
    const auto library = loader.getClassLibraryPath(alias);
    EXPECT_TRUE(std::filesystem::is_regular_file(library));
    auto panel = loader.createUniqueInstance(alias);
    panel->initialize(nullptr); panel->show(); app.processEvents();
    panel.reset();
    EXPECT_TRUE(rclcpp::ok());
  }
  rclcpp::shutdown();
}
