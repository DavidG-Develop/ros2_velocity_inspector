#pragma once
#include "ros2_velocity_inspector/inspector_widget.hpp"
#include <rviz_common/panel.hpp>
#include <thread>
namespace ros2_velocity_inspector
{
class VelocityPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit VelocityPanel(QWidget * parent = nullptr);
  ~VelocityPanel() override;
  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private:
  std::shared_ptr<Monitor> monitor_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread worker_;
  InspectorWidget * widget_{nullptr};
  Options options_;
  bool monitoring_{false};
};
}  // namespace ros2_velocity_inspector
