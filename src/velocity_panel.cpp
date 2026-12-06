#include "ros2_velocity_inspector/velocity_panel.hpp"
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace ros2_velocity_inspector
{
VelocityPanel::VelocityPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * panel_layout = new QVBoxLayout(this); panel_layout->setContentsMargins(0, 0, 0, 0);
}
VelocityPanel::~VelocityPanel()
{
  if (executor_) {executor_->cancel();}
  if (worker_.joinable()) {worker_.join();}
  // Child dialogs and widgets close with this panel. The RViz ROS context remains running.
}
void VelocityPanel::onInitialize()
{
  if (monitor_) {return;}
  rclcpp::Context::SharedPtr context = rclcpp::contexts::get_global_default_context();
  if (getDisplayContext()) {
    auto node = getDisplayContext()->getRosNodeAbstraction().lock();
    if (node) {context = node->get_raw_node()->get_node_base_interface()->get_context();}
  }
  monitor_ =
    std::make_shared<Monitor>(rclcpp::NodeOptions().context(context).use_global_arguments(false));
  rclcpp::ExecutorOptions executor_options; executor_options.context = context;
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
  executor_->add_node(monitor_);
  widget_ = new InspectorWidget(monitor_, this); layout()->addWidget(widget_);
  connect(widget_, &InspectorWidget::configurationChanged, this,
      &rviz_common::Panel::configChanged);
  {
    const QSignalBlocker blocker(widget_); widget_->set_options(options_, monitoring_);
  }
  worker_ = std::thread([this] {
        try {
          executor_->spin();
        } catch (const std::exception & e) {
          RCLCPP_ERROR(monitor_->get_logger(), "Velocity monitor stopped: %s", e.what());
        }
  });
}
void VelocityPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config); QString command, odometry;
  config.mapGetString("CommandTopic", &command); config.mapGetString("OdometryTopic", &odometry);
  options_.cmd_vel_topic = command.toStdString(); options_.odom_topic = odometry.toStdString();
  config.mapGetBool("Monitoring", &monitoring_);
  if (widget_) {const QSignalBlocker blocker(widget_); widget_->set_options(options_, monitoring_);}
}
void VelocityPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config); const auto options = widget_ ? widget_->options() : options_;
  config.mapSetValue("CommandTopic", QString::fromStdString(options.cmd_vel_topic));
  config.mapSetValue("OdometryTopic", QString::fromStdString(options.odom_topic));
  config.mapSetValue("Monitoring", widget_ ? widget_->is_monitoring() : monitoring_);
}
}  // namespace ros2_velocity_inspector
PLUGINLIB_EXPORT_CLASS(ros2_velocity_inspector::VelocityPanel, rviz_common::Panel)
