#pragma once
#include "ros2_velocity_inspector/monitor.hpp"
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QLabel>
#include <QPushButton>
#include <QTreeWidget>
#include <QWidget>

namespace ros2_velocity_inspector
{
class VelocityPlot : public QWidget
{
public:
  explicit VelocityPlot(QWidget * parent = nullptr);
  void show_stream(const Snapshot & snapshot, const std::string & key, int component);

protected:
  void paintEvent(QPaintEvent *) override;

private:
  std::vector<Sample> commands_, odometry_;
  Steady::time_point now_{};
  int component_{0};
};
class InspectorWidget : public QWidget
{
  Q_OBJECT

public:
  explicit InspectorWidget(std::shared_ptr<Monitor> monitor, QWidget * parent = nullptr);
  Options options() const;
  void set_options(Options options, bool monitoring);
  bool is_monitoring() const {return monitoring_;}

Q_SIGNALS:
  void configurationChanged();

private:
  void set_monitoring(bool monitoring);
  void refresh();
  void update_details();
  void rebuild_tree();
  std::string stream_key(const std::string & vertex) const;
  std::shared_ptr<Monitor> monitor_;
  Options options_;
  Snapshot snapshot_;
  QComboBox * command_, * odometry_, * component_;
  QPushButton * watch_;
  QDialog * details_dialog_, * settings_dialog_;
  QCheckBox * frozen_;
  QTreeWidget * tree_;
  QLabel * details_, * state_, * publisher_;
  QLabel * values_[3];
  VelocityPlot * plot_;
  QString topology_, catalog_, error_;
  bool monitoring_{false};
};
}  // namespace ros2_velocity_inspector
