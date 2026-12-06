#include "ros2_velocity_inspector/inspector_widget.hpp"
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QFontMetrics>
#include <QGridLayout>
#include <QHeaderView>
#include <QLineEdit>
#include <QPainter>
#include <QPainterPath>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <functional>

namespace ros2_velocity_inspector
{
VelocityPlot::VelocityPlot(QWidget * parent)
: QWidget(parent) {setMinimumHeight(150);}
void VelocityPlot::show_stream(const Snapshot & snapshot, const std::string & key, int component)
{
  const auto commands = snapshot.histories.find(key),
    odometry = snapshot.histories.find("odometry");
  commands_ = commands == snapshot.histories.end() ? std::vector<Sample>{} : commands->second;
  odometry_ = odometry == snapshot.histories.end() ? std::vector<Sample>{} : odometry->second;
  now_ = snapshot.captured_at; component_ = component; update();
}
void VelocityPlot::paintEvent(QPaintEvent *)
{
  QPainter painter(this); painter.setRenderHint(QPainter::Antialiasing);
  painter.fillRect(rect(), palette().brush(QPalette::Base));
  const QRectF area(60, 25, std::max(1, width() - 80), std::max(1, height() - 50));
  auto value = [this](const Sample & sample) {
      return component_ == 6 ? sample.planar_speed() : sample.velocity[component_];
    };
  double maximum = 0.1;
  for (const auto * samples : {&commands_, &odometry_}) {
    for (const auto & sample : *samples) {
      if (sample.valid && std::chrono::duration<double>(now_ - sample.received).count() <= 10) {
        maximum = std::max(maximum, std::abs(value(sample)) * 1.1);
      }
    }
  }
  painter.setPen(palette().color(QPalette::Text)); painter.drawRect(area);
  painter.drawText(3, 35, QString::number(maximum, 'f', 2));
  painter.drawText(3, height() - 20, QString::number(-maximum, 'f', 2));
  painter.drawText(60, height() - 2, "−10 s"); painter.drawText(width() - 40, height() - 2, "now");
  const QColor colors[] = {QColor(40, 140, 220), QColor(220, 130, 40)};
  int index = 0;
  for (const auto * samples : {&commands_, &odometry_}) {
    painter.setPen(QPen(colors[index], 1.8, index ? Qt::DashLine : Qt::SolidLine));
    painter.drawText(70 + index * 230, 17,
        index ? "Odometry (raw, child frame)" : "Selected velocity stream");
    QPainterPath path; bool started = false; int previous_pixel = -1;
    for (const auto & sample : *samples) {
      const double age = std::chrono::duration<double>(now_ - sample.received).count();
      if (age > 10 || !sample.valid) {started = false; continue;}
      const double x = area.right() - age / 10 * area.width();
      if (int(x) == previous_pixel) {continue;} previous_pixel = int(x);
      const double y = area.center().y() - value(sample) / maximum * area.height() / 2;
      if (started) {path.lineTo(x, y);} else {path.moveTo(x, y); started = true;}
    }
    painter.save(); painter.setClipRect(area); painter.drawPath(path); painter.restore(); ++index;
  }
}
std::string InspectorWidget::stream_key(const std::string & id) const
{
  auto it = snapshot_.graph.vertices.find(id); if (it == snapshot_.graph.vertices.end()) {
    return {};
  }
  const auto & v = it->second;
  if (v.kind == Kind::Publisher) {return v.id;}
  if (!v.type.empty()) {return topic_id(v.topic, v.type);}
  std::string result;
  for (const auto & pair : snapshot_.graph.vertices) {
    const auto & topic = pair.second;
    if (topic.kind == Kind::Topic && !topic.type.empty() && topic.topic == v.topic) {
      if (!result.empty()) {return {};} result = topic.id;
    }
  }
  return result;
}
void InspectorWidget::rebuild_tree()
{
  const auto selection = tree_->currentItem() ? tree_->currentItem()->data(0,
      Qt::UserRole).toString() : QString();
  std::set<QString> expanded;
  QTreeWidgetItemIterator it(tree_);
  while (*it) {
    if ((*it)->isExpanded()) {
      expanded.insert((*it)->data(0, Qt::UserRole + 1).toString());
    }
    ++it;
  }
  const bool first = tree_->topLevelItemCount() == 0; tree_->clear();
  std::map<std::string, std::vector<std::string>> upstream;
  for (const auto & edge : snapshot_.graph.edges) {
    upstream[edge.to].push_back(edge.from);
  }
  const auto final_types = std::count_if(snapshot_.graph.vertices.begin(),
      snapshot_.graph.vertices.end(),
      [this](const auto & pair) {
        return pair.second.kind == Kind::Topic &&
               pair.second.topic == snapshot_.options.cmd_vel_topic && !pair.second.type.empty();
                                                                                      });
  std::set<std::string> visited; size_t rows = 0;
  std::function<void(const std::string &, QTreeWidgetItem *, QString)> add;
  add = [&](const std::string & id, QTreeWidgetItem * parent, QString path) {
      if (++rows > snapshot_.options.max_vertices * 3) {return;}
      const auto & v = snapshot_.graph.vertices.at(id);
      const bool repeated = !visited.insert(id).second;
      path += "/" + QString::fromStdString(id);
      auto * item = parent;
      // Subscriber endpoints still belong to the graph; omit their extra rows in the compact tree.
      if ((v.kind != Kind::Subscriber || repeated) &&
        !(final_types == 1 && v.kind == Kind::Topic && id != snapshot_.graph.root &&
        v.topic == snapshot_.options.cmd_vel_topic))
      {
        item = parent ? new QTreeWidgetItem(parent) : new QTreeWidgetItem(tree_);
        QString label = QString::fromStdString(v.label);
        if (v.kind == Kind::Publisher) {label += " [publisher]";}
        if (repeated) {label += " [shared / cycle]";}
        item->setText(0, label); item->setToolTip(0, QString::fromStdString(v.id + "\n" + v.role +
          (v.ambiguous ? "\nDuplicate node name: instance association ambiguous" : "")));
        item->setData(0, Qt::UserRole, QString::fromStdString(id));
        item->setData(0, Qt::UserRole + 1, path);
        item->setExpanded(first || expanded.count(path));
        if (selection == QString::fromStdString(id)) {tree_->setCurrentItem(item);}
      }
      if (!repeated) {
        for (const auto & from : upstream[id]) {
          add(from, item, path);
        }
      }
    };
  if (!snapshot_.graph.root.empty()) {add(snapshot_.graph.root, nullptr, "");}
  if (!tree_->currentItem() && tree_->topLevelItemCount()) {
    tree_->setCurrentItem(tree_->topLevelItem(0));
  }
}
InspectorWidget::InspectorWidget(std::shared_ptr<Monitor> monitor, QWidget * parent)
: QWidget(parent), monitor_(std::move(monitor))
{
  setMinimumWidth(280);
  auto * layout = new QVBoxLayout(this); layout->setContentsMargins(6, 6, 6, 6);
  layout->addWidget(new QLabel("Base velocity topic"));
  auto * endpoint = new QHBoxLayout;
  command_ = new QComboBox; command_->setEditable(true); command_->setObjectName("command_topic");
  command_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  command_->setMinimumContentsLength(12);
  command_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  command_->lineEdit()->setPlaceholderText("Choose or enter /robot/cmd_vel");
  command_->setToolTip("Select the final velocity input that drives the robot base.");
  watch_ = new QPushButton("Monitor"); watch_->setCheckable(true);
  watch_->setObjectName("monitor_button");
  endpoint->addWidget(command_, 1); endpoint->addWidget(watch_); layout->addLayout(endpoint);
  state_ = new QLabel("Choose a base velocity topic to begin."); state_->setWordWrap(true);
  state_->setObjectName("monitor_status"); layout->addWidget(state_);
  auto * values = new QGridLayout;
  const QString names[] = {"Linear X", "Linear Y", "Angular Z"};
  for (int i = 0; i < 3; ++i) {
    values->addWidget(new QLabel(names[i]), 0, i);
    values_[i] = new QLabel("—");
    auto font = values_[i]->font(); font.setBold(true); values_[i]->setFont(font);
    values->addWidget(values_[i], 1, i);
  }
  layout->addLayout(values); publisher_ = new QLabel("Publisher: —");
  publisher_->setWordWrap(false);
  publisher_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  publisher_->setTextInteractionFlags(Qt::TextSelectableByMouse); layout->addWidget(publisher_);
  auto * actions = new QHBoxLayout;
  auto * details_button = new QPushButton("Details…");
  details_button->setObjectName("details_button");
  auto * settings_button = new QPushButton("Settings…");
  settings_button->setObjectName("settings_button");
  actions->addWidget(details_button); actions->addWidget(settings_button);
  layout->addLayout(actions);
  layout->addStretch();

  details_dialog_ = new QDialog(this); details_dialog_->setWindowTitle("Velocity pipeline");
  details_dialog_->setObjectName("velocity_details"); details_dialog_->resize(850, 580);
  auto * detail_layout = new QVBoxLayout(details_dialog_);
  tree_ = new QTreeWidget;
  tree_->setHeaderLabels({"Upstream stream", "State", "vx (m/s)", "vy (m/s)", "wz (rad/s)", "Hz",
      "Age (s)"});
  tree_->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
  tree_->header()->setStretchLastSection(false); detail_layout->addWidget(tree_, 1);
  details_ = new QLabel("Select a stream for values and publisher details.");
  details_->setWordWrap(true); details_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  detail_layout->addWidget(details_);
  auto * plot_controls = new QHBoxLayout;
  component_ = new QComboBox;
  component_->addItems({"Linear X", "Linear Y", "Linear Z", "Angular X", "Angular Y", "Angular Z",
      "Planar speed"});
  frozen_ = new QCheckBox("Freeze details"); plot_controls->addWidget(component_, 1);
  plot_controls->addWidget(frozen_);
  detail_layout->addLayout(plot_controls); plot_ = new VelocityPlot;
  detail_layout->addWidget(plot_);
  auto * explanation =
    new QLabel(
      "Processing links are inferred. Topic observations do not prove delivery or execution.");
  explanation->setWordWrap(true); detail_layout->addWidget(explanation);

  settings_dialog_ = new QDialog(this);
  settings_dialog_->setWindowTitle("Velocity monitor settings");
  settings_dialog_->setObjectName("velocity_settings"); settings_dialog_->resize(450, 130);
  auto * settings_layout = new QVBoxLayout(settings_dialog_); auto * form = new QFormLayout;
  odometry_ = new QComboBox; odometry_->setEditable(true);
  odometry_->setObjectName("odometry_topic");
  odometry_->lineEdit()->setPlaceholderText("Optional /robot/odom");
  form->addRow("Odometry", odometry_); settings_layout->addLayout(form);
  auto * help =
    new QLabel(
      "Optional measured velocity overlay. Values use the odometry child frame; no frame transform is applied.");
  help->setWordWrap(true); settings_layout->addWidget(help);
  auto * buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  settings_layout->addWidget(buttons);
  connect(buttons, &QDialogButtonBox::rejected, settings_dialog_, &QDialog::reject);
  connect(buttons, &QDialogButtonBox::accepted, this, [this, help] {
      const auto topic = odometry_->currentText().trimmed();
      if (!topic.isEmpty() && !topic.startsWith('/')) {
        help->setText("Start the topic name with /, or leave it blank to disable odometry.");
        odometry_->lineEdit()->selectAll(); odometry_->setFocus(); return;
      }
      options_.odom_topic = topic.toStdString(); settings_dialog_->accept();
      if (monitoring_) {set_monitoring(true);} else {Q_EMIT configurationChanged();}
  });
  connect(details_button, &QPushButton::clicked, this, [this] {
      details_dialog_->show(); details_dialog_->raise(); details_dialog_->activateWindow();
      refresh();
  });
  connect(settings_button, &QPushButton::clicked, this, [this, help] {
      help->setText(
        "Optional measured velocity overlay. Values use the odometry child frame; no frame transform is applied.");
      odometry_->setEditText(QString::fromStdString(options_.odom_topic));
      settings_dialog_->show(); settings_dialog_->raise(); settings_dialog_->activateWindow();
  });
  connect(watch_, &QPushButton::toggled, this, &InspectorWidget::set_monitoring);
  connect(command_, &QComboBox::editTextChanged, this, [this] {
      error_.clear(); Q_EMIT configurationChanged();
                                                                                                             });
  auto apply_topic = [this] {
      if (monitoring_ &&
        command_->currentText().trimmed().toStdString() != options_.cmd_vel_topic)
      {
        set_monitoring(true);
      }
    };
  connect(command_, QOverload<int>::of(&QComboBox::activated), this, [apply_topic](int) {
      apply_topic();
                                                                                                       });
  connect(command_->lineEdit(), &QLineEdit::editingFinished, this, apply_topic);
  auto * timer = new QTimer(this); connect(timer, &QTimer::timeout, this, [this] {refresh();});
  timer->start(100);
}
Options InspectorWidget::options() const
{
  auto result = options_; result.cmd_vel_topic = command_->currentText().trimmed().toStdString();
  return result;
}
void InspectorWidget::set_options(Options options, bool monitoring)
{
  options_ = std::move(options); const QSignalBlocker blocker(command_);
  command_->setEditText(QString::fromStdString(options_.cmd_vel_topic));
  odometry_->setEditText(QString::fromStdString(options_.odom_topic));
  set_monitoring(monitoring && !options_.cmd_vel_topic.empty());
}
void InspectorWidget::set_monitoring(bool monitoring)
{
  error_.clear();
  try {
    if (monitoring) {options_ = options(); monitor_->configure(options_);} else {
      monitor_->disconnect();
    }
  } catch (const std::exception & e) {
    error_ = e.what(); monitoring = false; monitor_->disconnect();
  }
  monitoring_ = monitoring;
  const QSignalBlocker blocker(watch_); watch_->setChecked(monitoring);
  watch_->setText(monitoring ? "Disconnect" : "Monitor");
  Q_EMIT configurationChanged(); refresh();
}
void InspectorWidget::refresh()
{
  const bool update_popup = details_dialog_->isVisible() && !frozen_->isChecked();
  snapshot_ = monitor_->snapshot(update_popup);
  QString catalog; std::set<std::string> commands, odometry;
  for (const auto & endpoint : snapshot_.inventory) {
    catalog += QString::fromStdString(endpoint.id);
    (velocity_type(endpoint.type) ? commands : odometry).insert(endpoint.topic);
  }
  if (catalog != catalog_) {
    catalog_ = catalog;
    const auto command = command_->currentText(), odom = odometry_->currentText();
    const QSignalBlocker block_command(command_), block_odom(odometry_);
    command_->clear(); odometry_->clear(); odometry_->addItem("");
    for (const auto & name : commands) {
      command_->addItem(QString::fromStdString(name));
    }
    for (const auto & name : odometry) {
      odometry_->addItem(QString::fromStdString(name));
    }
    command_->setEditText(command); odometry_->setEditText(odom);
  }
  const auto found = snapshot_.statistics.find(stream_key(snapshot_.graph.root));
  const auto * s = found == snapshot_.statistics.end() ? nullptr : &found->second;
  QString status = monitoring_ ? "Waiting for messages…" : "Choose a base velocity topic to begin.";
  if (monitoring_ && s) {
    const auto state = s->activity == Activity::Zero ? "Zero command" :
      s->activity == Activity::Nonzero ? "Receiving" :
      s->activity == Activity::Inactive ? "No recent messages" : "Invalid velocity";
    status = QString::fromUtf8(state) +
      QString(" · %1 Hz · %2 s old").arg(s->frequency, 0, 'f', 1).arg(s->age, 0, 'f', 2);
  }
  if (!error_.isEmpty()) {status = error_;} else if (!snapshot_.errors.empty()) {
    status = QString::fromStdString(snapshot_.errors.front());
  }
  state_->setText(status);
  for (int i = 0; i < 3; ++i) {
    values_[i]->setText(monitoring_ && s && s->latest && s->latest->valid ?
      QString::number(s->latest->velocity[i == 2 ? 5 : i], 'f',
        2) + (i == 2 ? " rad/s" : " m/s") : "—");
  }
  QString publisher = "Publisher: —";
  if (monitoring_ && s && s->latest) {
    const auto id = s->latest->publisher; const auto endpoint = snapshot_.graph.endpoints.find(id);
    publisher = "Publisher: " + (endpoint ==
      snapshot_.graph.endpoints.end() ? QString("unknown") :
      QString::fromStdString(endpoint->second.node));
    const auto count = std::count_if(snapshot_.graph.endpoints.begin(),
        snapshot_.graph.endpoints.end(),
        [this](const auto & pair) {
          return pair.second.publisher && pair.second.topic == snapshot_.options.cmd_vel_topic;
                                                                                                                        });
    if (count > 1) {publisher += QString(" (%1 visible)").arg(count);}
  }
  publisher_->setText(publisher_->fontMetrics().elidedText(publisher, Qt::ElideMiddle,
      publisher_->width()));
  publisher_->setToolTip(publisher +
      "\nPublisher of the last received command, where middleware metadata permits identification.");
  command_->setToolTip("Final velocity input: " + command_->currentText());
  if (update_popup) {update_details();}
}
void InspectorWidget::update_details()
{
  QString topology;
  for (const auto & v : snapshot_.graph.vertices) {
    topology += QString::fromStdString(v.first);
  }
  for (const auto & edge : snapshot_.graph.edges) {
    topology += QString::fromStdString(edge.from + edge.to);
  }
  if (topology != topology_) {topology_ = topology; rebuild_tree();}
  QTreeWidgetItemIterator it(tree_);
  while (*it) {
    auto * item = *it; ++it;
    const auto key = stream_key(item->data(0, Qt::UserRole).toString().toStdString());
    const auto found = snapshot_.statistics.find(key);
    const auto * s = found == snapshot_.statistics.end() ? nullptr : &found->second;
    item->setText(1, s ? QString::fromStdString(activity_name(s->activity)) : "Not observed");
    for (int i = 0; i < 3; ++i) {
      item->setText(i + 2,
          s && s->latest ? QString::number(s->latest->velocity[i == 2 ? 5 : i], 'f', 3) : "—");
    }
    item->setText(5, s ? QString::number(s->frequency, 'f', 1) : "—");
    item->setText(6, s ? QString::number(s->age, 'f', 2) : "—");
  }
  const auto selected = tree_->currentItem() ? tree_->currentItem()->data(0,
      Qt::UserRole).toString().toStdString() : "";
  const auto key = stream_key(selected); const auto found = snapshot_.statistics.find(key);
  QString text = "Select a stream for values and publisher details.";
  if (found != snapshot_.statistics.end() && found->second.latest) {
    const auto & s = found->second; const auto & sample = *s.latest;
    QStringList components; for (double value : sample.velocity) {
      components << QString::number(value, 'f', 3);
    }
    text = QString("%1\n[vx vy vz wx wy wz] = [%2] · %3 messages · jitter %4 ms")
      .arg(QString::fromStdString(sample.topic)).arg(components.join(" ")).arg(s.count).arg(
        s.jitter * 1000, 0, 'f', 2);
  }
  if (snapshot_.graph.cycle) {text += "\nPossible velocity cycle.";}
  if (snapshot_.graph.truncated) {text += "\nDiscovery limit reached.";}
  details_->setText(text); plot_->show_stream(snapshot_, key, component_->currentIndex());
}
}  // namespace ros2_velocity_inspector
