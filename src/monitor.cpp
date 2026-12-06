#include "ros2_velocity_inspector/monitor.hpp"
#include <algorithm>
#include <rmw/rmw.h>
#include <rmw/error_handling.h>

namespace ros2_velocity_inspector
{
std::string identify_publisher(
  const rmw_gid_t & gid, const std::vector<Endpoint> & endpoints,
  const std::string & topic, const std::string & type)
{
  if (!gid.implementation_identifier || std::all_of(std::begin(gid.data), std::end(gid.data),
    [](uint8_t v) {return v == 0;})) {return {};}
  std::string match;
  for (const auto & e : endpoints) {
    if (!e.publisher || e.topic != topic || e.type != type) {continue;}
    rmw_gid_t candidate{};
    candidate.implementation_identifier = gid.implementation_identifier;
    std::copy(e.gid.begin(), e.gid.end(), candidate.data);
    bool equal = false;
    if (rmw_compare_gids_equal(&gid, &candidate, &equal) != RMW_RET_OK) {
      rmw_reset_error(); continue;
    }
    if (equal) {
      if (!match.empty()) {return {};}
      match = e.id;
    }
  }
  return match;
}
Monitor::Monitor(const rclcpp::NodeOptions & options)
: Node("velocity_inspector_monitor", rclcpp::NodeOptions(options).use_intra_process_comms(false))
{
  timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] {tick();});
}
void Monitor::configure(Options options)
{
  if (options.cmd_vel_topic.empty() || options.cmd_vel_topic.front() != '/' ||
    (!options.odom_topic.empty() && options.odom_topic.front() != '/'))
  {
    throw std::invalid_argument("Enter absolute ROS topic names, for example /robot/cmd_vel");
  }
  if (options.max_depth > 128 || !options.max_vertices || options.max_vertices > 10000) {
    throw std::invalid_argument("Invalid discovery limits");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  pending_ = std::move(options);
  disconnect_requested_ = false;
}
void Monitor::disconnect()
{std::lock_guard<std::mutex> lock(mutex_); pending_.reset(); disconnect_requested_ = true;}
void Monitor::request_refresh()
{
  std::lock_guard<std::mutex> lock(mutex_); refresh_requested_ = true;
}
Sample Monitor::normalize(const geometry_msgs::msg::Twist & m) const
{
  Sample sample;
  sample.velocity = {m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.y, m.angular.z};
  sample.received = Steady::now();
  for (double v : sample.velocity) {
    sample.valid = sample.valid && std::isfinite(v);
  }
  return sample;
}
void Monitor::receive(Sample sample, const rclcpp::MessageInfo & info, bool odometry)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!state_.connected) {return;}
  const auto & metadata = info.get_rmw_message_info();
  sample.publisher = identify_publisher(metadata.publisher_gid, state_.inventory, sample.topic,
      sample.type);
  auto key = odometry ? "odometry" : topic_id(sample.topic, sample.type);
  streams_[key].add(sample, state_.settings);
  // Unknown metadata is one bounded aggregate stream; never guess a publisher.
  if (!odometry) {
    key = sample.publisher.empty() ? "unknown:" + key : sample.publisher;
    streams_[key].add(std::move(sample), state_.settings);
  }
}
void Monitor::tick()
{
  bool refresh_now = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (disconnect_requested_ || pending_) {
      subscriptions_.clear(); streams_.clear(); state_ = Snapshot{};
      disconnect_requested_ = false;
      if (pending_) {
        state_.options = *pending_;
        state_.connected = true; pending_.reset();
      }
      refresh_requested_ = true;
    }
    const auto now = Steady::now();
    refresh_now = refresh_requested_ || (
      std::chrono::duration<double>(now - last_refresh_).count() >=
      1.0);
    if (refresh_now) {refresh_requested_ = false; last_refresh_ = now;}
  }
  if (refresh_now) {
    try {
      refresh();
    } catch (const std::exception & e) {
      std::lock_guard<std::mutex> lock(mutex_);
      state_.errors = {std::string("Graph refresh failed; retaining previous snapshot: ") +
        e.what()};
    }
  }

}
void Monitor::refresh()
{
  std::vector<Endpoint> inventory;
  const auto names = get_node_names();
  const auto topics = get_topic_names_and_types();
  size_t inspected = 0;
  for (const auto & entry : topics) {
    if (++inspected > 10000) {break;}
    if (std::none_of(entry.second.begin(), entry.second.end(), [](const std::string & type) {
        return velocity_type(type) || type == "nav_msgs/msg/Odometry";
      })) {continue;}
    for (const bool publisher : {true, false}) {
      const auto infos = publisher ? get_publishers_info_by_topic(entry.first) :
        get_subscriptions_info_by_topic(entry.first);
      for (const auto & info : infos) {
        if (!velocity_type(info.topic_type()) && info.topic_type() != "nav_msgs/msg/Odometry") {
          continue;
        }
        const auto node = (info.node_namespace() ==
          "/" ? "/" : info.node_namespace() + "/") + info.node_name();
        if (node == get_fully_qualified_name()) {continue;}
        Endpoint e;
        e.topic = entry.first; e.type = info.topic_type(); e.node = node;
        e.node_namespace = info.node_namespace(); e.publisher = publisher;
        e.gid = info.endpoint_gid(); e.qos = info.qos_profile().get_rmw_qos_profile();
        e.ambiguous = std::count(names.begin(), names.end(), node) > 1;
        e.id = std::string(publisher ? "pub:" : "sub:") + gid_string(e.gid) + "|" + e.topic + "|" +
          e.type;
        inventory.push_back(std::move(e));
      }
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  state_.inventory = std::move(inventory);
  state_.errors.clear();
  if (!state_.connected) {return;}
  state_.graph = discover(state_.inventory, state_.options);
  std::map<std::string, std::pair<std::string, std::string>> wanted;
  for (const auto & entry : state_.graph.vertices) {
    const auto & v = entry.second;
    if (v.kind == Kind::Topic && velocity_type(v.type)) {wanted[v.id] = {v.topic, v.type};}
  }
  // Keep the final topic monitored before publishers appear. Its type is discovered later.
  if (!state_.options.odom_topic.empty()) {
    wanted["odometry"] = {state_.options.odom_topic, "nav_msgs/msg/Odometry"};
  }
  for (auto it = subscriptions_.begin(); it != subscriptions_.end(); ) {
    if (!wanted.count(it->first)) {it = subscriptions_.erase(it);} else {++it;}
  }
  std::set<std::string> retained;
  for (const auto & entry : wanted) {
    retained.insert(entry.first);
    retained.insert("unknown:" + entry.first);
    if (subscriptions_.count(entry.first)) {continue;}
    const auto topic = entry.second.first, type = entry.second.second;
    // Best-effort / volatile is compatible with both reliability/durability offers.
    // It intentionally does not retrieve historical transient-local commands.
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(50)).best_effort().durability_volatile();
    try {
      if (type == "geometry_msgs/msg/Twist") {
        subscriptions_[entry.first] = create_subscription<geometry_msgs::msg::Twist>(topic, qos,
            [this, topic, type](geometry_msgs::msg::Twist::ConstSharedPtr m,
            const rclcpp::MessageInfo & info) {
              auto s = normalize(*m); s.topic = topic; s.type = type; receive(std::move(s), info);
          });
      } else if (type == "geometry_msgs/msg/TwistStamped") {
        subscriptions_[entry.first] = create_subscription<geometry_msgs::msg::TwistStamped>(topic,
            qos,
            [this, topic, type](geometry_msgs::msg::TwistStamped::ConstSharedPtr m,
            const rclcpp::MessageInfo & info) {
              auto s = normalize(m->twist); s.topic = topic; s.type = type; s.stamped = true;
              s.frame = m->header.frame_id;
              receive(std::move(s), info);
          });
      } else {
        subscriptions_[entry.first] = create_subscription<nav_msgs::msg::Odometry>(topic, qos,
            [this, topic, type](nav_msgs::msg::Odometry::ConstSharedPtr m,
            const rclcpp::MessageInfo & info) {
              auto s = normalize(m->twist.twist); s.topic = topic; s.type = type; s.stamped = true;
              s.frame = m->header.frame_id;
              s.child_frame = m->child_frame_id;
              receive(std::move(s), info, true);
          });
      }
    } catch (const std::exception & e) {
      state_.errors.push_back(topic + ": " + e.what());
    }
  }
  for (const auto & entry : state_.graph.endpoints) {
    retained.insert(entry.first);
  }
  for (auto it = streams_.begin(); it != streams_.end(); ) {
    if (!retained.count(it->first)) {it = streams_.erase(it);} else {++it;}
  }
}
Snapshot Monitor::snapshot(bool include_history) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  Snapshot out = state_;
  const auto now = Steady::now();
  out.captured_at = now;
  for (const auto & entry : streams_) {
    out.statistics[entry.first] = entry.second.statistics(now, state_.settings);
    if (include_history) {
      out.histories[entry.first] = entry.second.history(now, state_.settings.history_duration);
    }
  }
  return out;
}
}  // namespace ros2_velocity_inspector
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(ros2_velocity_inspector::Monitor)
