#include "ros2_velocity_inspector/model.hpp"
#include <algorithm>
#include <functional>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace ros2_velocity_inspector
{
std::string gid_string(const Gid & gid)
{
  std::ostringstream s;
  for (auto byte : gid) {
    s << std::hex << std::setw(2) << std::setfill('0') << int(byte);
  }
  return s.str();
}
bool velocity_type(const std::string & type)
{
  return type == "geometry_msgs/msg/Twist" || type == "geometry_msgs/msg/TwistStamped";
}
bool in_namespace(const std::string & name, const std::string & filter)
{
  if (filter.empty() || filter == "/") {return true;}
  auto ns = filter;
  while (ns.size() > 1 && ns.back() == '/') {ns.pop_back();}
  return name == ns || name.rfind(ns + "/", 0) == 0;
}
std::string topic_id(const std::string & topic, const std::string & type)
{return "topic:" + topic + "|" + type;}
std::optional<double> Sample::direction(double tolerance) const
{
  if (!valid || planar_speed() <= tolerance) {return std::nullopt;}
  return std::atan2(velocity[1], velocity[0]);
}
std::string activity_name(Activity state)
{
  switch (state) {
    case Activity::Never: return "No messages observed";
    case Activity::Nonzero: return "Active nonzero";
    case Activity::Zero: return "Active zero";
    case Activity::Inactive: return "Inactive / stale";
    case Activity::Invalid: return "Invalid velocity";
  }
  return "Unknown";
}
static bool nonzero(const Sample & sample, const Settings & settings)
{
  for (size_t i = 0; i < 6; ++i) {
    if (std::abs(sample.velocity[i]) > (i < 3 ? settings.zero_linear : settings.zero_angular)) {
      return true;
    }
  }
  return false;
}
void Stream::add(Sample sample, const Settings & settings)
{
  for (double v : sample.velocity) {
    sample.valid = sample.valid && std::isfinite(v);
  }
  if (!samples_.empty() && sample.received < samples_.back().received) {
    throw std::invalid_argument("Monotonic receive time moved backwards");
  }
  ++count_;
  samples_.push_back(std::move(sample));
  const auto cutoff = samples_.back().received -
    std::chrono::duration_cast<Steady::duration>(std::chrono::duration<double>(
      settings.history_duration));
  while (!samples_.empty() &&
    (samples_.size() > settings.max_samples || samples_.front().received < cutoff))
  {samples_.pop_front();}
}
Statistics Stream::statistics(Steady::time_point now, const Settings & settings) const
{
  Statistics out;
  out.count = count_;
  if (samples_.empty()) {return out;}
  out.latest = samples_.back();
  out.age = std::max(0.0, std::chrono::duration<double>(now - out.latest->received).count());
  out.activity = !out.latest->valid ? Activity::Invalid :
    out.age > settings.inactivity_timeout ? Activity::Inactive :
    nonzero(*out.latest, settings) ? Activity::Nonzero : Activity::Zero;
  std::vector<const Sample *> window;
  for (const auto & sample : samples_) {
    if (std::chrono::duration<double>(now - sample.received).count() <=
      settings.statistics_window)
    {
      window.push_back(&sample);
    }
  }
  out.window_count = window.size();
  if (window.size() < 2) {return out;}
  std::vector<double> intervals;
  for (size_t i = 1; i < window.size(); ++i) {
    intervals.push_back(std::chrono::duration<double>(window[i]->received -
        window[i - 1]->received).count());
  }
  for (double dt : intervals) {
    out.interval_mean += dt;
  }
  out.interval_mean /= intervals.size();
  for (double dt : intervals) {
    out.jitter += std::pow(dt - out.interval_mean, 2);
  }
  out.jitter = std::sqrt(out.jitter / intervals.size());
  // Include current silence so a stopped publisher's displayed rate decays to zero.
  const double elapsed = std::chrono::duration<double>(now - window.front()->received).count();
  if (elapsed > 0) {out.frequency = (window.size() - 1) / elapsed;}
  return out;
}
std::vector<Sample> Stream::history(Steady::time_point now, double duration) const
{
  std::vector<Sample> result;
  for (const auto & sample : samples_) {
    if (std::chrono::duration<double>(now - sample.received).count() <= duration) {
      result.push_back(sample);
    }
  }
  return result;
}
void Stream::clear() {samples_.clear(); count_ = 0;}
Graph discover(const std::vector<Endpoint> & inventory, const Options & options)
{
  Graph g;
  std::map<std::string, std::vector<const Endpoint *>> topics, nodes;
  for (const auto & e : inventory) {
    if (!velocity_type(e.type) || !in_namespace(e.node, options.namespace_filter))
    {continue;}
    topics[e.topic].push_back(&e);
    nodes[e.node].push_back(&e);
  }
  g.root = "root:" + options.cmd_vel_topic;
  g.vertices[g.root] = {g.root, options.cmd_vel_topic, options.cmd_vel_topic, "", "",
    "Final input", Kind::Topic, false};
  auto vertex = [&](const Vertex & v) {
      if (g.vertices.count(v.id)) {return true;}
      if (g.vertices.size() >= options.max_vertices) {g.truncated = true; return false;}
      g.vertices[v.id] = v;
      return true;
    };
  auto edge = [&](const std::string & from, const std::string & to, Confidence c) {
      for (const auto & e : g.edges) {
        if (e.from == from && e.to == to) {
          return;
        }
      }
      g.edges.push_back({from, to, c});
    };
  std::set<std::string> active, visited;
  std::function<void(const std::string &, size_t)> visit;
  visit = [&](const std::string & topic, size_t depth) {
      if (active.count(topic)) {g.cycle = true; return;}
      if (visited.count(topic)) {return;}
      if (depth > options.max_depth) {g.truncated = true; return;}
      active.insert(topic);
      visited.insert(topic);
      for (auto * endpoint : topics[topic]) {
        const auto & e = *endpoint;
        const auto tid = topic_id(topic, e.type);
        if (!vertex({tid, topic, topic, e.type, "", "Velocity topic", Kind::Topic, false})) {
          continue;
        }
        if (topic == options.cmd_vel_topic) {edge(tid, g.root, Confidence::Observed);}
        std::set<std::string> inputs, outputs;
        for (auto * n : nodes[e.node]) {
          (n->publisher ? outputs : inputs).insert(n->topic);
        }
        const auto role = outputs.empty() ? "Velocity consumer" : inputs.empty() ?
          "Velocity source" : inputs.size() > 1 ? "Multi-input processing (inferred)" :
          "Velocity processing (inferred)";
        if (!vertex({e.id, e.node, topic, e.type, e.node, role,
            e.publisher ? Kind::Publisher : Kind::Subscriber, e.ambiguous})) {continue;}
        g.endpoints[e.id] = e;
        edge(e.publisher ? e.id : tid, e.publisher ? tid : e.id, Confidence::Observed);
        if (!e.publisher) {continue;}
        for (auto * input : nodes[e.node]) {
          if (input->publisher) {continue;}
          if (!vertex({input->id, input->node, input->topic, input->type, input->node,
              role, Kind::Subscriber, input->ambiguous})) {continue;}
          g.endpoints[input->id] = *input;
          edge(input->id, e.id, Confidence::Inferred);
          visit(input->topic, depth + 1);
        }
      }
      active.erase(topic);
    };
  visit(options.cmd_vel_topic, 0);
  return g;
}
}  // namespace ros2_velocity_inspector
