#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>
#include <rmw/types.h>

namespace ros2_velocity_inspector
{
using Steady = std::chrono::steady_clock;
using Values = std::array<double, 6>;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
std::string gid_string(const Gid & gid);
bool velocity_type(const std::string & type);
bool in_namespace(const std::string & name, const std::string & filter);
std::string topic_id(const std::string & topic, const std::string & type);

enum class Kind {Topic, Publisher, Subscriber};
enum class Confidence {Observed, Inferred};
struct Endpoint
{
  std::string id, topic, type, node, node_namespace;
  Gid gid{};
  bool publisher{false}, ambiguous{false};
  rmw_qos_profile_t qos{};
};
struct Vertex
{
  std::string id, label, topic, type, node, role;
  Kind kind{Kind::Topic};
  bool ambiguous{false};
};
struct Edge
{
  std::string from, to;
  Confidence confidence{Confidence::Observed};
};
struct Graph
{
  std::map<std::string, Vertex> vertices;
  std::vector<Edge> edges;
  std::map<std::string, Endpoint> endpoints;
  std::string root;
  bool cycle{false}, truncated{false};
};
struct Options
{
  std::string cmd_vel_topic, odom_topic, namespace_filter;
  size_t max_depth{32}, max_vertices{1000};
};
struct Settings
{
  double statistics_window{5.0}, history_duration{30.0}, inactivity_timeout{0.5};
  double zero_linear{0.001}, zero_angular{0.001};
  size_t max_samples{2048};
};
struct Sample
{
  Values velocity{};
  std::string topic, type, publisher, frame, child_frame;
  Steady::time_point received{};
  bool stamped{false}, valid{true};
  double planar_speed() const {return std::hypot(velocity[0], velocity[1]);}
  std::optional<double> direction(double tolerance) const;
};
enum class Activity {Never, Nonzero, Zero, Inactive, Invalid};
std::string activity_name(Activity state);
struct Statistics
{
  size_t count{0}, window_count{0};
  double frequency{0}, age{0}, interval_mean{0}, jitter{0};
  std::optional<Sample> latest;
  Activity activity{Activity::Never};
};
class Stream
{
public:
  void add(Sample sample, const Settings & settings);
  Statistics statistics(Steady::time_point now, const Settings & settings) const;
  std::vector<Sample> history(Steady::time_point now, double duration) const;
  void clear();
  size_t size() const {return samples_.size();}

private:
  std::deque<Sample> samples_;
  size_t count_{0};
};
Graph discover(const std::vector<Endpoint> & endpoints, const Options & options);
}  // namespace ros2_velocity_inspector
