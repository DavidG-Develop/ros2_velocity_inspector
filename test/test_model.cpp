#include <gtest/gtest.h>
#include "ros2_velocity_inspector/monitor.hpp"
#include <rmw/rmw.h>
#include <algorithm>
#include <limits>
using namespace ros2_velocity_inspector;
static Endpoint endpoint(
  std::string node, std::string topic, bool publisher, int serial,
  std::string type = "geometry_msgs/msg/Twist")
{
  Endpoint e; e.node = node; e.topic = topic; e.type = type; e.publisher = publisher;
  e.gid[0] = serial; e.id = (publisher ? "pub:" : "sub:") + std::to_string(serial); return e;
}
TEST(Discovery, DirectAndWaitingEndpoint)
{
  Options options; options.cmd_vel_topic = "/odd/reference";
  const auto graph = discover({endpoint("/operator", options.cmd_vel_topic, true, 1),
        endpoint("/base", options.cmd_vel_topic, false, 2)}, options);
  EXPECT_EQ(graph.endpoints.size(), 2u);
  EXPECT_EQ(graph.vertices.at("pub:1").role, "Velocity source");
  EXPECT_EQ(graph.vertices.at("sub:2").role, "Velocity consumer");
  EXPECT_EQ(discover({}, options).vertices.size(), 1u);
}
TEST(Discovery, SharedBranchesMixedTypesCyclesAndLimits)
{
  Options options; options.cmd_vel_topic = "/out";
  std::vector<Endpoint> endpoints = {endpoint("/filter", "/out", true, 1),
    endpoint("/base", "/out", false, 2),
    endpoint("/filter", "/input", false, 3, "geometry_msgs/msg/TwistStamped"),
    endpoint("/a", "/input", true, 4, "geometry_msgs/msg/TwistStamped"),
    endpoint("/b", "/input", true, 5, "geometry_msgs/msg/TwistStamped"),
    endpoint("/a", "/joy", false, 6), endpoint("/b", "/joy", false, 7),
    endpoint("/joy", "/joy", true, 8), endpoint("/unrelated", "/unrelated", true, 9)};
  auto graph = discover(endpoints, options);
  EXPECT_EQ(graph.endpoints.size(), 8u); EXPECT_FALSE(graph.cycle);
  EXPECT_TRUE(graph.vertices.count(topic_id("/input", "geometry_msgs/msg/TwistStamped")));
  EXPECT_TRUE(std::any_of(graph.edges.begin(), graph.edges.end(), [](const Edge & edge) {
      return edge.confidence == Confidence::Inferred;
    }));
  endpoints.push_back(endpoint("/joy", "/out", false, 10));
  EXPECT_TRUE(discover(endpoints, options).cycle);
  options.max_depth = 0; EXPECT_TRUE(discover(endpoints, options).truncated);
  options.max_vertices = 2; EXPECT_LE(discover(endpoints, options).vertices.size(), 2u);
}
TEST(Discovery, NamespaceAndDuplicateNodeNames)
{
  Options options; options.cmd_vel_topic = "/r/out"; options.namespace_filter = "/r";
  auto e = endpoint("/r/filter", "/r/out", true, 1); e.ambiguous = true;
  const auto graph = discover({e, endpoint("/r/filter", "/r/in", false, 2),
        endpoint("/r2/source", "/r/out", true, 3)}, options);
  EXPECT_TRUE(graph.vertices.at(e.id).ambiguous); EXPECT_FALSE(graph.endpoints.count("pub:3"));
  EXPECT_TRUE(in_namespace("/r/a", "/r")); EXPECT_FALSE(in_namespace("/r2", "/r"));
}
TEST(Statistics, FrequencyAgeZerosInvalidAndBoundedHistory)
{
  Stream stream; Settings settings; settings.max_samples = 3;
  auto now = Steady::now(); Sample sample;
  EXPECT_EQ(stream.statistics(now, settings).activity, Activity::Never);
  for (int i = 0; i < 4; ++i) {
    sample.received = now + std::chrono::milliseconds(i * 100); stream.add(sample, settings);
  }
  EXPECT_EQ(stream.size(), 3u);
  const auto stats = stream.statistics(sample.received, settings);
  EXPECT_EQ(stats.activity, Activity::Zero); EXPECT_NEAR(stats.frequency, 10, 0.001);
  EXPECT_NEAR(stats.interval_mean, 0.1, 0.0001); EXPECT_NEAR(stats.jitter, 0, 0.0001);
  EXPECT_EQ(stats.count, 4u);
  EXPECT_EQ(stream.statistics(sample.received + std::chrono::seconds(1), settings).activity,
    Activity::Inactive);
  sample.received += std::chrono::milliseconds(100); sample.velocity[1] = 2;
    stream.add(sample, settings);
  EXPECT_EQ(stream.statistics(sample.received, settings).activity, Activity::Nonzero);
  EXPECT_NEAR(*sample.direction(settings.zero_linear), std::acos(-1) / 2, 0.001);
  sample.received += std::chrono::milliseconds(100); sample.velocity[0] = std::numeric_limits<double>::quiet_NaN();
  stream.add(sample, settings);
  EXPECT_EQ(stream.statistics(sample.received, settings).activity, Activity::Invalid);
  EXPECT_EQ(stream.statistics(sample.received + std::chrono::seconds(6), settings).window_count,
    0u);
  EXPECT_TRUE(stream.history(sample.received + std::chrono::seconds(40), 30).empty());
  sample.received = now; EXPECT_THROW(stream.add(sample, settings), std::invalid_argument);
}
TEST(Statistics, JitterAndRosClockIndependence)
{
  Stream stream; Settings settings; const auto now = Steady::now(); Sample sample;
  for (int millis : {0, 100, 300}) {
    sample.received = now + std::chrono::milliseconds(millis); stream.add(sample, settings);
                                                                                                                       }
  const auto stats = stream.statistics(sample.received, settings);
  EXPECT_NEAR(stats.interval_mean, 0.15, 0.0001); EXPECT_NEAR(stats.jitter, 0.05, 0.0001);
  EXPECT_DOUBLE_EQ(stats.age, 0); // Only steady receive timestamps enter interval calculations.
}
TEST(PublisherIdentity, KnownUnknownAndRestartedGids)
{
  const auto a = endpoint("/a", "/topic", true, 1), b = endpoint("/a", "/topic", true, 2);
  rmw_gid_t gid{}; gid.implementation_identifier = rmw_get_implementation_identifier();
  std::copy(a.gid.begin(), a.gid.end(), gid.data);
  EXPECT_EQ(identify_publisher(gid, {a, b}, a.topic, a.type), a.id);
  EXPECT_TRUE(identify_publisher(gid, {b}, a.topic, a.type).empty());
  EXPECT_TRUE(identify_publisher(gid, {a, b}, "/other", a.type).empty());
  EXPECT_TRUE(identify_publisher(rmw_gid_t{}, {a, b}, a.topic, a.type).empty());
}
