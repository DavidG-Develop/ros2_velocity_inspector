# Contributing

Keep the RViz panel small. Put detailed inspection in the existing popup rather
than adding more always-visible controls, packages or configuration frameworks.

Use C++17 on Jazzy and the standard required by newer ROS dependencies. Match
RViz's Qt ABI. Keep ROS callbacks off the GUI thread, histories bounded, inferred
relationships explicit and the monitored robot untouched.

Build with colcon, run `colcon test` after each build, then `colcon test-result --verbose`.
Tests include discovery/statistics, mixed ROS streams and plugin loading with live
data, popup lifecycle, RViz configuration and clean panel destruction. Exercise the
RViz demo as well. Run `ament_uncrustify src include test` and
`AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 ament_cppcheck src include test`.

The manifest's maintainer contact is an explicit placeholder; replace it with a real
project contact before a public package release. License: Apache 2.0.
