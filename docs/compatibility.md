# Compatibility

The RViz panel uses the installed `rviz_common::rviz_common` target to select Qt.
It cannot mix a Qt6 panel with a Qt5 RViz process. C++ defaults remain centralized
in `cmake/Compatibility.cmake`: C++17 for Jazzy, C++20 for Lyrical/Rolling.

| Target | RViz Qt | Panel verification |
|---|---|---|
| Installed Jazzy / Ubuntu 24.04 | Qt5 | Built; 14 reported tests pass; live RViz demo verified |
| Lyrical | Matches its installed RViz | CI configured; not locally verified |
| Rolling | Matches its installed RViz | CI configured; not locally verified |

Earlier standalone Qt5/Qt6 results do not establish RViz plugin compatibility.
The panel needs its own plugin-load, configuration, popup and shutdown tests.

The panel uses a private monitor/executor in RViz's ROS context. It never spins
RViz's node and never initializes or shuts down RViz's context. Closing a panel
joins its worker and closes its dialogs. No extra monitoring threads are created
per topic or per popup.

Fast DDS provides usable publisher GUID metadata in the tested environment.
The inspected CycloneDDS implementation reports local publication handles in
MessageInfo while the graph exposes GUIDs. Matching is unavailable through the
standard API used here; topic monitoring works and publisher identity is unknown.

Receive statistics use a monotonic clock. No header-clock synchronization,
coordinate transforms, subscriber execution or physical robot safety is inferred.

Local verification: pluginlib loading, live command summaries, reusable nonmodal
popups, freeze behavior, invalid-topic feedback, RViz configuration persistence,
and panel destruction with a live ROS context pass. Tests were exercised with
Fast DDS and CycloneDDS on Jazzy. The final Fast DDS and CycloneDDS runs each report 14 tests, zero
errors/failures/skips. An actual RViz process loaded the saved demo panel, created
the expected monitoring subscriptions and shut down cleanly. Qt linkage contains
Qt5 only, matching installed RViz 14.1.24. Lyrical/Rolling CI has not run locally.

The installed-plugin regression test deliberately does not link `velocity_panel`.
It verifies pluginlib's library-path resolution and dynamic loading, rather than
relying on a plugin already loaded by the test executable. An obsolete sourced install can shadow the current package. The plugin-load test
also checks that the plugin manifest comes from the current build's install prefix.
