# `EBandVisualization`

Source: `include/eband_local_planner/eband_visualization.hpp`, `src/eband_visualization.cpp` (393 lines).

A thin wrapper around `visualization_msgs::msg::Marker`/`MarkerArray` publishing, shared by both [`EBandPlanner`](eband-planner.md) and [`EBandTrajectoryCtrl`](trajectory-controller.md) so either can visualize the current band without owning its own publisher.

## What actually gets published

| Marker | Function | Topic |
|---|---|---|
| One `SPHERE` per bubble, all green | `publishBand()` → `bubbleToMarker()` | `eband/eband_visualization_array` |
| A single bubble, default or explicit color | `publishBubble()` | `eband/eband_visualization` |

`bubbleToMarker()` (`214-253`) sets the marker's pose to the bubble's center and its scale to `2 × expansion` in all three axes (diameter = bubble size), with a fixed `alpha = 0.75` and a lifetime of `marker_lifetime` (default 0.5s - short enough that stale markers from a previous cycle disappear quickly, rather than accumulating in RViz).

## What's implemented but not wired up

Two things exist in this class's source but have **no effect in a default build** - worth knowing if you're reading the code and wondering why a marker never shows up:

- **Force-vector arrows.** `forceToMarker()` (`298-391`) computes a proper `ARROW` marker from a force vector (axis-angle rotation from the local x-axis to the 3D force direction, arrow length scaled to force magnitude) and `publishForceList()` would publish one arrow per bubble, color-coded by force type (`internal_forces` → blue, `external_forces` → red, `resulting_forces` → green). But the only call site for publishing individual forces (`publishForce`, in `eband_local_planner.cpp`) is gated behind `#ifdef DEBUG_EBAND_`, and that macro is **commented out by default** (`eband_local_planner.hpp:41`). Uncomment it and rebuild if you want to see force vectors in RViz while debugging a tuning problem.
- **`bubbleHeadingToMarker()`** is fully implemented (an arrow encoding a bubble's yaw, using the marker's z-position as a visual trick to distinguish it from the sphere) but has zero call sites anywhere in the codebase - dead code, safe to ignore or safe to repurpose if you need a heading visualization.

!!! note "Fixed bug: invalid marker alpha"
    `forceToMarker()`'s non-zero-force branch used to set `marker.color.a = 1.25` - outside the valid `[0, 1]` alpha range some renderers accept. The ROS2 port fixed this to `1.0` (fully opaque). If you enable `DEBUG_EBAND_` on an older checkout, this is one of the things you'd need to patch yourself.

Next: [ROS & Nav2 Integration](../ros-integration.md) - zooming back out from individual classes to how the plugin fits into the rest of the nav2 stack.
