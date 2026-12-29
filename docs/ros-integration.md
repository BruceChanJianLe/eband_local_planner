# ROS & Nav2 Integration

[Introduction](introduction.md#where-eband_local_planner-fits) already placed `eband_local_planner` inside the nav2 stack at a high level. This page goes through each of the surrounding subsystems it actually talks to, and how.

## The controller server and plugin loading

nav2's **controller server** is a lifecycle node that hosts one or more controller plugins (loaded via `pluginlib`) behind the `nav2_core::Controller` interface. `EBandPlannerROS` is registered as `eband_local_planner::EBandPlannerROS` (see `elp_plugin.xml`) and selected in your nav2 params file like any other controller plugin:

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "eband_local_planner::EBandPlannerROS"
      # ... eband parameters here, see Parameter Reference
```

The controller server calls the plugin through exactly the lifecycle and per-cycle methods described in [Implementation Walkthrough - `EBandPlannerROS`](implementation/ros-wrapper.md): `configure`/`activate`/`deactivate`/`cleanup` at lifecycle transitions, `setPlan()` whenever the behavior tree hands it a new global path, and `computeVelocityCommands()` once per control cycle.

## Global planner → local planner handoff

```mermaid
flowchart LR
    BT["Behavior Tree<br/>(nav2 navigator)"] -->|"ComputePathToPose"| PS["planner_server<br/>(global planner plugin,<br/>e.g. NavFn / Smac)"]
    PS -->|"nav_msgs/Path"| BT
    BT -->|"FollowPath"| CS["controller_server"]
    CS -->|"setPlan(Path)"| EBP["EBandPlannerROS"]
```

The global plan is handed over **once** per navigation goal (or whenever the behavior tree decides to replan) as a plain `nav_msgs/Path` - a list of poses, no velocity or timing information. Everything from that point on, including turning that sparse path into something drivable, is `eband_local_planner`'s job; the global planner is never consulted again until the next replan.

## Costmaps

`eband_local_planner` only ever looks at the **local costmap** (`costmap_ros_`, injected at `configure()` time) - never the global one directly. The local costmap is what supplies:

- bubble expansions, via `calcObstacleKinematicDistance()` reading costmap cost cells (see [Bubbles & the Bubble Chain](algorithm/bubbles.md)),
- the robot's footprint, via `costmap_ros_->getRobotFootprint()` → `getCircumscribedRadius()` and the [footprint checks](implementation/eband-planner.md#footprint-checks),
- `cost_scaling_factor` and `inflation_radius` of its inflation layer, to convert costs to distances,
- the window size for the moving-window plan transform (`dist_threshold` = half the local costmap's physical size, in [`transformGlobalPlan`](implementation/ros-wrapper.md#the-moving-window-plan-transform)).

Because the local costmap updates continuously and asynchronously (new sensor data arriving on its own thread), every read of it is protected by the costmap's own mutex - see [Implementation Walkthrough - costmap locking](implementation/ros-wrapper.md#costmap-locking-one-more-time). This is a ROS2/nav2-specific concern: the equivalent ROS1 `move_base` costmap updates ran on the same single-threaded callback queue as the planner itself, so no explicit locking was needed there.

## TF

Two transforms matter here:

1. The incoming robot `pose` (passed into `computeVelocityCommands`) is transformed into the costmap's own global frame if it isn't already in it.
2. `transformGlobalPlan()` transforms the stored global plan (which may be in the global-planner's frame, e.g. `map`) into that same costmap global frame (typically `odom` for a local costmap) before it can be compared against costmap cells or the robot's current pose.

Both go through the `tf2_ros::Buffer` handed to the plugin at `configure()` time, with a bounded (0.5s) wait - if the transform isn't available in time, the plugin throws `nav2_core::ControllerTFError` rather than silently using a stale or wrong-frame pose. TF problems (missing or delayed `odom` → `map`, or a misconfigured local costmap frame) are a common real-world failure mode - see [Common Failure Cases - TF problems](failure-cases.md#tf-problems).

## Odometry / current velocity

Unlike the ROS1 version (which subscribed to `/odom` itself), the ROS2 port **does not subscribe to odometry directly** - the current velocity is one of the two arguments the controller server passes into `computeVelocityCommands()` every cycle, already resolved by whatever odometry source nav2 itself is configured to use. This matters if you're diagnosing why the controller seems to be using a stale or wrong velocity: the bug (if there is one) is upstream, in how the controller server itself sources velocity, not inside this plugin.

## Controller frequency and `ctrl_rate`

nav2's controller server runs its main loop at `controller_frequency` (a controller-server-level parameter, not an eband-specific one). `eband_local_planner`'s own `ctrl_rate` parameter feeds directly into the holonomic trajectory controller's Euler integration step (`Δt = 1/ctrl_rate`, see [Mathematical Explanation](mathematics.md#the-trajectory-controllers-control-law-holonomic-mode)) - so **these two numbers need to match**. If `ctrl_rate` is set lower than the actual `controller_frequency`, the virtual-mass integration will under-estimate how much time has actually elapsed between calls, effectively making the simulated dynamics sluggish relative to real time; set higher, it over-estimates elapsed time and the virtual system will look artificially responsive (in the worst case, unstable). See [Parameter Reference - `ctrl_rate`](parameters.md#ctrl_rate).

## Publishing

Beyond the required `TwistStamped` return value, the plugin publishes three additional things for debugging/visualization, all as lifecycle publishers activated/deactivated in step with the plugin itself:

| Topic | Type | What it is |
|---|---|---|
| `eband/global_plan` | `nav_msgs/Path` | The refined (post-optimization) elastic-band plan |
| `eband/local_plan` | `nav_msgs/Path` | The raw transformed local window of the global plan, before band optimization |
| `eband/eband_visualization` / `eband/eband_visualization_array` | `visualization_msgs/Marker(Array)` | Band bubbles, for RViz (see [Visualization](implementation/visualization.md)) |

Next: [Parameter Reference](parameters.md) for the full tunable-parameter table, or [Tuning Guide](tuning-guide.md) to go straight to symptom-based tuning.
