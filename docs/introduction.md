# Introduction

## What is a local planner?

A mobile robot navigation stack is almost always split into two layers that solve two very different problems:

1. **The global planner** looks at a (mostly) static map of the whole environment and answers *"what route gets me from A to B?"* It has time to think - it typically runs once per goal, or infrequently - and it doesn't care about the robot's dynamics, its exact footprint, or a person who just walked in front of it. The output is a path: a sequence of poses from start to goal.
2. **The local planner** (in nav2's terminology, the **controller**) answers a completely different question, many times per second: *"given where I am right now, what velocity command do I send to the wheels in the next 50-100ms?"* It has to respect the robot's real kinematics (can it strafe? how fast can it turn?), keep the footprint out of obstacles using the live-updating **local costmap**, and react to things the global planner never knew about - a door someone left open, a box someone dropped in the corridor.

You cannot merge these into one layer: global planning over a full building at 20 Hz is too slow, and a purely reactive local controller with no global path has no idea it needs to turn left in 10 meters. Splitting them is what makes the whole system tractable.

```mermaid
flowchart LR
    Map["Static map / SLAM"] --> GP["Global Planner<br/>(e.g. NavFn, Smac)"]
    Goal["Navigation goal"] --> GP
    GP -- "sparse global path" --> LP["Local Planner / Controller<br/>(eband_local_planner)"]
    LC["Local Costmap<br/>(live sensor data)"] --> LP
    Odom["Odometry / TF"] --> LP
    LP -- "Twist / TwistStamped<br/>@ controller_frequency" --> Base["Robot base"]
```

## Why does ROS navigation need a local planner at all?

Because a global path is *sparse and idealized*. It's typically a polyline of waypoints (or a spline over one), computed against a map that may be minutes or hours old, with no knowledge of the robot's real acceleration limits. If you fed those waypoints straight to the wheel controllers as a sequence of "drive to point, then drive to next point" commands, the robot would:

- stop and rotate in place at every kink in the path (see [Motivation](motivation.md) for why),
- have no way to detect or avoid an obstacle that appeared after the global plan was computed,
- have no notion of "close enough" - it would try to hit waypoints exactly, producing jerky, stop-start motion.

The local planner's job is to bridge the gap between "here's an abstract route" and "here's a physically realizable, obstacle-aware trajectory the base can execute smoothly right now."

## Where `eband_local_planner` fits

In the classic ROS1 `move_base` stack, `nav_core::BaseLocalPlanner` was the interface every local planner implemented (`eband_local_planner`, `base_local_planner`/DWA, `teb_local_planner`, ...). On ROS2/nav2, the equivalent role is `nav2_core::Controller`, hosted inside the **controller server** lifecycle node - and that's exactly what `EBandPlannerROS` (`eband_local_planner_ros.cpp`) implements.

```mermaid
flowchart TB
    subgraph "nav2 stack"
        BT["Behavior Tree Navigator"] --> CS["controller_server"]
        PS["planner_server"] -- "global plan (nav_msgs/Path)" --> CS
        CS -- "loads as plugin" --> EBP["EBandPlannerROS<br/>(nav2_core::Controller)"]
        LCM["local_costmap"] --> EBP
        TFB["tf2 buffer"] --> EBP
        CS -- "current velocity" --> EBP
        EBP -- "TwistStamped" --> CS
        CS -- "cmd_vel" --> Base["Robot base driver"]
    end
```

Concretely, `EBandPlannerROS`:

- receives the global plan via `setPlan()` and converts it into an elastic band (`EBandPlanner`),
- is called by the controller server's control loop via `computeVelocityCommands()`, at `controller_frequency` (matched to the plugin's own `ctrl_rate` parameter),
- re-optimizes the band against the live local costmap every cycle,
- hands the refined band to `EBandTrajectoryCtrl`, which converts it into an actual `geometry_msgs/Twist`.

See [ROS & Nav2 Integration](ros-integration.md) for the full lifecycle and data flow, and [Implementation Walkthrough](implementation/index.md) for the class-by-class breakdown.

## Comparison with DWA and TEB

These three are the local planners/controllers you'll most often choose between in a ROS/nav2 stack. They solve the same problem with fundamentally different strategies:

| | **DWA** (Dynamic Window Approach) | **TEB** (Timed Elastic Band) | **eband_local_planner** |
|---|---|---|---|
| Core idea | Sample a set of feasible velocities, forward-simulate each, score against a cost function, pick the best | Optimize a full trajectory (pose *and* time) as a hyper-graph, using a general nonlinear solver (g2o) | Optimize a *path* (pose only, no explicit timing) as a chain of bubbles pulled by elastic + repulsive forces |
| Time / dynamics | Implicit - encoded per velocity sample via forward simulation | Explicit - timestamps between poses are optimization variables | Implicit - timing/velocity is decided *after* the fact by a separate trajectory controller |
| What's being optimized | A single next velocity command | An entire spatiotemporal trajectory, jointly | The geometric shape of the local path; velocity is a downstream control law over the optimized shape |
| Computational cost | Cheap - bounded sample count per cycle | Expensive - general graph optimization, more tunable but heavier | Cheap - a handful of forward/backward sweeps over a short bubble chain |
| Best suited to | Simple, well-behaved holonomic/diff-drive robots where trajectory optimality matters less than speed | Robots needing kinodynamically-feasible, time-optimal trajectories (e.g. car-like robots, tight dynamic constraints) | Robots that mostly need a smoothed, obstacle-clear path with a lightweight, predictable control law - the "elastic band" model traded away timing optimality for simplicity |
| Failure mode under corridor squeeze | Can get stuck if no sampled velocity scores well | Generally robust, but slower to converge | Can "snap" (fail to re-connect bubbles) if the corridor is narrower than the required bubble overlap - see [Common Failure Cases](failure-cases.md) |

The elastic band's central trade-off: by *not* jointly optimizing time, it's much cheaper and more predictable to tune than TEB, at the cost of not reasoning about dynamic feasibility as rigorously. It sits between DWA's "just sample and score" simplicity and TEB's "solve the whole spatiotemporal problem" generality - closer in spirit to DWA in cost, but geometrically smarter about *shape*.

Next: [Motivation](motivation.md) - why following the raw global path point-by-point doesn't work, and the intuition that leads to the elastic band model.
