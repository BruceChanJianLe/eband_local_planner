# Implementation Walkthrough - Overview

Everything on this page and its sub-pages describes the actual code in this repository, with file/line references throughout, so you can jump straight to source when you need to. If you haven't read [The Elastic Band Algorithm](../algorithm/index.md) and [Mathematical Explanation](../mathematics.md) yet, start there - this section assumes you already know *what* the algorithm computes and focuses on *where* and *how* it's implemented.

## Class map

```mermaid
classDiagram
    class EBandPlannerROS {
        +configure()
        +activate() / deactivate() / cleanup()
        +setPlan(Path)
        +computeVelocityCommands() TwistStamped
        +setSpeedLimit()
        -loadParameters()
        -distributeParameters()
    }
    class EBandPlanner {
        +initialize()
        +setPlan(vector~PoseStamped~) bool
        +setReferencePlan(vector~PoseStamped~)
        +addFrames(poses, position) bool
        +optimizeBand() bool
        +getBand() vector~Bubble~
        +getPlan() vector~PoseStamped~
    }
    class EBandTrajectoryCtrl {
        +setBand(band)
        +setVelocity(Twist)
        +getTwist(Twist, goal_reached) bool
        +getTwistDifferentialDrive(Twist, goal_reached) bool
    }
    class EBandVisualization {
        +publishBand(bubbles)
        +publishBubble(bubble)
        +publishForce(bubble, force)
    }
    class Bubble {
        +PoseStamped center
        +double expansion
    }
    EBandPlannerROS --> EBandPlanner : owns
    EBandPlannerROS --> EBandTrajectoryCtrl : owns
    EBandPlannerROS --> EBandVisualization : owns, shares with both
    EBandPlanner --> Bubble : produces/consumes
    EBandTrajectoryCtrl --> Bubble : consumes
```

Four classes, each with one job:

| Class | File | Responsibility |
|---|---|---|
| [`EBandPlannerROS`](ros-wrapper.md) | `eband_local_planner_ros.cpp` | The nav2 plugin boundary: lifecycle, parameters, the moving-window plan transform, costmap locking, publishing |
| [`EBandPlanner`](eband-planner.md) | `eband_local_planner.cpp` | The algorithm itself: bubbles, forces, the optimization loop |
| [`EBandTrajectoryCtrl`](trajectory-controller.md) | `eband_trajectory_controller.cpp` | Converts an optimized band into a `Twist` velocity command |
| [`EBandVisualization`](visualization.md) | `eband_visualization.cpp` | RViz markers for bubbles and (optionally) force vectors |

`conversions_and_types.hpp`/`.cpp` sits underneath all four: it defines the `Bubble` struct and `EBandConfig` (the parameter bundle), and hosts a couple of standalone geometry helpers (`transformGlobalPlan`, `getCircumscribedRadius`) that don't belong to any one class.

## Data structures

- **`Bubble`** (`conversions_and_types.hpp:68-72`) - a pose plus a radius. See [Bubbles & the Bubble Chain](../algorithm/bubbles.md).
- **`EBandConfig`** (`conversions_and_types.hpp:77-118`) - a plain struct holding all tunable parameters with their defaults, replacing what used to be a ROS1 `dynamic_reconfigure` generated config. `EBandPlannerROS` owns the single source-of-truth instance (`config_`) and pushes copies into the other three classes via `distributeParameters()` whenever a parameter changes.
- **`std::vector<Bubble>`** is the band itself - no dedicated "Band" class, just a vector, manipulated directly by `EBandPlanner`'s private methods.

## The per-cycle update, end to end

This is the sequence that runs once per control cycle (`computeVelocityCommands()`, called by the controller server at `controller_frequency`):

```mermaid
sequenceDiagram
    participant CS as controller_server
    participant ROS as EBandPlannerROS
    participant EBP as EBandPlanner
    participant CTRL as EBandTrajectoryCtrl
    CS->>ROS: computeVelocityCommands(pose, velocity)
    ROS->>ROS: transform pose into costmap global frame
    ROS->>EBP: addFrames({robot_pose}, add_front)
    ROS->>ROS: transformGlobalPlan() - recompute moving window
    ROS->>EBP: setReferencePlan(transformed plan)
    ROS->>EBP: addFrames(newly visible plan slice, add_back)
    ROS->>EBP: optimizeBand()
    EBP-->>ROS: refined band (or failure)
    ROS->>CTRL: setBand(band), setVelocity(velocity)
    ROS->>CTRL: getTwist() / getTwistDifferentialDrive()
    CTRL-->>ROS: Twist cmd, goal_reached
    ROS->>EBP: isCommandCollisionFree() - footprint check
    ROS-->>CS: TwistStamped
```

Two details worth flagging up front (both covered in depth on the [`EBandPlannerROS`](ros-wrapper.md) page): the local costmap is **locked** for the portion of this sequence that reads it (the `addFrames`/`optimizeBand` calls) and explicitly unlocked before the trajectory controller runs, since nav2 costmaps update concurrently on their own thread; and `setPlan()` (called separately, whenever the global plan changes) does its own moving-window transform and an initial `optimizeBand()` pass before this per-cycle loop ever starts.

Continue to [`EBandPlanner`](eband-planner.md) for the core algorithm's code, or jump to [ROS & Nav2 Integration](../ros-integration.md) for the surrounding nav2 architecture instead of the code-level detail.
