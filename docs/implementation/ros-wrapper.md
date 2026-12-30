# `EBandPlannerROS`

Source: `include/eband_local_planner/eband_local_planner_ros.hpp`, `src/eband_local_planner_ros.cpp` (595 lines).

This is the `nav2_core::Controller` implementation - the only class nav2's controller server actually knows about. It owns one `EBandPlanner`, one `EBandTrajectoryCtrl`, and one `EBandVisualization`, and its job is entirely plumbing: lifecycle, parameters, transforms, costmap locking, and publishing. All of the actual algorithm lives in the two classes it calls into ([`EBandPlanner`](eband-planner.md), [`EBandTrajectoryCtrl`](trajectory-controller.md)).

## Lifecycle

`configure()` (`50-99`) locks the parent lifecycle node, stores `tf_`/`costmap_ros_`, calls `loadParameters()`, creates the two debug publishers (`eband/global_plan`, `eband/local_plan`), constructs and initializes the three sub-objects, wires the shared `EBandVisualization` into both, and registers `dynamicParametersCallback` for live `ros2 param set` support. `activate()`/`deactivate()` toggle the lifecycle publishers (including the visualization object's own publishers). `cleanup()` just resets every `shared_ptr` - no manual `delete`, matching the removal of the old ROS1 `world_model_` raw-pointer member (see [Common Failure Cases](../failure-cases.md)).

## `setPlan` - installing a new global plan

```mermaid
sequenceDiagram
    participant CS as controller_server
    participant ROS as EBandPlannerROS
    participant EBP as EBandPlanner
    CS->>ROS: setPlan(Path)
    ROS->>ROS: transformGlobalPlan() (moving window)
    ROS->>ROS: lock costmap mutex
    ROS->>EBP: setPlan(transformed_plan)
    alt fails and unknown space is not blocked
        ROS->>ROS: costmap_ros_->resetLayers()
        ROS->>EBP: setPlan(transformed_plan) (retry once)
    end
    ROS->>EBP: optimizeBand() (pre-smooth once)
    ROS->>ROS: unlock costmap mutex
    ROS->>ROS: publish band for visualization
```

The retry-after-`resetLayers()` step (`eband_local_planner_ros.cpp:363-369`) exists because of a known upstream issue: the global planner can keep returning a path that runs through an obstacle the *local* costmap already knows about (stale global information), so before giving up, the local costmap is cleared once and the conversion is retried. If it still fails, `setPlan` throws `nav2_core::InvalidPath`. The retry is skipped if unknown space is blocked ([`allow_unknown`](../parameters.md#allow_unknown)), because a cleared costmap is all unknown then. The previous plan stays in use if a new one is not accepted.

If only one pose of the plan is inside the local window, the pose of the robot is added in front of it, as the band needs two. If the pose of the robot is not available, `setPlan` throws `nav2_core::ControllerTFError`. A plan with only a goal outside of the window is refused.

## The moving-window plan transform

`transformGlobalPlan()` (`conversions_and_types.cpp:95-204`) is not a one-shot transform - it maintains state across calls via `plan_start_end_counter_` (indices counted **from the end** of the global plan, since the plan's front may already have been consumed). Each call resumes searching from where the previous call left off, advances through the plan while points stay within `dist_threshold` (half the local costmap's size) of the robot, and returns the updated start/end counters by reference. `computeVelocityCommands()` re-runs this every cycle on the *original stored* `global_plan_` to discover whether new portions of the plan have entered the moving window, and appends only the newly-visible slice onto the back of the band via `EBandPlanner::addFrames(..., add_back)` - it does not rebuild the whole band from scratch every cycle.

## `computeVelocityCommands` - the per-cycle call

Already diagrammed at a high level in [Implementation Walkthrough - Overview](index.md#the-per-cycle-update-end-to-end). A few details that matter in practice:

- The input `pose` is transformed into the costmap's global frame first (0.5s `tf` timeout; throws `nav2_core::ControllerTFError` on failure).
- The **local costmap mutex is locked** around `addFrames`/`transformGlobalPlan`/`optimizeBand` - nav2 costmaps are updated concurrently on a separate thread, so anything reading costmap cells needs the lock - and **explicitly unlocked** before calling into the trajectory controller, since that part of the pipeline only reads the already-optimized band, not the costmap. It is locked once more to [check the command with the footprint](eband-planner.md#footprint-checks).
- `goal_checker` (the nav2-pluggable goal checker passed into `computeVelocityCommands`) is explicitly ignored - a code comment notes the elastic band has its own internal goal-completion state machine (the in-place-rotation logic inside [`EBandTrajectoryCtrl`](trajectory-controller.md#differential-drive-mode-default)), so nav2's pluggable goal checker is bypassed entirely for this plugin.
- Any failure along the way (`addFrames`, `optimizeBand`, `getTwist`/`getTwistDifferentialDrive` or `isCommandCollisionFree` returning failure) is turned into a thrown `nav2_core::NoValidControl`, which is nav2's standard signal to the behavior tree that this control cycle produced nothing usable - triggering nav2's normal recovery behaviors. The controller also forgets its last velocity, so a holonomic robot starts from standstill afterwards.

## `setSpeedLimit` - honoring speed-limited zones

`setSpeedLimit()` (`567-589`) implements nav2's speed-limiting interface (e.g. for speed-restricted costmap filter zones). It keeps a "pristine" copy of the configured maxima (`base_max_vel_lin_`/`base_max_vel_th_`, re-synced whenever those parameters are changed live) so that repeated speed-limit requests are always relative to the *configured* ceiling, not to whatever the previous limit happened to leave behind:

- `NO_SPEED_LIMIT` → restore both maxima to their pristine values.
- Percentage-based → scale both linear and angular maxima by the same percentage.
- Absolute (m/s) → clamp `max_vel_lin` to the requested value, and scale `max_vel_th` by the **same ratio** the linear limit was reduced by - preserving the configured turning-to-driving speed ratio rather than clamping angular speed independently.

## Costmap locking, one more time

Both `setPlan()` and `computeVelocityCommands()` take a `std::unique_lock` on the costmap's own mutex (`costmap_ros_->getCostmap()->getMutex()`) around the sections that read costmap cells, and release it as soon as those sections finish - this is a ROS2/nav2-specific concern that didn't exist in the same form in the ROS1 version, since nav2's costmap updates run on their own thread rather than via a single-threaded callback queue.

Next: [Visualization](visualization.md), or skip ahead to [ROS & Nav2 Integration](../ros-integration.md) for how this class fits into the surrounding nav2 stack.
