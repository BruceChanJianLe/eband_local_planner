eband_local_planner
===================

The eband_local_planner is a [ROS2](https://docs.ros.org) package implementing a
[nav2](https://docs.nav2.org) controller plugin (`nav2_core::Controller`).

It implements the Elastic Band method on the SE2 manifold.

This branch targets **ROS2 Humble**. For the original ROS1 (move_base
`nav_core::BaseLocalPlanner`) implementation see the `master` branch.

**The top speed in open space can be lower than with earlier versions of this
branch.** For example, it drops from 0.77 to 0.46 of `max_vel_lin` with a robot
radius of 0.22 m, an `inflation_radius` of 0.55 m and otherwise default settings
in differential mode. These numbers are computed from the code, not measured.
The reason: the free distance around the robot is now limited to what the
costmap proves, which is the `inflation_radius` minus the inscribed radius of
the robot, and the controller derives its speed from this distance. To raise the
speed again, increase `inflation_radius` (of the costmap's inflation layer) or
`bubble_velocity_multiplier` (differential mode only). In holonomic mode, only
`inflation_radius` helps.

Usage
-----

Select the plugin in your nav2 params file:

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "eband_local_planner::EBandPlannerROS"
      xy_goal_tolerance: 0.15         # must be <= the nav2 goal checker tolerance
      yaw_goal_tolerance: 0.1         # must be <= the nav2 goal checker tolerance
      max_vel_lin: 0.26
      max_vel_th: 1.0
      min_vel_lin: 0.05
      ctrl_rate: 20.0                 # should match controller_frequency
      differential_drive: true
```

All parameters can be changed at runtime via `ros2 param set` (replaces the
ROS1 dynamic_reconfigure server). `setSpeedLimit` requests from nav2 (e.g.
speed-limit costmap filters) are honored by scaling `max_vel_lin`/`max_vel_th`.

Obstacles are checked with the full footprint of the costmap, along the elastic
band and for each velocity command before it is sent. The command is simulated
for one control period plus the braking distance, which is calculated from
`max_translational_acceleration` and `max_rotational_acceleration`, but beyond
the control period not further than the next bubble or, for a turn in place, the
target heading. In holonomic mode, both limits always apply separately: the
translation ends at the next bubble, the rotation at the target heading. A base
which cannot brake its turn in time can overshoot the target heading, and this
overshoot is not checked. If the robot would collide,
the controller throws a `nav2_core::PlannerException`, so nav2 stops the robot.
A robot which is configured with `robot_radius` is checked with the inflated
cost at its center.

A plan which runs through an obstacle of the local costmap is refused with a
`nav2_core::PlannerException`. The plugin does not clear the costmap, this is
left to the behavior tree of nav2.

Published topics (relative to the controller server):

* `eband/global_plan` (`nav_msgs/Path`) - the refined elastic-band plan
* `eband/local_plan` (`nav_msgs/Path`) - the transformed local window of the global plan
* `eband/eband_visualization` (`visualization_msgs/Marker`) and
  `eband/eband_visualization_array` (`visualization_msgs/MarkerArray`) - band bubbles for RViz

Following the global plan
-------------------------

By default the band keeps as much distance to obstacles as the inflated area
shows, even if the global plan passes them at a safe distance. To stay on the
plan and leave it only where an obstacle is too close, set for example (robot
0.38 m wide and 0.49 m long, 0.5 m/s, differential mode):

```yaml
      eband_obstacle_clearance: 0.3
      eband_plan_force_gain: 2.0
      eband_internal_force_gain: 0.5
      bubble_velocity_multiplier: 3.0  # the robot is slower close to obstacles, this makes up for it
      k_prop: 2.0                      # calmer turns
```

Use `k_prop` 2.0 only together with these settings and only in differential
mode. With the other defaults, the robot passes crossing people less often. In
holonomic mode it makes the robot much slower.

The clearance should be at least twice the difference between the circumscribed
and the inscribed radius of the robot. It must be smaller than what the costmap
can show: `inflation_radius` minus the inscribed radius, and 5.5 divided by
`cost_scaling_factor`. The robot then passes obstacles as closely as the global
plan does, so the global planner has to keep the distance you want. An obstacle
directly on the plan still needs a new plan.

Parameters
----------

| Parameter | Default | Description |
|---|---|---|
| `xy_goal_tolerance` | 0.1 | translational goal tolerance used by eband's internal goal logic |
| `yaw_goal_tolerance` | 0.05 | rotational goal tolerance for the final in-place rotation |
| `max_vel_lin` / `min_vel_lin` | 0.75 / 0.1 | linear velocity bounds |
| `max_vel_th` / `min_vel_th` | 1.0 / 0.0 | angular velocity bounds |
| `min_in_place_vel_th` | 0.0 | minimum angular velocity when rotating in place |
| `in_place_trans_vel` | 0.0 | translational speed under which in-place rotation is enforced |
| `k_prop` / `k_damp` | 4.0 / 3.5 | proportional / damping gain of the control law |
| `ctrl_rate` | 10.0 | rate at which the controller is called (renamed from ROS1 `Ctrl_Rate`) |
| `max_acceleration` | 0.5 | acceleration bound (holonomic mode) |
| `virtual_mass` | 0.75 | virtual mass of the simulated dynamic system |
| `max_translational_acceleration` | 0.5 | translational acceleration bound (holonomic mode), and deceleration assumed when a command is checked for collisions (both modes) |
| `max_rotational_acceleration` | 1.5 | rotational acceleration bound (holonomic mode), and deceleration assumed when a command is checked for collisions (both modes) |
| `rotation_correction_threshold` | 0.5 | distance to goal above which heading correction is applied |
| `differential_drive` | true | use the differential-drive control mode |
| `bubble_velocity_multiplier` | 2.0 | differential mode only: scales the velocity allowed by the bubble expansion. Raise it if a small `inflation_radius` keeps the robot below `max_vel_lin` in open space. In holonomic mode, raise `inflation_radius` instead |
| `rotation_threshold_multiplier` | 1.0 | scales the in-place-rotation trigger threshold |
| `disallow_hysteresis` | false | disable goal-tolerance hysteresis |
| `eband_min_relative_overlap` | 0.7 | minimum relative bubble overlap to treat bubbles as connected |
| `eband_tiny_bubble_distance` | 0.01 | lower bound for distance between bubbles |
| `eband_tiny_bubble_expansion` | 0.01 | bubble expansion below which a bubble counts as in collision |
| `eband_internal_force_gain` | 1.0 | gain for internal (elastic) forces |
| `eband_external_force_gain` | 2.0 | gain for external (obstacle repulsion) forces |
| `eband_obstacle_clearance` | 0.0 (off) | obstacles push the band only when they are closer than this, measured from the inscribed circle of the robot [m]. Off: they push everywhere in the inflated area |
| `eband_plan_force_gain` | 0.0 (off) | gain for the force which pulls the band back to the global plan. Needs `eband_obstacle_clearance`, without it there is no pull. The band does not settle exactly on the plan, but stays within about 1 to 3 cm of it in the simulation. See "Following the global plan" |
| `num_iterations_eband_optimization` | 3 | optimization iterations per cycle |
| `eband_equilibrium_approx_max_recursion_depth` | 4 | recursion bound for the equilibrium approximation |
| `eband_equilibrium_relative_overshoot` | 0.75 | overshoot ratio treated as significant |
| `eband_significant_force_lower_bound` | 0.15 | force magnitude below which forces are ignored |
| `costmap_weight` | 10.0 | only used if the costmap has no inflation layer: weight used to invert costmap cost into a metric distance. Otherwise the `cost_scaling_factor` of the inflation layer is used, also when it changes at runtime. Its `inflation_radius` minus the inscribed radius of the robot limits the distance assumed in free space, so a small `inflation_radius` also lowers the reachable speed. If it is not larger than the inscribed radius, the distance is only one cell and the robot hardly moves faster than `min_vel_lin` |
| `allow_unknown` | false | treat unknown space inside the costmap as free instead of blocked. The space outside of the costmap may be part of the plan in both cases, but by default no command moves the robot into it. Without effect if the costmap does not track unknown space (`track_unknown_space`) |
| `min_plan_poses` | 5 | a global plan with fewer poses gets additional poses on the straight lines between its poses, so it keeps its corners. A plan with only one pose becomes a straight line from the robot to the goal. Values below 2 count as 2 |
| `marker_lifetime` | 0.5 | lifetime of the RViz markers |

Changes with respect to the ROS1 version
----------------------------------------

* Implements `nav2_core::Controller` (configure/activate/deactivate/cleanup
  lifecycle, `computeVelocityCommands` returning `TwistStamped`).
* `dynamic_reconfigure` replaced by declared ROS2 parameters with a dynamic
  parameter callback; `Ctrl_Rate` was renamed to `ctrl_rate`.
* `rot_stopped_vel` / `trans_stopped_vel` were removed - goal completion is
  decided by the nav2 goal checker (`isGoalReached` no longer exists).
* The odometry subscriber was removed - the current velocity is provided by
  the controller server.
* `control_toolbox::Pid` dependency dropped (it was configured as a pure
  P-controller with gain 1; the equivalent inline computation is used).
* The costmap is locked during band optimization (nav2 costmaps update
  concurrently).
* Several latent bugs of the ROS1 version were fixed (wrong force magnitude
  computation, division by zero for zero twists and degenerate footprints,
  empty-plan dereference, uninitialized `world_model_` delete, invalid marker
  alpha).
