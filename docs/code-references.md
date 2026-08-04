# Code References

A direct index from concept to implementation. If you already know *what* you're looking for (the equilibrium bisection, the goal-tolerance state machine, whatever) and just want the exact function, start here rather than re-reading the full walkthrough. Every row links to the page that explains the *why*, not just the *where*.

## `EBandPlanner` (`eband_local_planner.cpp`)

| Concept | Function | Location | Explained on |
|---|---|---|---|
| Bubble radius from costmap cost | `calcObstacleKinematicDistance()` | `1777-1834` | [Bubbles](algorithm/bubbles.md), [Mathematics](mathematics.md#bubble-expansion) |
| Path → band conversion | `convertPlanToBand()` | `1839-1894` | [`EBandPlanner`](implementation/eband-planner.md#band-construction-convertplantoband) |
| Band → path conversion | `convertBandToPlan()` | - | [`EBandPlanner`](implementation/eband-planner.md) |
| Gap-closing / redundancy removal | `refineBand()`, `removeAndFill()` | `470-509`, `512-672` | [Bubbles](algorithm/bubbles.md#filling-gaps) |
| Recursive gap bisection | `fillGap()` | `675-816` | [Bubbles](algorithm/bubbles.md#filling-gaps) |
| Bubble connectivity test | `checkOverlap()` | `1676-1701` | [Bubbles](algorithm/bubbles.md#what-makes-two-bubbles-connected), [Mathematics](mathematics.md#bubble-connectivity-overlap) |
| Midpoint interpolation for gap-filling | `interpolateBubbles()` | `1649-1670` | [`EBandPlanner`](implementation/eband-planner.md#refinement-refineband-removeandfill-fillgap) |
| Straight-line distance between bubbles | `calcBubbleDistance()` | `1704-1736` | [Bubbles](algorithm/bubbles.md#what-makes-two-bubbles-connected) |
| Bubble-to-bubble difference vector | `calcBubbleDifference()` | `1739-1774` | [Mathematics](mathematics.md#internal-force) |
| Internal (tension) force | `calcInternalForces()` | `1358-1433` | [Forces](algorithm/forces.md#internal-force-straighten-out), [Mathematics](mathematics.md#internal-force) |
| External (repulsion) force | `calcExternalForces()` | `1436-1572` | [Forces](algorithm/forces.md#external-force-stay-away-from-obstacles), [Mathematics](mathematics.md#external-force) |
| Force superposition | `getForcesAt()` | `1320-1355` | [`EBandPlanner`](implementation/eband-planner.md#forces-getforcesat-calcinternalforces-calcexternalforces-suppresstangentialforces) |
| Tangential-component removal | `suppressTangentialForces()` | `1575-1627` | [Forces](algorithm/forces.md#combining-and-filtering-the-forces), [Mathematics](mathematics.md#combining-forces-tangential-suppression) |
| Outer optimization loop | `optimizeBand()` | `390-465` | [Optimization Loop](algorithm/optimization-loop.md#sweeping-the-whole-band) |
| One forward+backward sweep | `modifyBandArtificialForce()` | `821-973` | [Optimization Loop](algorithm/optimization-loop.md#sweeping-the-whole-band) |
| Single-bubble move + adaptive step | `applyForces()` | `976-1183` | [Optimization Loop](algorithm/optimization-loop.md#one-bubbles-move-adaptive-step-size), [Mathematics](mathematics.md#applying-a-force-the-adaptive-step) |
| Bisection equilibrium search | `moveApproximateEquilibrium()` | `1186-1317` | [Optimization Loop](algorithm/optimization-loop.md#when-a-step-overshoots-the-equilibrium-approximation), [Mathematics](mathematics.md#equilibrium-approximation-bounded-bisection) |

## `EBandTrajectoryCtrl` (`eband_trajectory_controller.cpp`)

| Concept | Function | Location | Explained on |
|---|---|---|---|
| Diff-drive control law (default) | `getTwistDifferentialDrive()` | `165-338` | [Trajectory Controller](implementation/trajectory-controller.md#differential-drive-mode-default) |
| Holonomic virtual-mass control law | `getTwist()` | `341-682` | [Trajectory Controller](implementation/trajectory-controller.md#holonomic-mode-differential_drive-false), [Mathematics](mathematics.md#the-trajectory-controllers-control-law-holonomic-mode) |
| Braking-distance speed limit | `getBubbleTargetVel()` | `685-742` | [Mathematics](mathematics.md#braking-distance-speed-limit) |
| Final safety clamp | `limitTwist()` | `837-890` | [Trajectory Controller](implementation/trajectory-controller.md#limittwist-the-final-safety-clamp) |
| Frame-difference helper (holonomic) | `getFrame1ToFrame2InRefFrame()` | - | [Trajectory Controller](implementation/trajectory-controller.md#two-frame-difference-helpers-two-different-purposes) |
| Frame-difference helper (diff-drive) | `getFrame1ToFrame2InRefFrameNew()` | - | [Trajectory Controller](implementation/trajectory-controller.md#two-frame-difference-helpers-two-different-purposes) |

## `EBandPlannerROS` (`eband_local_planner_ros.cpp`)

| Concept | Function | Location | Explained on |
|---|---|---|---|
| Plugin lifecycle | `configure()`/`activate()`/`deactivate()`/`cleanup()` | `50-99`, `241-265` | [ROS Wrapper](implementation/ros-wrapper.md#lifecycle) |
| Installing a new global plan | `setPlan()` | `283-339` | [ROS Wrapper](implementation/ros-wrapper.md#setplan-installing-a-new-global-plan) |
| Per-cycle control | `computeVelocityCommands()` | `342-485` | [ROS Wrapper](implementation/ros-wrapper.md#computevelocitycommands-the-per-cycle-call) |
| nav2 speed-limit zones | `setSpeedLimit()` | `488-510` | [ROS Wrapper](implementation/ros-wrapper.md#setspeedlimit-honoring-speed-limited-zones) |
| Live parameter updates | `dynamicParametersCallback()` | `178-238` | [Parameter Reference](parameters.md) |
| Parameter loading | `loadParameters()` | `102-158` | [Parameter Reference](parameters.md) |
| Moving-window plan transform | `transformGlobalPlan()` (`conversions_and_types.cpp`) | `95-204` | [ROS Wrapper](implementation/ros-wrapper.md#the-moving-window-plan-transform) |
| Footprint-derived turning radius | `getCircumscribedRadius()` (`conversions_and_types.cpp`) | `206-224` | [Failure Cases](failure-cases.md#bad-footprint) |

## `EBandVisualization` (`eband_visualization.cpp`)

| Concept | Function | Location | Explained on |
|---|---|---|---|
| Bubble → sphere marker | `bubbleToMarker()` | `214-253` | [Visualization](implementation/visualization.md) |
| Force → arrow marker (debug-only) | `forceToMarker()` | `298-391` | [Visualization](implementation/visualization.md#what-actually-gets-published) |

## Bugs fixed during the ROS2 port

| Bug | Where | Fixed by | Explained on |
|---|---|---|---|
| Force magnitude double-counted `F.x` instead of using `F.y` | `applyForces()`, `moveApproximateEquilibrium()` | commit `a59a1b8` | [`EBandPlanner`](implementation/eband-planner.md#the-optimization-loop-optimizeband-modifybandartificialforce-applyforces-moveapproximateequilibrium) |
| Dereferenced `global_plan[0]` before checking for an empty plan | `transformGlobalPlan()` (`conversions_and_types.cpp`) | commit `a59a1b8` | [ROS Wrapper](implementation/ros-wrapper.md) |
| Division by zero for a degenerate/empty footprint | `getCircumscribedRadius()` (`conversions_and_types.cpp`) | commit `a59a1b8` | [Failure Cases - bad footprint](failure-cases.md#bad-footprint) |
| Division by zero on a genuine zero-translation twist | `limitTwist()` | commit `a59a1b8` | [Trajectory Controller](implementation/trajectory-controller.md#limittwist-the-final-safety-clamp) |
| Invalid marker alpha (`1.25`, outside `[0,1]`) | `forceToMarker()` | commit `a59a1b8` | [Visualization](implementation/visualization.md) |
| Wild `delete` of an uninitialized `world_model_` pointer | (removed entirely) | commit `f53e780` | [ROS Wrapper](implementation/ros-wrapper.md#lifecycle) |

## Known dead code (not bugs, just unused)

| Item | Where | Note |
|---|---|---|
| `footprint_spec_` member | `EBandPlanner`, `eband_local_planner.hpp:177` | Assigned once, never read; `getCircumscribedRadius()` is used everywhere instead. See [`EBandPlanner`](implementation/eband-planner.md#known-dead-code). |
| `bubbleHeadingToMarker()` | `EBandVisualization` | Fully implemented, zero call sites. |
| `publishForceList()` / per-bubble `publishForce()` | `EBandVisualization` / `EBandPlanner` | Only called inside `#ifdef DEBUG_EBAND_`, which is commented out by default. See [Visualization](implementation/visualization.md#what-actually-gets-published). |

## Known design limitations (not bugs - flagged directly in code comments)

| Limitation | Where | Note |
|---|---|---|
| External force isn't corrected for the discontinuity at the edge of the influence region | `calcExternalForces()` | See [Forces](algorithm/forces.md#external-force-stay-away-from-obstacles). |
| Gap-fill interpolation is naive linear/Euler-angle midpoint, not a kinematic spline | `interpolateBubbles()` | See [`EBandPlanner`](implementation/eband-planner.md#refinement-refineband-removeandfill-fillgap). |
| Bubble distance/difference calculations ignore robot kinematics (holonomic Euclidean model only) | `calcBubbleDistance()`, `calcBubbleDifference()` | Compensated for downstream by `differential_drive_hack_` in the trajectory controller, not in the band geometry itself. |
| No local repair strategy on an in-collision frame - hard failure instead | `optimizeBand()`, `convertPlanToBand()`, `fillGap()` | See [Failure Cases - band snapping](failure-cases.md#band-snapping-band-breaking). |
