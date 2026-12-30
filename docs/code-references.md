# Code References

A direct index from concept to implementation. If you already know *what* you're looking for (the equilibrium bisection, the goal-tolerance state machine, whatever) and just want the exact function, start here rather than re-reading the full walkthrough. Every row links to the page that explains the *why*, not just the *where*.

## `EBandPlanner` (`eband_local_planner.cpp`)

| Concept | Function | Location | Explained on |
|---|---|---|---|
| Bubble radius from costmap cost | `calcObstacleKinematicDistance()` | `2097-2158` | [Bubbles](algorithm/bubbles.md), [Mathematics](mathematics.md#bubble-expansion) |
| Path → band conversion | `convertPlanToBand()` | `2163-2218` | [`EBandPlanner`](implementation/eband-planner.md#band-construction-convertplantoband) |
| Band → path conversion | `convertBandToPlan()` | - | [`EBandPlanner`](implementation/eband-planner.md) |
| Gap-closing / redundancy removal | `refineBand()`, `removeAndFill()` | `737-776`, `779-939` | [Bubbles](algorithm/bubbles.md#filling-gaps) |
| Recursive gap bisection | `fillGap()` | `942-1083` | [Bubbles](algorithm/bubbles.md#filling-gaps) |
| Bubble connectivity test | `checkOverlap()` | `1996-2021` | [Bubbles](algorithm/bubbles.md#what-makes-two-bubbles-connected), [Mathematics](mathematics.md#bubble-connectivity-overlap) |
| Midpoint interpolation for gap-filling | `interpolateBubbles()` | `1952-1993` | [`EBandPlanner`](implementation/eband-planner.md#refinement-refineband-removeandfill-fillgap) |
| Straight-line distance between bubbles | `calcBubbleDistance()` | `2024-2056` | [Bubbles](algorithm/bubbles.md#what-makes-two-bubbles-connected) |
| Bubble-to-bubble difference vector | `calcBubbleDifference()` | `2059-2094` | [Mathematics](mathematics.md#internal-force) |
| Internal (tension) force | `calcInternalForces()` | `1629-1704` | [Forces](algorithm/forces.md#internal-force-straighten-out), [Mathematics](mathematics.md#internal-force) |
| External (repulsion) force | `calcExternalForces()` | `1707-1848` | [Forces](algorithm/forces.md#external-force-stay-away-from-obstacles), [Mathematics](mathematics.md#external-force) |
| Pull towards the global plan (off by default) | `addPlanForce()` | `1851-1892` | [Forces](algorithm/forces.md#plan-force-back-to-the-route-optional) |
| Force superposition | `getForcesAt()` | `1589-1626` | [`EBandPlanner`](implementation/eband-planner.md#forces-getforcesat-calcinternalforces-calcexternalforces-suppresstangentialforces) |
| Tangential-component removal | `suppressTangentialForces()` | `1895-1947` | [Forces](algorithm/forces.md#combining-and-filtering-the-forces), [Mathematics](mathematics.md#combining-forces-tangential-suppression) |
| Decay rate and free-space limit from the inflation layer | `updateInflationParameters()` | `132-160` | [Bubbles](algorithm/bubbles.md#where-the-radius-comes-from) |
| Footprint check of the band | `isBandInCollision()`, `isPoseInCollision()` | `681-734`, `621-678` | [`EBandPlanner`](implementation/eband-planner.md#footprint-checks) |
| Footprint check of a command | `isCommandCollisionFree()` | `544-616` | [`EBandPlanner`](implementation/eband-planner.md#footprint-checks) |
| Outer optimization loop | `optimizeBand()` | `454-541` | [Optimization Loop](algorithm/optimization-loop.md#sweeping-the-whole-band) |
| One forward+backward sweep | `modifyBandArtificialForce()` | `1088-1242` | [Optimization Loop](algorithm/optimization-loop.md#sweeping-the-whole-band) |
| Single-bubble move + adaptive step | `applyForces()` | `1245-1452` | [Optimization Loop](algorithm/optimization-loop.md#one-bubbles-move-adaptive-step-size), [Mathematics](mathematics.md#applying-a-force-the-adaptive-step) |
| Bisection equilibrium search | `moveApproximateEquilibrium()` | `1455-1586` | [Optimization Loop](algorithm/optimization-loop.md#when-a-step-overshoots-the-equilibrium-approximation), [Mathematics](mathematics.md#equilibrium-approximation-bounded-bisection) |

## `EBandTrajectoryCtrl` (`eband_trajectory_controller.cpp`)

| Concept | Function | Location | Explained on |
|---|---|---|---|
| Diff-drive control law (default) | `getTwistDifferentialDrive()` | `170-343` | [Trajectory Controller](implementation/trajectory-controller.md#differential-drive-mode-default) |
| Holonomic virtual-mass control law | `getTwist()` | `346-687` | [Trajectory Controller](implementation/trajectory-controller.md#holonomic-mode-differential_drive-false), [Mathematics](mathematics.md#the-trajectory-controllers-control-law-holonomic-mode) |
| Braking-distance speed limit | `getBubbleTargetVel()` | `690-747` | [Mathematics](mathematics.md#braking-distance-speed-limit) |
| Final safety clamp | `limitTwist()` | `842-895` | [Trajectory Controller](implementation/trajectory-controller.md#limittwist-the-final-safety-clamp) |
| Frame-difference helper (holonomic) | `getFrame1ToFrame2InRefFrame()` | - | [Trajectory Controller](implementation/trajectory-controller.md#two-frame-difference-helpers-two-different-purposes) |
| Frame-difference helper (diff-drive) | `getFrame1ToFrame2InRefFrameNew()` | - | [Trajectory Controller](implementation/trajectory-controller.md#two-frame-difference-helpers-two-different-purposes) |

## `EBandPlannerROS` (`eband_local_planner_ros.cpp`)

| Concept | Function | Location | Explained on |
|---|---|---|---|
| Plugin lifecycle | `configure()`/`activate()`/`deactivate()`/`cleanup()` | `50-99`, `247-271` | [ROS Wrapper](implementation/ros-wrapper.md#lifecycle) |
| Installing a new global plan | `setPlan()` | `289-388` | [ROS Wrapper](implementation/ros-wrapper.md#setplan-installing-a-new-global-plan) |
| Per-cycle control | `computeVelocityCommands()` | `391-564` | [ROS Wrapper](implementation/ros-wrapper.md#computevelocitycommands-the-per-cycle-call) |
| nav2 speed-limit zones | `setSpeedLimit()` | `567-589` | [ROS Wrapper](implementation/ros-wrapper.md#setspeedlimit-honoring-speed-limited-zones) |
| Live parameter updates | `dynamicParametersCallback()` | `181-244` | [Parameter Reference](parameters.md) |
| Parameter loading | `loadParameters()` | `102-161` | [Parameter Reference](parameters.md) |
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
| `bubbleHeadingToMarker()` | `EBandVisualization` | Fully implemented, zero call sites. |
| `publishForceList()` / per-bubble `publishForce()` | `EBandVisualization` / `EBandPlanner` | Only called inside `#ifdef DEBUG_EBAND_`, which is commented out by default. See [Visualization](implementation/visualization.md#what-actually-gets-published). |

## Known design limitations (not bugs - flagged directly in code comments)

| Limitation | Where | Note |
|---|---|---|
| External force isn't corrected for the discontinuity at the edge of the influence region | `calcExternalForces()` | `eband_obstacle_clearance` avoids it. See [Forces](algorithm/forces.md#external-force-stay-away-from-obstacles). |
| Gap-fill interpolation is naive linear/Euler-angle midpoint, not a kinematic spline | `interpolateBubbles()` | See [`EBandPlanner`](implementation/eband-planner.md#refinement-refineband-removeandfill-fillgap). |
| Bubble distance/difference calculations ignore robot kinematics (holonomic Euclidean model only) | `calcBubbleDistance()`, `calcBubbleDifference()` | Compensated for downstream by `differential_drive_hack_` in the trajectory controller, not in the band geometry itself. |
| No local repair strategy on an in-collision frame - hard failure instead | `optimizeBand()`, `convertPlanToBand()`, `fillGap()` | See [Failure Cases - band snapping](failure-cases.md#band-snapping-band-breaking). |
