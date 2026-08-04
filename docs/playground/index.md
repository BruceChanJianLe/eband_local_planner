# Interactive Playground

Every demo on this page and its sub-pages runs a JavaScript port of the real bubble/force/optimization math from `eband_local_planner.cpp` - not a cartoon approximation. See `docs/javascripts/eband-engine.js` (linked from every demo page) if you want to compare the JS directly against the C++ it mirrors; the function-level mapping is documented at the top of that file and in [Code References](../code-references.md).

**Nothing here needs ROS installed.** Everything runs client-side, in your browser, on a small synthetic 2D scene with circular obstacles.

## How to read these demos

Every demo has:

- A **canvas** showing obstacles (red circles), the band (blue polyline with bubble markers), and sometimes the robot/goal as separate markers.
- One or more **sliders** that map directly to a real `eband_local_planner` parameter - the label tells you which one.
- Some demos let you **drag** the robot, goal, or obstacles directly; look for a "drag to move" hint under the canvas.

None of the numeric ranges on the sliders are metres or the exact ROS parameter defaults - the canvas is a small, fixed-size arbitrary coordinate space so the effects are easy to see, not a metric simulation of a real robot. The *relationships* (higher gain → stronger pull/push, smaller overlap requirement → narrower passable gaps, etc.) are what transfer directly to tuning a real robot; the literal numbers on the sliders don't.

## Suggested order

If you haven't read [The Elastic Band Algorithm](../algorithm/index.md) yet, these demos will make much more sense after you have - they're built to *reinforce* that reading, not replace it.

1. [Bubble Radius](bubble-radius.md) - see how a bubble's size responds to nearby obstacles.
2. [Internal Force](internal-force.md) - watch the band tighten as tension increases.
3. [Obstacle Repulsion](obstacle-repulsion.md) - watch the band push away from an obstacle in real time.
4. [Elastic Constant](elastic-constant.md) - the tug-of-war between straightening and avoiding, animated.
5. [Optimization Animation](optimization-animation.md) - step through iteration 0, 1, 2, ... with play/pause/scrub.
6. [Narrow Corridor Demo](narrow-corridor.md) - see exactly why a corridor is or isn't passable.
7. [Goal Near Obstacle](goal-near-obstacle.md) - drag robot, goal, and obstacles freely.
8. [Full Parameter Playground](full-simulator.md) - every parameter, one scene, all at once.
