# Elastic Band Local Planner

**`eband_local_planner`** is a [nav2](https://docs.nav2.org) controller plugin (`nav2_core::Controller`) that implements the **Elastic Band** method on the SE2 manifold - it takes the sparse, kinked path your global planner hands it and relaxes it, in real time, into something a real robot can actually drive: smooth, obstacle-clear, and locally reactive to things the global planner never saw.

This site is not a copy of the source comments. It's a from-scratch explanation of *why* the algorithm exists, *how* it works mechanically, *what every parameter actually does to the math*, and *how to diagnose it when your robot is misbehaving* - grounded directly in this package's C++ implementation, with file/line references throughout.

<div class="grid cards" markdown>

-   :material-lightbulb-on-outline: **New to local planning?**

    Start with [Introduction](introduction.md) and [Motivation](motivation.md) to understand what problem this package solves and why a discrete path isn't enough.

-   :material-vector-line: **Want the algorithm?**

    [The Elastic Band Algorithm](algorithm/index.md) builds up bubbles, forces, and the optimization loop from first principles - no prior background assumed.

-   :material-function-variant: **Want the math?**

    [Mathematical Explanation](mathematics.md) writes out every formula the planner evaluates, with a plain-English intuition for each one.

-   :material-code-braces: **Reading the source?**

    [Implementation Walkthrough](implementation/index.md) and [Code References](code-references.md) map every concept to the exact function and file/line that implements it.

-   :material-tune-vertical: **Tuning a real robot?**

    [Parameter Reference](parameters.md) and the [Tuning Guide](tuning-guide.md) go symptom-first: *"my robot oscillates"* → here's why, here's what to change.

-   :material-gamepad-variant-outline: **Just want to play?**

    The [Interactive Playground](playground/index.md) runs a JavaScript port of the real bubble/force/optimization math directly in your browser. No ROS install required.

</div>

## What you'll come away understanding

- Why a robot can't just "follow the dots" of a global plan, and what the elastic-band model does instead.
- What a *bubble* is, why its radius comes from the costmap, and how a chain of bubbles becomes a deformable "band".
- The two forces that fight over each bubble's position - one that wants to straighten the path, one that wants to keep it away from obstacles - and how the optimizer balances them.
- How that abstract band gets turned into an actual `Twist` command sent to the robot, for both differential-drive and holonomic bases.
- Which of the ~28 parameters actually change which behavior, with realistic ranges instead of just the default values.
- How to read the symptoms of a badly-tuned planner (oscillation, wall-hugging, corner-cutting, corridor failures) back to their root cause.

## Scope and honesty

This documents `eband_local_planner` as it exists on the `jazzy` branch: a ROS2/nav2 port of the original ROS1 `move_base` plugin, with several latent bugs from the original implementation fixed along the way (division-by-zero on degenerate footprints, an incorrect force-magnitude computation, an empty-plan dereference, and others - see [Common Failure Cases](failure-cases.md) and [Code References](code-references.md)). Where the implementation has a known rough edge or a TODO left in by the original authors, this site says so explicitly rather than glossing over it - you'll find these called out as "Known limitation" asides throughout.
