# Mathematical Explanation

This page writes out every formula the planner actually evaluates, in the order they're used: turning a pose into a bubble radius, computing forces, and turning forces into motion. Each formula gets three things: **what it computes**, its **intuition** in plain English, and its **effect** on the optimization. If you want the surrounding algorithmic story instead of the raw formulas, read [The Elastic Band Algorithm](algorithm/index.md) first - this page assumes you've seen that.

Throughout, $\gamma$ = the `cost_scaling_factor` of the inflation layer (`costmap_weight` without this layer), $k_i$ = `eband_internal_force_gain`, $k_e$ = `eband_external_force_gain`, and bubble $i$ has center $c_i = (x_i, y_i)$ and expansion (radius) $r_i$.

## Bubble expansion

The costmap's inflation layer computes a **cost** from a **distance**:

\[
\text{cost}(d) = (C_{\max} - 1) \cdot e^{-\gamma_{\text{layer}} \cdot d}
\]

where $d$ is distance beyond the robot's inscribed radius and $\gamma_{\text{layer}}$ is the inflation layer's own `cost_scaling_factor`. `calcObstacleKinematicDistance()` runs this **backwards**, recovering an approximate distance from whatever cost is already sitting in the costmap cell:

\[
r = -\frac{1}{\gamma}\ln\!\left(\frac{\text{cost}}{C_{\max}-1}\right)
\]

with $\gamma = \gamma_{\text{layer}}$, read from the inflation layer. Lethal and inscribed-obstacle cost, and by default unknown space, are short-circuited to $r = 0$. Free space (`cost == 0`) is floored at `cost = 1` to keep the logarithm defined. The result is limited to `inflation_radius` minus the inscribed radius (at least one cell), because the costmap proves no more free distance than that.

!!! note "Intuition"
    This is just "invert the exponential decay to get distance back out of cost." Both sides use the same decay rate, so $r$ is the real distance up to the resolution of the costmap. Only without an inflation layer does the rate come from [`costmap_weight`](parameters.md#costmap_weight).

!!! note "Effect on optimization"
    $r_i$ isn't just a rendering radius - it's reused as **both** the finite-difference sampling offset in the external force (below) **and** the adaptive step size during optimization ([The Optimization Loop](algorithm/optimization-loop.md)). An under- or over-estimated $r_i$ therefore biases both how strongly obstacles are felt and how far bubbles are allowed to jump per iteration.

## Bubble connectivity (overlap)

Two adjacent bubbles are treated as connected only if:

\[
\lVert c_i - c_{i+1} \rVert < \eta \cdot (r_i + r_{i+1})
\]

where $\eta$ = `eband_min_relative_overlap` (default 0.7).

!!! note "Intuition"
    Two circles just touching would satisfy $\lVert c_i - c_{i+1}\rVert = r_i + r_{i+1}$. Requiring the distance to be *less* than $\eta$ times that sum forces a real overlap margin - at $\eta = 0.7$, the bubbles must overlap by about 30% of their combined size, not merely kiss at the edges.

!!! note "Effect on optimization"
    Higher $\eta$ → more, smaller, more strictly-verified bubbles (denser band, more per-cycle computation, but tighter obstacle-clearance guarantees between bubbles). Lower $\eta$ → sparser bubbles, cheaper, but a coarser guarantee about what's actually clear between two centers.

## Internal force

For interior bubble $i$ with neighbors $i-1$ and $i+1$:

\[
\vec{d}_1 = c_{i-1} - c_i, \qquad \vec{d}_2 = c_{i+1} - c_i
\]

\[
\vec{F}_{\text{int}} = k_i \left( \frac{\vec{d}_1}{\lVert \vec{d}_1 \rVert} + \frac{\vec{d}_2}{\lVert \vec{d}_2 \rVert} \right)
\]

(with $\lVert \vec{d}_1\rVert$ or $\lVert \vec{d}_2\rVert$ replaced by a large constant if the neighbor is closer than `eband_tiny_bubble_distance`, effectively switching that term off to avoid dividing by a near-zero distance.)

!!! note "Intuition"
    Each term is a **unit vector** toward a neighbor - the pull toward a neighbor doesn't get stronger just because the neighbor happens to be farther away. If bubble $i$ sits exactly at the midpoint of its neighbors, the two unit vectors point in opposite directions and cancel exactly; any deviation from that midpoint produces a net pull back toward it. This is what makes the band behave like elastic tension rather than a literal spring (a real spring's force would scale *with* distance, not be independent of it).

!!! note "Effect on optimization"
    $k_i$ is a pure gain knob on how aggressively the band straightens itself out. Push it too high relative to $k_e$ and the band will straighten right through obstacles it should be avoiding; too low and the band stays needlessly kinked. See [Tuning Guide - corner cutting](tuning-guide.md#robot-cuts-corners) and the [Elastic Constant](playground/elastic-constant.md) playground demo.

## External force

For a bubble at $(x, y)$ with expansion $r$, let $D(x,y)$ be the distance-to-obstacle field (the same function used for bubble expansion). The external force is a **finite-difference gradient estimate**, sampled at the bubble's own edges:

\[
F_x = -k_e \cdot \frac{D(x-r, y) - D(x+r, y)}{2r}, \qquad
F_y = -k_e \cdot \frac{D(x, y-r) - D(x, y+r)}{2r}
\]

(with $r$ floored at `eband_tiny_bubble_expansion` in the denominator to avoid dividing by a near-zero radius.) With [`eband_obstacle_clearance`](parameters.md#eband_obstacle_clearance) set, $k_e$ is multiplied by the factor given there.

!!! note "Intuition"
    This is a central-difference approximation of $-k_e \nabla D$ - the direction of *steepest increase* in distance-to-obstacle, scaled by how much that distance changes across the bubble's own diameter. $D$ is a distance, so beside a wall its slope is about one everywhere in the inflated area, and so is the strength of the push relative to $k_e$. Once the bubble is big enough that both edges see essentially the same (saturated, far-from-anything) distance, the numerator goes to zero and the push vanishes.

!!! note "Effect on optimization"
    $k_e$ directly trades off "how close to obstacles is the optimizer willing to let the band settle" against "how much does the band get pushed off the straight-line-shortest path." See [Tuning Guide - robot hugs walls](tuning-guide.md#robot-hugs-walls) and the [Obstacle Repulsion](playground/obstacle-repulsion.md) playground demo. Because this is a *sampled* gradient rather than an analytic one, it also inherits a known rough edge: it's not corrected for the discontinuity at the boundary of the costmap's inflation/influence region (see the note in [Internal & External Forces](algorithm/forces.md#external-force-stay-away-from-obstacles)).

## Combining forces: tangential suppression

The total raw force is simple superposition, $\vec{F} = \vec{F}_{\text{int}} + \vec{F}_{\text{ext}}$, plus the optional pull towards the global plan ([`eband_plan_force_gain`](parameters.md#eband_plan_force_gain)). Before it's allowed to move anything, the component of $\vec{F}$ parallel to the band's local direction is removed via **vector rejection**. Let $\vec{t} = c_{i+1} - c_{i-1}$ (the band's direction through bubble $i$):

\[
\vec{F}_{\perp} = \vec{F} - \frac{\vec{F}\cdot\vec{t}}{\vec{t}\cdot\vec{t}}\,\vec{t}
\]

!!! note "Intuition"
    $\frac{\vec{F}\cdot\vec{t}}{\vec{t}\cdot\vec{t}}\,\vec{t}$ is the projection of $\vec{F}$ onto $\vec{t}$ - the part of the force that points along the path. Subtracting it off leaves only the part perpendicular to the path. Sliding a bubble along a path that already exists doesn't change the path's *shape*, so that component is pure waste; only the perpendicular part is worth spending an optimization step on.

!!! note "Effect on optimization"
    Without this step, bubbles would tend to bunch up or spread out unevenly along the path direction without ever actually improving its shape - this keeps every optimization step "on-target."

## Applying a force: the adaptive step

A bubble's position update is:

\[
c_i^{\text{new}} = c_i + r_i \cdot \vec{F}_{\perp}
\]

!!! note "Intuition"
    The step size is literally the bubble's own current radius - a bubble with lots of breathing room takes a bigger step; a bubble squeezed near an obstacle takes a cautious small one. It's a free, geometrically-motivated adaptive learning rate: no separate step-size parameter needs tuning.

!!! note "Effect on optimization"
    This is why $r_i$ (bubble expansion) has an outsized effect on convergence behavior: it scales *both* how strongly external forces are felt (the gradient sampling offset above) *and* how far each step actually moves the bubble. A very small `eband_tiny_bubble_expansion` floor can let this step size shrink toward zero right where it matters most (near an obstacle), stalling further refinement in exactly the region that needs it.

## Equilibrium approximation (bounded bisection)

After a step, the force is recomputed at the new position. If the new force $\vec{F}^{\text{new}}$ points opposite the force $\vec{F}^{\text{old}}$ that produced the step ($\vec{F}^{\text{new}}\cdot\vec{F}^{\text{old}} < 0$ - a sign flip, i.e. overshoot) **and** it's still large relative to the old one:

\[
\lVert \vec{F}^{\text{new}} \rVert > \rho \cdot \lVert \vec{F}^{\text{old}} \rVert \quad \text{and} \quad \lVert \vec{F}^{\text{new}} \rVert > \sigma
\]

(where $\rho$ = `eband_equilibrium_relative_overshoot`, default 0.75, and $\sigma$ = `eband_significant_force_lower_bound`, default 0.15), the planner retries with **half the step**, recursively, up to `eband_equilibrium_approx_max_recursion_depth` (default 4) times:

\[
\Delta^{(n+1)} = -\tfrac{1}{2}\Delta^{(n)} \quad \text{(if still overshooting)}, \qquad
\Delta^{(n+1)} = +\tfrac{1}{2}\Delta^{(n)} \quad \text{(if not yet overshot)}
\]

!!! note "Intuition"
    This is a bounded bisection line search: a sign flip in force is the tell-tale sign you stepped past a local equilibrium (like a ball rolling past the bottom of a valley), so halve the step and try again from the *new* position, in the direction that force now suggests. If the overshoot wasn't "significant" ($\rho$/$\sigma$ thresholds), it's not worth spending more recursion on - just accept the position.

!!! note "Effect on optimization"
    Without this refinement, individual bubbles could visibly oscillate step-to-step in a narrow gap between two competing pulls. With it, a bubble converges toward a local balance point within the same optimization pass, at the cost of up to `max_recursion_depth` extra force evaluations for that one bubble. See the [Optimization Animation](playground/optimization-animation.md) demo to watch this bisection happen bubble-by-bubble.

## The trajectory controller's control law (holonomic mode)

Once the band is optimized, `EBandTrajectoryCtrl` turns it into a velocity command. In holonomic mode (`differential_drive: false`), this follows a **virtual-mass, spring-damper feedforward controller** (Khatib, 1986) rather than a simple proportional controller:

\[
\vec{v}_{\text{desired}} = \frac{k_p}{k_\nu}\,\vec{e}, \qquad
\vec{a} = \frac{k_\nu}{m}\left(\vec{v}_{\text{desired}} - \vec{v}_{\text{current}}\right), \qquad
\vec{v}_{\text{current}} \mathrel{+}= \vec{a}\cdot\Delta t
\]

where $\vec{e}$ is the deviation between the robot and a look-ahead point on the band (`control_deviation`), $k_p$ = `k_prop`, $k_\nu$ = `k_damp`, $m$ = `virtual_mass`, and $\Delta t = 1/\texttt{ctrl\_rate}$.

!!! note "Intuition"
    This models the robot as a point mass $m$ being pulled toward the band by a spring of stiffness $k_p$ and damped by a viscous damper of coefficient $k_\nu$ - literally $F = ma$ applied to a virtual dynamical system, then integrated one step (semi-implicit Euler) per control cycle. It's the same style of controller used in classical operational-space / potential-field obstacle avoidance.

!!! note "Effect on optimization"
    $k_p/k_\nu$ sets the *equilibrium velocity* the system is trying to reach; $k_\nu/m$ sets how fast it accelerates toward that velocity. A large `virtual_mass` makes the robot sluggish to accelerate (smoother, but slower to react); a large `k_damp` relative to `k_prop` makes it heavily damped (less overshoot, less aggressive tracking). See [Parameter Reference](parameters.md#k_prop) and [Implementation Walkthrough - EBandTrajectoryCtrl](implementation/trajectory-controller.md) for the full derivation including the look-ahead point and speed-limiting logic.

The default `differential_drive: true` mode instead uses a simpler, case-based proportional controller (angular error → angular velocity, with a cosine-derated linear velocity while turning) - see [Implementation Walkthrough - EBandTrajectoryCtrl](implementation/trajectory-controller.md#differential-drive-mode-default) for that control law in full.

## Braking-distance speed limit

Independent of which control mode is active, the maximum speed allowed within a given bubble is bounded by a **kinematic braking-distance** constraint:

\[
v_{\max} = \sqrt{2 \cdot r \cdot a_{\max}}
\]

where $r$ is the bubble's expansion and $a_{\max}$ = `max_acceleration`.

!!! note "Intuition"
    This is the standard $v^2 = 2as$ relation, solved for the maximum speed you could be going right now and still stop (with deceleration $a_{\max}$) before running out of the free space represented by this bubble's radius. It's recursively extended to look one bubble ahead as well, so the robot starts slowing down before it reaches a narrowing part of the band, not only once it's already there.

!!! note "Effect on optimization"
    This is what keeps the elastic band's purely-geometric optimization *kinematically sane* downstream - even though the band itself never reasons about velocity or timing, the trajectory controller layer enforces that speed never outpaces the robot's ability to stop within the free space that's actually been verified.

Next: [Implementation Walkthrough](implementation/index.md) - where every one of these formulas lives in the actual C++ source.
