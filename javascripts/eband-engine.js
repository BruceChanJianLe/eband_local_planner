// eband-engine.js
//
// A small physics engine that mirrors the real Elastic Band math implemented
// in eband_local_planner.cpp, so the interactive demos on this site behave
// like the actual planner rather than a cartoon approximation.
//
// Mapping to the C++ implementation (see the "Code References" page):
//   distanceField()        ~= EBandPlanner::calcObstacleKinematicDistance()
//   internalForce()        ~= EBandPlanner::calcInternalForces()
//   externalForce()        ~= EBandPlanner::calcExternalForces()
//   suppressTangential()   ~= EBandPlanner::suppressTangentialForces()
//   sweepOnce()/applyForce ~= EBandPlanner::modifyBandArtificialForce()/applyForces()
//   moveApproximateEquilibrium() ~= same-named function in eband_local_planner.cpp
//   refineBand()           ~= EBandPlanner::refineBand()/removeAndFill()/fillGap()
//
// Units are arbitrary "world" units on a small 2D canvas (not metres from a
// real costmap), but every ratio and formula is the same one the planner uses.

export function defaultParams() {
  return {
    internalForceGain: 1.0, // eband_internal_force_gain
    externalForceGain: 2.0, // eband_external_force_gain
    minRelativeOverlap: 0.7, // eband_min_relative_overlap
    tinyBubbleDistance: 0.5, // eband_tiny_bubble_distance (scaled to canvas units)
    tinyBubbleExpansion: 0.5, // eband_tiny_bubble_expansion
    numIterations: 3, // num_iterations_eband_optimization
    maxRecursionDepth: 4, // eband_equilibrium_approx_max_recursion_depth
    equilibriumRelativeOvershoot: 0.75, // eband_equilibrium_relative_overshoot
    significantForce: 0.15, // eband_significant_force_lower_bound
    maxExpansion: 60, // clamp: stand-in for "far from any obstacle" / costmap edge
    minBubbleExpansionFloor: 4, // purely a rendering/robot-radius floor for the demos
  };
}

// --- geometry helpers --------------------------------------------------

function vsub(a, b) {
  return { x: a.x - b.x, y: a.y - b.y };
}
function vadd(a, b) {
  return { x: a.x + b.x, y: a.y + b.y };
}
function vscale(a, s) {
  return { x: a.x * s, y: a.y * s };
}
function vlen(a) {
  return Math.sqrt(a.x * a.x + a.y * a.y);
}
function vdot(a, b) {
  return a.x * b.x + a.y * b.y;
}

// --- distance-to-obstacle field -----------------------------------------
//
// Real costmaps store an inflated *cost*, and calcObstacleKinematicDistance()
// inverts the inflation layer's exponential decay to recover a metric
// distance. Geometrically that recovered distance is just "how far is this
// point from the nearest obstacle surface" (capped at the edge of the
// inflation/influence region, beyond which cost is 0). Obstacles are either
// circles ({x,y,r}) or axis-aligned rectangles ({x,y,hw,hh}, half-width/
// half-height), so that distance has a simple closed form and we clamp it
// the same way the real costmap effectively does.
function distanceToObstacle(x, y, o) {
  if (o.r !== undefined) {
    return Math.sqrt((x - o.x) * (x - o.x) + (y - o.y) * (y - o.y)) - o.r;
  }
  const dx = Math.max(Math.abs(x - o.x) - o.hw, 0);
  const dy = Math.max(Math.abs(y - o.y) - o.hh, 0);
  if (dx === 0 && dy === 0) return -Math.min(o.hw - Math.abs(x - o.x), o.hh - Math.abs(y - o.y));
  return Math.sqrt(dx * dx + dy * dy);
}

export function distanceField(x, y, obstacles, params) {
  let d = params.maxExpansion;
  for (const o of obstacles) {
    const dist = distanceToObstacle(x, y, o);
    if (dist < d) d = dist;
  }
  return Math.max(0, Math.min(d, params.maxExpansion));
}

export function makeBubble(x, y, obstacles, params) {
  return { x, y, expansion: distanceField(x, y, obstacles, params) };
}

// Converts a polyline of waypoints into a band of bubbles (analogous to
// EBandPlanner::convertPlanToBand). Returns null if any waypoint is already
// inside an obstacle (expansion 0), matching the real "cannot start a band
// in collision" failure.
export function buildBand(waypoints, obstacles, params) {
  const band = waypoints.map((w) => makeBubble(w.x, w.y, obstacles, params));
  if (band.some((b) => b.expansion <= 0)) return null;
  return band;
}

// --- overlap / connectivity ----------------------------------------------

// Mirrors EBandPlanner::checkOverlap(): two bubbles are connected only if
// their centers are closer than minRelativeOverlap * (sum of radii) - i.e.
// they must overlap by roughly (1 - minRelativeOverlap) of their combined size.
export function checkOverlap(b1, b2, params) {
  const dist = vlen(vsub(b1, b2));
  return dist < params.minRelativeOverlap * (b1.expansion + b2.expansion);
}

// Mirrors EBandPlanner::fillGap(): recursively bisects a gap between two
// bubbles, inserting an interpolated midpoint bubble until every adjacent
// pair overlaps, or an obstacle is discovered at some interpolated midpoint
// (band "breaks").
function fillGap(b1, b2, obstacles, params, depth) {
  if (depth > 12) return { ok: false, inserted: [] };
  const mid = makeBubble((b1.x + b2.x) / 2, (b1.y + b2.y) / 2, obstacles, params);
  if (mid.expansion <= params.tinyBubbleExpansion) {
    return { ok: false, inserted: [] }; // an obstacle sits between the two bubbles
  }
  let left = { ok: true, inserted: [] };
  let right = { ok: true, inserted: [] };
  if (!checkOverlap(b1, mid, params)) left = fillGap(b1, mid, obstacles, params, depth + 1);
  if (!checkOverlap(mid, b2, params)) right = fillGap(mid, b2, obstacles, params, depth + 1);
  if (!left.ok || !right.ok) return { ok: false, inserted: [] };
  return { ok: true, inserted: [...left.inserted, mid, ...right.inserted] };
}

// Mirrors EBandPlanner::refineBand()/removeAndFill(): closes gaps between
// non-overlapping neighbors and drops redundant bubbles that a neighbor's
// neighbor already covers. Returns { band, broken }.
export function refineBand(band, obstacles, params) {
  if (band.length < 2) return { band, broken: false };
  const out = [band[0]];
  for (let i = 1; i < band.length; i++) {
    const prev = out[out.length - 1];
    const curr = band[i];
    if (!checkOverlap(prev, curr, params)) {
      const gap = fillGap(prev, curr, obstacles, params, 0);
      if (!gap.ok) return { band: out.concat(band.slice(i)), broken: true };
      out.push(...gap.inserted);
    }
    out.push(curr);
  }
  // redundancy removal: drop a bubble whose neighbors-of-neighbors already overlap
  const pruned = [out[0]];
  for (let i = 1; i < out.length - 1; i++) {
    const nextKept = out[i + 1];
    if (pruned.length >= 1 && checkOverlap(pruned[pruned.length - 1], nextKept, params)) {
      continue; // out[i] is redundant
    }
    pruned.push(out[i]);
  }
  pruned.push(out[out.length - 1]);
  return { band: pruned, broken: false };
}

// --- forces ---------------------------------------------------------------

// Mirrors EBandPlanner::calcInternalForces(): each neighbor pulls with a
// unit-vector-like force (the difference to the neighbor, normalized by its
// own length) scaled by internalForceGain - independent of how far the
// neighbor is, as long as it's not "tiny". This is what tightens the band
// like an elastic string.
export function internalForce(i, band, params) {
  if (i <= 0 || i >= band.length - 1) return { x: 0, y: 0 };
  const curr = band[i];
  const prev = band[i - 1];
  const next = band[i + 1];

  const diff1 = vsub(prev, curr);
  let dist1 = vlen(diff1);
  const diff2 = vsub(next, curr);
  let dist2 = vlen(diff2);

  if (dist1 <= params.tinyBubbleDistance) dist1 = 1e6;
  if (dist2 <= params.tinyBubbleDistance) dist2 = 1e6;

  const term1 = vscale(diff1, 1 / dist1);
  const term2 = vscale(diff2, 1 / dist2);
  return vscale(vadd(term1, term2), params.internalForceGain);
}

// Mirrors EBandPlanner::calcExternalForces(): a finite-difference estimate of
// -grad(distance-to-obstacle), sampled at the bubble's own edges
// (center +/- expansion). Pushes the bubble away from whichever side is
// closer to an obstacle. Returns zero once the bubble is fully outside the
// obstacle's influence region (distanceField saturates -> zero gradient),
// which is the same "discontinuity at the edge of influence" the real
// implementation has (see the TODO comments cited on the Mathematics page).
export function externalForce(bubble, obstacles, params) {
  const e = Math.max(bubble.expansion, params.tinyBubbleExpansion);
  const dxPlus = distanceField(bubble.x + e, bubble.y, obstacles, params);
  const dxMinus = distanceField(bubble.x - e, bubble.y, obstacles, params);
  const dyPlus = distanceField(bubble.x, bubble.y + e, obstacles, params);
  const dyMinus = distanceField(bubble.x, bubble.y - e, obstacles, params);
  const fx = (-params.externalForceGain * (dxMinus - dxPlus)) / (2 * e);
  const fy = (-params.externalForceGain * (dyMinus - dyPlus)) / (2 * e);
  return { x: fx, y: fy };
}

// Mirrors EBandPlanner::suppressTangentialForces(): removes the component of
// the force that points along the band's own direction (vector rejection),
// so bubbles only move perpendicular to the path - sliding along the path
// doesn't change its shape, so that component is discarded.
export function suppressTangential(i, band, force, params) {
  if (i <= 0 || i >= band.length - 1) return force;
  const tangent = vsub(band[i + 1], band[i - 1]);
  const dd = vdot(tangent, tangent);
  if (dd <= params.tinyBubbleDistance * params.tinyBubbleDistance) return force;
  const fd = vdot(force, tangent);
  return vsub(force, vscale(tangent, fd / dd));
}

export function forcesAt(i, band, obstacles, params) {
  const internal = internalForce(i, band, params);
  const external = externalForce(band[i], obstacles, params);
  const total = vadd(internal, external);
  const suppressed = suppressTangential(i, band, total, params);
  return { internal, external, total, suppressed };
}

// --- optimization step ------------------------------------------------

// Mirrors EBandPlanner::moveApproximateEquilibrium(): a bounded bisection
// search that keeps halving the step whenever it detects the force flipped
// sign (overshot an equilibrium point) by more than
// equilibriumRelativeOvershoot, stopping after maxRecursionDepth halvings.
function moveApproximateEquilibrium(bubble, i, band, obstacles, params, force, step, depth) {
  const movedPos = vadd(bubble, step);
  const expansion = distanceField(movedPos.x, movedPos.y, obstacles, params);
  if (expansion <= params.tinyBubbleExpansion) return null; // reject: ran into an obstacle

  const candidate = { x: movedPos.x, y: movedPos.y, expansion };
  const trialBand = band.slice();
  trialBand[i] = candidate;
  const newForce = forcesAt(i, trialBand, obstacles, params).suppressed;

  if (depth >= params.maxRecursionDepth) return candidate;

  const dot = vdot(newForce, force);
  const absNew = vlen(newForce);
  const absOld = vlen(force);

  if (dot < 0) {
    if (absNew > params.equilibriumRelativeOvershoot * absOld && absNew > params.significantForce) {
      return (
        moveApproximateEquilibrium(candidate, i, band, obstacles, params, newForce, vscale(step, -0.5), depth + 1) ??
        candidate
      );
    }
    return candidate; // converged
  }
  return (
    moveApproximateEquilibrium(candidate, i, band, obstacles, params, newForce, vscale(step, 0.5), depth + 1) ??
    candidate
  );
}

// Mirrors EBandPlanner::applyForces(): moves one interior bubble along its
// (tangential-suppressed) force, with an adaptive step size equal to the
// bubble's own current expansion ("larger, more open bubbles may move
// further per step"). Rejects the move if it lands in collision or breaks
// connectivity to a neighbor that cannot be bridged.
function applyForceToBubble(i, band, obstacles, params) {
  const bubble = band[i];
  const { internal, external, suppressed } = forcesAt(i, band, obstacles, params);
  const step = vscale(suppressed, bubble.expansion);
  const proposed = vadd(bubble, step);
  const expansion = distanceField(proposed.x, proposed.y, obstacles, params);

  if (expansion <= params.tinyBubbleExpansion) {
    return { bubble, moved: false, internal, external, force: suppressed };
  }

  let candidate = { x: proposed.x, y: proposed.y, expansion };
  const newForce = forcesAt(i, [...band.slice(0, i), candidate, ...band.slice(i + 1)], obstacles, params).suppressed;
  const dot = vdot(newForce, suppressed);
  if (dot < 0) {
    const absNew = vlen(newForce);
    const absOld = vlen(suppressed);
    if (absNew > params.equilibriumRelativeOvershoot * absOld && absNew > params.significantForce) {
      const refined = moveApproximateEquilibrium(
        bubble,
        i,
        band,
        obstacles,
        params,
        suppressed,
        vscale(step, 0.5),
        0
      );
      if (refined) candidate = refined;
    }
  }

  // connectivity check against neighbors (accept if still connected, or a
  // gap can still be bridged; otherwise discard the move for this bubble).
  const left = band[i - 1];
  const right = band[i + 1];
  const leftOk = !left || checkOverlap(left, candidate, params) || fillGap(left, candidate, obstacles, params, 0).ok;
  const rightOk =
    !right || checkOverlap(candidate, right, params) || fillGap(candidate, right, obstacles, params, 0).ok;
  if (!leftOk || !rightOk) {
    return { bubble, moved: false, internal, external, force: suppressed };
  }

  return { bubble: candidate, moved: true, internal, external, force: suppressed };
}

// Mirrors EBandPlanner::modifyBandArtificialForce(): one forward sweep then
// one backward sweep across all interior bubbles.
export function sweepOnce(band, obstacles, params) {
  let working = band.slice();
  const details = new Array(working.length).fill(null);
  for (let i = 1; i < working.length - 1; i++) {
    const result = applyForceToBubble(i, working, obstacles, params);
    working[i] = result.bubble;
    details[i] = result;
  }
  for (let i = working.length - 2; i >= 1; i--) {
    const result = applyForceToBubble(i, working, obstacles, params);
    working[i] = result.bubble;
    details[i] = result;
  }
  return { band: working, details };
}

// Mirrors EBandPlanner::optimizeBand(): refine (close gaps opened by
// obstacle motion), then repeat sweepOnce() numIterations times, refining
// after each sweep. Returns the full per-iteration history so callers (e.g.
// the Optimization Animation demo) can scrub through iterations.
export function optimize(initialBand, obstacles, params, iterations = params.numIterations) {
  const history = [{ band: initialBand.slice(), broken: false, details: null }];
  let current = initialBand;
  for (let iter = 0; iter < iterations; iter++) {
    const { band: refined, broken } = refineBand(current, obstacles, params);
    if (broken) {
      history.push({ band: refined, broken: true, details: null });
      break;
    }
    const { band: swept, details } = sweepOnce(refined, obstacles, params);
    const { band: reRefined, broken: brokenAfter } = refineBand(swept, obstacles, params);
    current = reRefined;
    history.push({ band: current.slice(), broken: brokenAfter, details });
    if (brokenAfter) break;
  }
  return history;
}

export function pathLength(band) {
  let len = 0;
  for (let i = 1; i < band.length; i++) len += vlen(vsub(band[i], band[i - 1]));
  return len;
}
