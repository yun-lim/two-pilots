"""Reactive navigation policy for the two-pilots robot.

The policy is a stateless function of the current state dict: it blends a
goal-seeking steer with a lidar-driven repulsion term, and cuts throttle when
the forward cone is short. Pure Python 3.11+, no third-party packages.

Lidar convention (see INTERFACE.md): N readings in meters, equally spaced over
[-pi, +pi) relative to heading, so ray i points at ``-pi + i * 2*pi/N`` and the
middle ray points straight ahead. Negative angles are to the right, positive to
the left. A reading at max range means clear.
"""

from __future__ import annotations

import math

MAX_RANGE = 8.0

# Geometry of the sectors we reason about.
FRONT_CONE = math.radians(40.0)  # rays counted as "in front"
SIDE_CONE = math.radians(110.0)  # rays counted when comparing left vs right
INFLUENCE = 2.6  # meters; obstacles farther than this are ignored

# Longitudinal control.
SLOW_DIST = 2.5  # start easing off the throttle below this front clearance
STOP_DIST = 0.55  # below this, stop and pivot in place
CRITICAL_DIST = 1.0  # below this, obstacle avoidance overrides the goal
GOAL_TAPER = 0.6  # start easing off within this distance of the goal
CREEP = 0.25  # slowest non-zero throttle, so we never stall short of the goal

# Steering gains.
GOAL_GAIN = 1.1
AVOID_GAIN = 1.4
TURN_DRAG = 0.55  # how much a hard steer eats into throttle

EPS = 1e-9


def act(state: dict) -> dict:
    """Return {"steer": float, "throttle": float} for the given state."""
    rays = _rays(state)
    bearing = _goal_bearing(state)
    goal_dist = _goal_distance(state)

    front = _min_clearance(rays, FRONT_CONE)
    left_open = _openness(rays, 0.0, SIDE_CONE)
    right_open = _openness(rays, -SIDE_CONE, 0.0)

    # Goal term: full lock when the goal sits 90 degrees or more off the nose.
    goal_steer = _clamp(bearing / (math.pi / 2.0), -1.0, 1.0)

    # Repulsion term: weighted mean of "push away from this ray", scaled by how
    # urgent the nearest relevant obstacle is. Both live in [-1, 1].
    push, urgency = _repulsion(rays)

    steer = GOAL_GAIN * goal_steer * (1.0 - 0.7 * urgency) + AVOID_GAIN * push

    if front < CRITICAL_DIST:
        # Something is close ahead: commit to the more open side. Ties break
        # toward the goal so we do not dither between two equal gaps.
        if abs(left_open - right_open) < 0.05:
            side = 1.0 if bearing >= 0.0 else -1.0
        else:
            side = 1.0 if left_open > right_open else -1.0
        blend = _clamp((CRITICAL_DIST - front) / max(CRITICAL_DIST, EPS), 0.0, 1.0)
        steer = (1.0 - blend) * steer + blend * side

    steer = _clamp(steer, -1.0, 1.0)

    # Throttle: proportional to forward clearance, then trimmed for hard turns.
    throttle = _clamp((front - STOP_DIST) / max(SLOW_DIST - STOP_DIST, EPS), 0.0, 1.0)
    throttle *= 1.0 - TURN_DRAG * abs(steer)

    if goal_dist < GOAL_TAPER:
        throttle = min(throttle, max(CREEP, goal_dist / GOAL_TAPER))

    if front < STOP_DIST:
        throttle = 0.0  # pivot in place; heading still turns with zero throttle

    return {"steer": float(steer), "throttle": float(_clamp(throttle, 0.0, 1.0))}


def _rays(state: dict) -> list[tuple[float, float]]:
    """Return [(angle_rad, distance_m), ...] with distances clamped and sane."""
    raw = state.get("lidar") or []
    n = len(raw)
    if n == 0:
        return []
    step = 2.0 * math.pi / n
    rays: list[tuple[float, float]] = []
    for i, value in enumerate(raw):
        try:
            d = float(value)
        except (TypeError, ValueError):
            d = MAX_RANGE
        if not math.isfinite(d) or d < 0.0:
            d = MAX_RANGE
        rays.append((_wrap(-math.pi + i * step), min(d, MAX_RANGE)))
    return rays


def _repulsion(rays: list[tuple[float, float]]) -> tuple[float, float]:
    """Weighted push away from near obstacles, plus how urgent they are.

    Rays behind the robot cannot be hit by driving forward, so only the forward
    hemisphere contributes, weighted by cos^2 so head-on rays dominate.
    """
    push_sum = 0.0
    weight_sum = 0.0
    urgency = 0.0
    for angle, dist in rays:
        if dist >= INFLUENCE:
            continue
        c = math.cos(angle)
        if c <= 0.0:
            continue
        strength = (INFLUENCE - dist) / INFLUENCE
        weight = c * c * strength
        # Obstacle on the left (angle > 0) pushes the steer right, and vice versa.
        push_sum += -_sign(angle) * weight
        weight_sum += weight
        urgency = max(urgency, strength * c)
    if weight_sum <= EPS:
        return 0.0, 0.0
    return push_sum / weight_sum, _clamp(urgency, 0.0, 1.0)


def _min_clearance(rays: list[tuple[float, float]], half_angle: float) -> float:
    """Shortest reading within +/- half_angle of straight ahead."""
    hits = [d for angle, d in rays if abs(angle) <= half_angle]
    return min(hits) if hits else MAX_RANGE


def _openness(rays: list[tuple[float, float]], lo: float, hi: float) -> float:
    """Mean normalized clearance over a sector, in [0, 1]."""
    hits = [d for angle, d in rays if lo <= angle <= hi]
    if not hits:
        return 1.0
    return sum(hits) / (len(hits) * MAX_RANGE)


def _goal_bearing(state: dict) -> float:
    """Angle to the goal relative to heading, in [-pi, pi]."""
    dx = _num(state.get("goal_x")) - _num(state.get("x"))
    dy = _num(state.get("goal_y")) - _num(state.get("y"))
    if abs(dx) < EPS and abs(dy) < EPS:
        return 0.0
    return _wrap(math.atan2(dy, dx) - _num(state.get("heading")))


def _goal_distance(state: dict) -> float:
    dx = _num(state.get("goal_x")) - _num(state.get("x"))
    dy = _num(state.get("goal_y")) - _num(state.get("y"))
    return math.hypot(dx, dy)


def _num(value: object) -> float:
    try:
        f = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return 0.0
    return f if math.isfinite(f) else 0.0


def _wrap(angle: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _sign(value: float) -> float:
    if value > 0.0:
        return 1.0
    if value < 0.0:
        return -1.0
    return 0.0


def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value
