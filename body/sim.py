"""Deterministic two-dimensional robot simulation."""

from __future__ import annotations

import math
import random

from brain.policy import act


WORLD_SIZE = 20.0
DT = 0.1
LIDAR_BEAMS = 16
LIDAR_RANGE = 8.0


def _clamp(value: object, low: float, high: float) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return low
    if not math.isfinite(number):
        return low
    return max(low, min(high, number))


def _ray_distance(
    x: float, y: float, angle: float, obstacles: list[list[float]]
) -> float:
    dx = math.cos(angle)
    dy = math.sin(angle)
    distances: list[float] = []

    if dx > 0.0:
        distances.append((WORLD_SIZE - x) / dx)
    elif dx < 0.0:
        distances.append(-x / dx)
    if dy > 0.0:
        distances.append((WORLD_SIZE - y) / dy)
    elif dy < 0.0:
        distances.append(-y / dy)

    for cx, cy, radius in obstacles:
        offset_x = x - cx
        offset_y = y - cy
        projection = offset_x * dx + offset_y * dy
        discriminant = projection * projection - (
            offset_x * offset_x + offset_y * offset_y - radius * radius
        )
        if discriminant >= 0.0:
            distance = -projection - math.sqrt(discriminant)
            if distance >= 0.0:
                distances.append(distance)

    return min(LIDAR_RANGE, min(distances, default=LIDAR_RANGE))


def _lidar(
    x: float, y: float, heading: float, obstacles: list[list[float]]
) -> list[float]:
    return [
        _ray_distance(
            x,
            y,
            heading - math.pi + beam * (2.0 * math.pi / (LIDAR_BEAMS - 1)),
            obstacles,
        )
        for beam in range(LIDAR_BEAMS)
    ]


def _blocked(x: float, y: float, obstacles: list[list[float]]) -> bool:
    if not (0.0 <= x <= WORLD_SIZE and 0.0 <= y <= WORLD_SIZE):
        return True
    return any(
        (x - cx) ** 2 + (y - cy) ** 2 <= radius**2
        for cx, cy, radius in obstacles
    )


def run(steps: int = 200, seed: int = 7) -> dict:
    """
    Run the closed-loop robot simulation.

    Return the visited path, goal, obstacles, and whether the goal was reached.
    """
    rng = random.Random(seed)
    x = 2.0 + rng.uniform(-0.2, 0.2)
    y = 2.0 + rng.uniform(-0.2, 0.2)
    heading = rng.uniform(-0.1, 0.1)
    goal_x = 17.0 + rng.uniform(-0.2, 0.2)
    goal_y = 17.0 + rng.uniform(-0.2, 0.2)
    obstacles = [
        [6.0 + rng.uniform(-0.3, 0.3), 5.5 + rng.uniform(-0.3, 0.3), 1.25],
        [10.0 + rng.uniform(-0.3, 0.3), 10.0 + rng.uniform(-0.3, 0.3), 1.55],
        [14.0 + rng.uniform(-0.3, 0.3), 13.5 + rng.uniform(-0.3, 0.3), 1.25],
    ]

    path = [[x, y]]
    reached = math.hypot(goal_x - x, goal_y - y) <= 0.5

    for _ in range(max(0, int(steps))):
        if reached:
            break
        state = {
            "x": x,
            "y": y,
            "heading": heading,
            "goal_x": goal_x,
            "goal_y": goal_y,
            "lidar": _lidar(x, y, heading, obstacles),
        }
        action = act(state)
        if not isinstance(action, dict):
            action = {}
        steer = _clamp(action.get("steer", 0.0), -1.0, 1.0)
        throttle = _clamp(action.get("throttle", 0.0), 0.0, 1.0)

        heading = (heading + steer * 1.8 * DT + math.pi) % (2.0 * math.pi) - math.pi
        next_x = x + math.cos(heading) * throttle * 1.2 * DT
        next_y = y + math.sin(heading) * throttle * 1.2 * DT
        if not _blocked(next_x, next_y, obstacles):
            x, y = next_x, next_y
        path.append([x, y])
        reached = math.hypot(goal_x - x, goal_y - y) <= 0.5

    return {
        "path": path,
        "goal": [goal_x, goal_y],
        "obstacles": obstacles,
        "reached": reached,
    }
