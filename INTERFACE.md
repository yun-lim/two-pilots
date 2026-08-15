# two-pilots contract

One onboard robot. Claude Code owns the brain. Codex owns the body.

## State (body -> brain)

JSON-serializable dict:

- `x`, `y`: float, meters
- `heading`: float, radians, 0 = +x
- `goal_x`, `goal_y`: float, meters
- `lidar`: 16 floats, meters, equally spaced from -pi to +pi relative to heading. Max range 8.0. A reading of 8.0 means clear.

## Action (brain -> body)

- `steer`: float in [-1, 1], left to right
- `throttle`: float in [0, 1], forward only

## Brain API

`brain/policy.py` must expose:

```python
def act(state: dict) -> dict:
    """Return {"steer": float, "throttle": float}."""
```

Pure Python 3.11+. No network. No third-party packages.

## Body API

`body/sim.py` must expose:

```python
def run(steps: int = 200, seed: int = 7) -> dict:
    """
    Closed loop. Import act from brain.policy.
    Returns {
      "path": [[x, y], ...],
      "goal": [gx, gy],
      "obstacles": [[x, y, r], ...],
      "reached": bool
    }
    """
```

`body/render.py` must expose:

```python
def to_svg(result: dict, path: str) -> None:
    """Write an SVG of path, obstacles, and goal."""
```

`python main.py` writes `out/path.svg`.

## World

20m x 20m. Start near (2, 2). Goal near (17, 17). A few circular obstacles.
dt = 0.1s. Unicycle:

- heading += steer * 1.8 * dt
- x += cos(heading) * throttle * 1.2 * dt
- y += sin(heading) * throttle * 1.2 * dt

Hit a wall or obstacle: stay put that step.

No fake benchmarks. No invented accuracy numbers.
