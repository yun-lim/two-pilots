"""SVG rendering for simulation results."""

from __future__ import annotations

import html
import os


def to_svg(result: dict, path: str) -> None:
    """Write an SVG of the robot path, obstacles, and goal."""
    scale = 30.0
    margin = 20.0
    size = 20.0 * scale

    def point(x: float, y: float) -> tuple[float, float]:
        return margin + x * scale, margin + (20.0 - y) * scale

    path_points = " ".join(
        f"{point(float(x), float(y))[0]:.2f},{point(float(x), float(y))[1]:.2f}"
        for x, y in result["path"]
    )
    elements = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{size + 2 * margin:.0f}" '
        f'height="{size + 2 * margin:.0f}" viewBox="0 0 {size + 2 * margin:.0f} {size + 2 * margin:.0f}">',
        '<rect width="100%" height="100%" fill="#f8fafc"/>',
        f'<rect x="{margin}" y="{margin}" width="{size}" height="{size}" '
        'fill="white" stroke="#334155" stroke-width="3"/>',
    ]
    for x, y, radius in result["obstacles"]:
        cx, cy = point(float(x), float(y))
        elements.append(
            f'<circle cx="{cx:.2f}" cy="{cy:.2f}" r="{float(radius) * scale:.2f}" '
            'fill="#64748b" stroke="#334155" stroke-width="2"/>'
        )
    if path_points:
        elements.append(
            f'<polyline points="{html.escape(path_points, quote=True)}" fill="none" '
            'stroke="#2563eb" stroke-width="4" stroke-linecap="round" stroke-linejoin="round"/>'
        )
        start_x, start_y = point(*map(float, result["path"][0]))
        elements.append(
            f'<circle cx="{start_x:.2f}" cy="{start_y:.2f}" r="6" fill="#2563eb"/>'
        )
    goal_x, goal_y = point(*map(float, result["goal"]))
    elements.append(
        f'<circle cx="{goal_x:.2f}" cy="{goal_y:.2f}" r="10" fill="#22c55e" '
        'stroke="#166534" stroke-width="3"/>'
    )
    elements.append("</svg>")

    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(path, "w", encoding="utf-8") as svg_file:
        svg_file.write("\n".join(elements) + "\n")
