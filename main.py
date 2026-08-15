"""Run the robot simulation and render its path."""

from body.render import to_svg
from body.sim import run


def main() -> None:
    to_svg(run(), "out/path.svg")


if __name__ == "__main__":
    main()
