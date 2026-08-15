"""Brain package for the two-pilots robot.

Exposes the reactive navigation policy defined in :mod:`brain.policy`.
"""

from brain.policy import act

__all__ = ["act"]
