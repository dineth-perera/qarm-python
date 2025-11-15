import math
from typing import Tuple
import numpy as np

def deg2rad(deg):
    """
    Convert degrees to radians.
    Formula: rad = deg * π / 180
    """
    return deg * np.pi / 180.0

def ik_2link_planar(
    target_x: float,
    target_y: float,
    link1_length: float = .353553,
    link2_length: float = .37,
) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    """
    Inverse kinematics for a 2-link planar arm (position only).

    Frame/conventions:
      - Base at (0,0), link-1 zero angle along +X, CCW positive (standard math).
      - Returns two solutions: (elbow-up, elbow-down).
      - Angles are returned in DEGREES: (shoulder_angle_deg, elbow_angle_deg).

    Args:
      target_x, target_y : desired end-effector position
      link1_length, link2_length : lengths of link 1 and link 2

    Returns:
      ((theta1_up_deg, theta2_up_deg), (theta1_down_deg, theta2_down_deg))
    """
    # Distance squared to target
    target_y=-(+0.14-target_y)
    r_sq = target_x * target_x + target_y * target_y

    # cos(theta2) via law of cosines
    cos_theta2 = (r_sq - link1_length**2 - link2_length**2) / (2.0 * link1_length * link2_length)
    cos_theta2 = max(-1.0, min(1.0, cos_theta2))  # clamp for numeric safety

    # Two possible sin(theta2) signs → elbow-up / elbow-down
    sin_theta2_abs = math.sqrt(max(0.0, 1.0 - cos_theta2 * cos_theta2))

    def solve_with_sign(elbow_sign: int):
        theta2 = math.atan2(elbow_sign * sin_theta2_abs, cos_theta2)
        theta1 = math.atan2(target_y, target_x) - math.atan2(
            link2_length * elbow_sign * sin_theta2_abs,
            link1_length + link2_length * cos_theta2
        )
        return -round(theta1-1.5707963267948966,2)-deg2rad(8.13), -round(theta2+1.5707963267948966,2)

    elbow_up     = solve_with_sign(+1)
    elbow_down   = solve_with_sign(-1)
    print(elbow_down)
    return elbow_down

# Example (same call as yours)
print(ik_2link_planar(.3, .3))
