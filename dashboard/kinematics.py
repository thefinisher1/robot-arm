"""
Kinematics module for 4-DOF articulated robotic arm.

Implements forward and inverse kinematics using the planar kinematic model:
    phi = t1 + t2 + t3 - 180 deg
    r   = L1*cos(t1) + L2*cos(t1+t2) + L3*cos(phi)
    z   = L0 + L1*sin(t1) + L2*sin(t1+t2) + L3*sin(phi)
    x   = r*cos(t0)
    y   = r*sin(t0)

All angles are in degrees.  Distances are in millimetres.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional


# ---------------------------------------------------------------------------
# Joint configuration (must match firmware config.h exactly)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class JointLimit:
    """Mechanical joint angle limits and home position (degrees)."""

    name: str
    min_angle: float
    max_angle: float
    home_angle: float


JOINT_LIMITS: List[JointLimit] = [
    JointLimit("Base", 0.0, 180.0, 90.0),
    JointLimit("Shoulder", 15.0, 165.0, 123.0),
    JointLimit("Elbow", 10.0, 170.0, 170.0),
    JointLimit("Wrist", 0.0, 180.0, 96.0),
    JointLimit("Palm", 0.0, 180.0, 90.0),
    JointLimit("Gripper", 0.0, 180.0, 90.0),
]

NUM_JOINTS: int = 6
NUM_ARM_JOINTS: int = 4


# ---------------------------------------------------------------------------
# Arm physical dimensions
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ArmConfig:
    """Physical link lengths of the arm in millimetres.

    Change these constants to match your hardware:
      L0 – base pedestal height (shoulder pivot above ground)
      L1 – shoulder-to-elbow link
      L2 – elbow-to-wrist link
      L3 – wrist-to-end-effector link
    """

    L0: float = 70.0
    L1: float = 105.0
    L2: float = 100.0
    L3: float = 70.0


# ---------------------------------------------------------------------------
# Data containers
# ---------------------------------------------------------------------------
@dataclass
class CartesianPose:
    """End-effector position (mm) and wrist pitch orientation (degrees)."""

    x: float
    y: float
    z: float
    phi: float  # wrist orientation angle = t1 + t2 + t3 - 180


# ---------------------------------------------------------------------------
# Utility helpers
# ---------------------------------------------------------------------------
def clamp_joint(index: int, angle: float) -> float:
    """Clamp a single joint angle to its mechanical limits."""
    lim = JOINT_LIMITS[index]
    return max(lim.min_angle, min(lim.max_angle, angle))


def clamp_joints(angles: List[float]) -> List[float]:
    """Clamp joint angles to their mechanical limits."""
    if len(angles) not in (NUM_ARM_JOINTS, NUM_JOINTS):
        raise ValueError(f"Expected {NUM_ARM_JOINTS} or {NUM_JOINTS} angles, got {len(angles)}")
    return [clamp_joint(i, a) for i, a in enumerate(angles)]


def home_angles() -> List[float]:
    """Return the default home angle for every joint."""
    return [j.home_angle for j in JOINT_LIMITS]


def joints_within_limits(angles: List[float], tolerance: float = 0.5) -> bool:
    """Return True if every joint angle is within limits (with tolerance)."""
    for i, a in enumerate(angles):
        if i >= len(JOINT_LIMITS):
            break
        lim = JOINT_LIMITS[i]
        if a < lim.min_angle - tolerance or a > lim.max_angle + tolerance:
            return False
    return True


# ---------------------------------------------------------------------------
# Forward Kinematics
# ---------------------------------------------------------------------------
def forward_kinematics(
    joints: List[float],
    config: ArmConfig = ArmConfig(),
) -> CartesianPose:
    """Compute the Cartesian end-effector pose from joint angles.

    Args:
        joints: ``[t0, t1, t2, t3]`` (or 6-joint vector) in degrees.
        config: Arm link lengths.

    Returns:
        A :class:`CartesianPose` with ``(x, y, z, phi)``.
    """
    if len(joints) not in (NUM_ARM_JOINTS, NUM_JOINTS):
        raise ValueError(f"Expected {NUM_ARM_JOINTS} or {NUM_JOINTS} joint angles, got {len(joints)}")

    t0 = math.radians(joints[0])
    t1 = math.radians(joints[1])
    t2 = math.radians(joints[2])
    t3 = math.radians(joints[3])

    # Wrist orientation angle
    phi_rad = t1 + t2 + t3 - math.pi  # phi = t1 + t2 + t3 - 180 deg

    # Radial distance in the arm plane
    r = (
        config.L1 * math.cos(t1)
        + config.L2 * math.cos(t1 + t2)
        + config.L3 * math.cos(phi_rad)
    )

    # Vertical height
    z = (
        config.L0
        + config.L1 * math.sin(t1)
        + config.L2 * math.sin(t1 + t2)
        + config.L3 * math.sin(phi_rad)
    )

    # Cartesian projection
    x = r * math.cos(t0)
    y = r * math.sin(t0)

    return CartesianPose(
        x=round(x, 3),
        y=round(y, 3),
        z=round(z, 3),
        phi=round(math.degrees(phi_rad), 3),
    )


# ---------------------------------------------------------------------------
# Inverse Kinematics  (analytic, 2-link reduction with specified wrist pitch)
# ---------------------------------------------------------------------------
def inverse_kinematics(
    target: CartesianPose,
    config: ArmConfig = ArmConfig(),
    current_joints: Optional[List[float]] = None,
) -> List[float]:
    """Compute joint angles for a desired Cartesian end-effector pose.

    The wrist pitch orientation ``target.phi`` must be supplied.  The solver
    decomposes the problem:

    1. ``t0 = atan2(y, x)`` — base yaw.
    2. Subtract the wrist-link contribution to reduce to a planar 2-link
       (shoulder + elbow) IK using the law of cosines.
    3. ``t3 = phi - t1 - t2 + 180`` — wrist angle from the orientation
       constraint.

    Both elbow-up and elbow-down configurations are evaluated; the solution
    nearest to *current_joints* (defaults to home) is returned.

    Args:
        target: Desired ``(x, y, z, phi)`` pose in mm / degrees.
        config: Arm link lengths.
        current_joints: Reference pose for nearest-solution selection.

    Returns:
        ``[t0, t1, t2, t3]`` in degrees, clamped to joint limits.

    Raises:
        ValueError: If the target is geometrically unreachable or all
            candidate solutions violate joint limits.
    """
    if current_joints is None:
        current_joints = home_angles()

    x, y, z = target.x, target.y, target.z
    phi_deg = target.phi
    phi_rad = math.radians(phi_deg)

    # ---- Step 1: base yaw candidates ----
    # Polar coordinates admit both forward reach (r > 0, t0 = atan2(y, x))
    # and backward reach (r < 0, t0 = atan2(y, x) ± 180°), which supports
    # configurations where the arm folds back over the pedestal.
    r_xy = math.hypot(x, y)
    lim0 = JOINT_LIMITS[0]
    base_candidates: List[tuple[float, float]] = []

    if r_xy < 1e-6:
        base_candidates.append((clamp_joint(0, current_joints[0]), 0.0))
    else:
        t0_fwd = math.degrees(math.atan2(y, x))
        t0_rev = t0_fwd + 180.0 if t0_fwd < 0.0 else t0_fwd - 180.0

        if lim0.min_angle - 0.5 <= t0_fwd <= lim0.max_angle + 0.5:
            base_candidates.append((clamp_joint(0, t0_fwd), r_xy))
        if lim0.min_angle - 0.5 <= t0_rev <= lim0.max_angle + 0.5:
            base_candidates.append((clamp_joint(0, t0_rev), -r_xy))

    if not base_candidates:
        raise ValueError(
            f"Target position ({x:.1f}, {y:.1f}) requires base angle outside limits "
            f"[{lim0.min_angle}, {lim0.max_angle}]"
        )

    # ---- Step 2: enumerate solutions across base & elbow branches ----
    solutions: List[List[float]] = []
    z_rel = z - config.L0  # height relative to shoulder pivot

    for t0_deg, r in base_candidates:
        # Remove wrist-link (L3) contribution using the desired orientation
        r_w = r - config.L3 * math.cos(phi_rad)
        z_w = z_rel - config.L3 * math.sin(phi_rad)

        d_sq = r_w * r_w + z_w * z_w
        d = math.sqrt(d_sq)
        if d < 1e-6:
            continue

        cos_t2 = (d_sq - config.L1 ** 2 - config.L2 ** 2) / (
            2.0 * config.L1 * config.L2
        )
        if abs(cos_t2) > 1.0 + 1e-9:
            continue
        cos_t2 = max(-1.0, min(1.0, cos_t2))

        for sign in (1.0, -1.0):
            sin_t2 = sign * math.sqrt(max(0.0, 1.0 - cos_t2 * cos_t2))
            t2_rad = math.atan2(sin_t2, cos_t2)

            gamma = math.atan2(z_w, r_w)
            beta = math.atan2(
                config.L2 * sin_t2, config.L1 + config.L2 * cos_t2
            )
            t1_rad = gamma - beta

            t1_deg = (math.degrees(t1_rad) + 180.0) % 360.0 - 180.0
            if t1_deg < JOINT_LIMITS[1].min_angle - 0.5:
                t1_deg += 360.0
            elif t1_deg > JOINT_LIMITS[1].max_angle + 0.5:
                t1_deg -= 360.0

            t2_deg = (math.degrees(t2_rad) + 180.0) % 360.0 - 180.0
            if t2_deg < JOINT_LIMITS[2].min_angle - 0.5:
                t2_deg += 360.0
            elif t2_deg > JOINT_LIMITS[2].max_angle + 0.5:
                t2_deg -= 360.0

            t3_deg = phi_deg - t1_deg - t2_deg + 180.0
            if t3_deg < JOINT_LIMITS[3].min_angle - 0.5:
                t3_deg += 360.0
            elif t3_deg > JOINT_LIMITS[3].max_angle + 0.5:
                t3_deg -= 360.0

            candidate = [t0_deg, t1_deg, t2_deg, t3_deg]
            if joints_within_limits(candidate, tolerance=0.5):
                solutions.append(clamp_joints(candidate))

    if not solutions:
        raise ValueError(
            f"No valid IK solution — target ({x:.1f}, {y:.1f}, {z:.1f}) mm, "
            f"phi={phi_deg:.1f}° is unreachable or violates joint limits"
        )

    # ---- Step 5: pick solution closest to current pose ----
    def _distance(sol: List[float]) -> float:
        return sum((a - b) ** 2 for a, b in zip(sol, current_joints))

    best = min(solutions, key=_distance)
    sol4 = [round(a, 2) for a in best]
    if len(current_joints) >= NUM_JOINTS:
        extra = [clamp_joint(i, current_joints[i]) for i in range(NUM_ARM_JOINTS, NUM_JOINTS)]
        return sol4 + [round(a, 2) for a in extra]
    return sol4
