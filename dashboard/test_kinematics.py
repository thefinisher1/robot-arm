"""
Unit tests for the kinematics module.

Run with:  pytest test_kinematics.py -v
"""

from __future__ import annotations

import math

import pytest

from kinematics import (
    ArmConfig,
    CartesianPose,
    JointLimit,
    JOINT_LIMITS,
    NUM_JOINTS,
    clamp_joint,
    clamp_joints,
    forward_kinematics,
    home_angles,
    inverse_kinematics,
    joints_within_limits,
)

# Default arm configuration used throughout the tests
CFG = ArmConfig()


# ---------------------------------------------------------------------------
# clamp_joint / clamp_joints
# ---------------------------------------------------------------------------
class TestClamping:
    def test_clamp_within_limits(self) -> None:
        assert clamp_joint(0, 90.0) == 90.0

    def test_clamp_below_min(self) -> None:
        assert clamp_joint(1, -10.0) == JOINT_LIMITS[1].min_angle  # 15

    def test_clamp_above_max(self) -> None:
        assert clamp_joint(2, 200.0) == JOINT_LIMITS[2].max_angle  # 170

    def test_clamp_joints_vector(self) -> None:
        raw = [-5.0, 999.0, 50.0, 90.0]
        clamped = clamp_joints(raw)
        assert clamped[0] == 0.0
        assert clamped[1] == 165.0
        assert clamped[2] == 50.0
        assert clamped[3] == 90.0

    def test_clamp_joints_wrong_length(self) -> None:
        with pytest.raises(ValueError):
            clamp_joints([0.0, 0.0])


# ---------------------------------------------------------------------------
# Home angles
# ---------------------------------------------------------------------------
class TestHome:
    def test_home_length(self) -> None:
        h = home_angles()
        assert len(h) == NUM_JOINTS

    def test_home_values(self) -> None:
        h = home_angles()
        assert h == [90.0, 123.0, 170.0, 96.0, 90.0, 90.0]


# ---------------------------------------------------------------------------
# Forward Kinematics
# ---------------------------------------------------------------------------
class TestForwardKinematics:
    def test_home_pose_is_finite(self) -> None:
        pose = forward_kinematics(home_angles(), CFG)
        assert math.isfinite(pose.x)
        assert math.isfinite(pose.y)
        assert math.isfinite(pose.z)
        assert math.isfinite(pose.phi)

    def test_base_at_zero_gives_positive_x(self) -> None:
        """When base = 0 deg the arm extends along +X."""
        joints = [0.0, 45.0, 30.0, 90.0]
        pose = forward_kinematics(joints, CFG)
        assert pose.x > 0
        assert abs(pose.y) < 0.1  # no Y component

    def test_base_at_90_gives_positive_y(self) -> None:
        """When base = 90 deg the arm extends along +Y."""
        joints = [90.0, 45.0, 30.0, 90.0]
        pose = forward_kinematics(joints, CFG)
        assert abs(pose.x) < 0.1  # no X component
        assert pose.y > 0

    def test_wrong_joint_count_raises(self) -> None:
        with pytest.raises(ValueError):
            forward_kinematics([0.0, 0.0], CFG)

    def test_phi_matches_formula(self) -> None:
        joints = [45.0, 60.0, 80.0, 100.0]
        pose = forward_kinematics(joints, CFG)
        expected_phi = 60.0 + 80.0 + 100.0 - 180.0  # 60 deg
        assert abs(pose.phi - expected_phi) < 0.01


# ---------------------------------------------------------------------------
# Inverse Kinematics
# ---------------------------------------------------------------------------
class TestInverseKinematics:
    def test_ik_fk_roundtrip_home(self) -> None:
        """IK(FK(home)) should return home angles (within tolerance)."""
        home = home_angles()
        pose = forward_kinematics(home, CFG)
        recovered = inverse_kinematics(pose, CFG, current_joints=home)
        for orig, rec in zip(home, recovered):
            assert abs(orig - rec) < 1.0, f"Mismatch: {orig} vs {rec}"

    def test_ik_fk_roundtrip_arbitrary(self) -> None:
        """Round-trip for a non-home configuration."""
        joints_in = [60.0, 50.0, 90.0, 70.0]
        pose = forward_kinematics(joints_in, CFG)
        recovered = inverse_kinematics(pose, CFG, current_joints=joints_in)
        for orig, rec in zip(joints_in, recovered):
            assert abs(orig - rec) < 1.0, f"Mismatch: {orig} vs {rec}"

    def test_ik_fk_roundtrip_multiple_poses(self) -> None:
        """Sweep several configurations and verify FK(IK(FK(q))) ≈ FK(q)."""
        test_poses = [
            [30.0, 40.0, 60.0, 50.0],
            [150.0, 80.0, 110.0, 120.0],
            [90.0, 90.0, 90.0, 90.0],
            [0.0, 45.0, 120.0, 90.0],
            [180.0, 60.0, 100.0, 45.0],
        ]
        for joints_in in test_poses:
            pose = forward_kinematics(joints_in, CFG)
            recovered = inverse_kinematics(pose, CFG, current_joints=joints_in)
            pose2 = forward_kinematics(recovered, CFG)
            assert abs(pose.x - pose2.x) < 1.0, f"X mismatch for {joints_in}"
            assert abs(pose.y - pose2.y) < 1.0, f"Y mismatch for {joints_in}"
            assert abs(pose.z - pose2.z) < 1.0, f"Z mismatch for {joints_in}"

    def test_unreachable_target_raises(self) -> None:
        """A point far outside the workspace should raise."""
        target = CartesianPose(x=9999.0, y=0.0, z=0.0, phi=0.0)
        with pytest.raises(ValueError, match="unreachable|limits"):
            inverse_kinematics(target, CFG)

    def test_base_angle_out_of_range_raises(self) -> None:
        """Negative X + negative Y → base angle < 0 → must raise."""
        target = CartesianPose(x=-100.0, y=-100.0, z=100.0, phi=0.0)
        with pytest.raises(ValueError):
            inverse_kinematics(target, CFG)

    def test_returned_joints_within_limits(self) -> None:
        """Every returned angle must lie inside the joint envelope."""
        joints_in = [90.0, 60.0, 100.0, 80.0]
        pose = forward_kinematics(joints_in, CFG)
        result = inverse_kinematics(pose, CFG, current_joints=joints_in)
        assert joints_within_limits(result)

    def test_ik_selects_nearest_solution(self) -> None:
        """When two solutions exist, the one closest to current should win."""
        joints_a = [90.0, 50.0, 80.0, 90.0]
        pose = forward_kinematics(joints_a, CFG)
        result = inverse_kinematics(pose, CFG, current_joints=joints_a)
        dist_a = sum((a - b) ** 2 for a, b in zip(result, joints_a))
        # Distance should be very small (we gave the exact current as hint)
        assert dist_a < 5.0


# ---------------------------------------------------------------------------
# Edge-case: joints_within_limits
# ---------------------------------------------------------------------------
class TestJointsWithinLimits:
    def test_home_is_valid(self) -> None:
        assert joints_within_limits(home_angles())

    def test_out_of_range_is_invalid(self) -> None:
        bad = [90.0, 200.0, 90.0, 90.0]
        assert not joints_within_limits(bad)

    def test_tolerance_applies(self) -> None:
        slightly_over = [0.0, 15.0, 10.0, 180.4]
        assert joints_within_limits(slightly_over, tolerance=0.5)
        assert not joints_within_limits(slightly_over, tolerance=0.0)
