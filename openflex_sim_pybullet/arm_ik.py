from __future__ import annotations

import math
from collections.abc import Sequence

import pybullet as p

from .sim import apply_pose


ARM_JOINT_NAMES = {
    "left": tuple(f"openarmx_left_joint{i}" for i in range(1, 8)),
    "right": tuple(f"openarmx_right_joint{i}" for i in range(1, 8)),
}

TCP_LINK_NAMES = {
    "left": "openarmx_left_hand_tcp",
    "right": "openarmx_right_hand_tcp",
}


def link_index_by_name(robot_id: int, link_name: str) -> int:
    for joint_index in range(p.getNumJoints(robot_id)):
        child_name = p.getJointInfo(robot_id, joint_index)[12].decode("utf-8")
        if child_name == link_name:
            return joint_index
    raise KeyError(f"Link not found: {link_name}")


class ArmIKSolver:
    """PyBullet inverse kinematics helper for one OpenFlex arm."""

    def __init__(
        self,
        robot_id: int,
        arm: str,
        max_iterations: int = 80,
        residual_threshold: float = 1e-4,
    ) -> None:
        if arm not in ARM_JOINT_NAMES:
            raise ValueError(f"arm must be one of {sorted(ARM_JOINT_NAMES)}")

        self.robot_id = robot_id
        self.arm = arm
        self.arm_joint_names = ARM_JOINT_NAMES[arm]
        self.tcp_link_name = TCP_LINK_NAMES[arm]
        self.tcp_link_index = link_index_by_name(robot_id, self.tcp_link_name)
        self.max_iterations = max_iterations
        self.residual_threshold = residual_threshold
        self._last_target_position: tuple[float, ...] | None = None
        self._last_target_orientation: tuple[float, ...] | None = None
        self._last_pose: dict[str, float] | None = None

        self._dof_joint_indices: list[int] = []
        self._dof_joint_names: list[str] = []
        self._lower_limits: list[float] = []
        self._upper_limits: list[float] = []
        self._joint_ranges: list[float] = []
        self._read_dof_metadata()

    def current_tcp_pose(self) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
        state = p.getLinkState(
            self.robot_id,
            self.tcp_link_index,
            computeForwardKinematics=True,
        )
        position = tuple(float(value) for value in state[4])
        orientation = tuple(float(value) for value in state[5])
        return position, orientation

    def current_tcp_rpy(self) -> tuple[float, float, float]:
        _, orientation = self.current_tcp_pose()
        rpy = p.getEulerFromQuaternion(orientation)
        return tuple(float(value) for value in rpy)

    def clear_cache(self) -> None:
        self._last_target_position = None
        self._last_target_orientation = None
        self._last_pose = None

    def solve(
        self,
        target_position: Sequence[float],
        target_orientation: Sequence[float] | None = None,
        reuse_tolerance: float = 1e-5,
    ) -> dict[str, float]:
        target_position_tuple = tuple(float(value) for value in target_position)
        target_orientation_tuple = (
            tuple(float(value) for value in target_orientation)
            if target_orientation is not None
            else None
        )
        if (
            self._last_pose is not None
            and self._is_same_target(
                target_position_tuple,
                target_orientation_tuple,
                reuse_tolerance,
            )
        ):
            return dict(self._last_pose)

        rest_poses = [
            float(p.getJointState(self.robot_id, joint_index)[0])
            for joint_index in self._dof_joint_indices
        ]
        if self._last_pose is not None:
            for index, joint_name in enumerate(self._dof_joint_names):
                if joint_name in self._last_pose:
                    rest_poses[index] = self._last_pose[joint_name]

        kwargs = {
            "lowerLimits": self._lower_limits,
            "upperLimits": self._upper_limits,
            "jointRanges": self._joint_ranges,
            "restPoses": rest_poses,
            "maxNumIterations": self.max_iterations,
            "residualThreshold": self.residual_threshold,
        }

        if target_orientation is None:
            solution = p.calculateInverseKinematics(
                self.robot_id,
                self.tcp_link_index,
                targetPosition=list(target_position_tuple),
                **kwargs,
            )
        else:
            solution = p.calculateInverseKinematics(
                self.robot_id,
                self.tcp_link_index,
                targetPosition=list(target_position_tuple),
                targetOrientation=list(target_orientation_tuple),
                **kwargs,
            )

        full_solution = dict(zip(self._dof_joint_names, solution))
        pose = {
            name: float(full_solution[name])
            for name in self.arm_joint_names
            if name in full_solution
        }
        self._last_target_position = target_position_tuple
        self._last_target_orientation = target_orientation_tuple
        self._last_pose = dict(pose)
        return pose

    def command(
        self,
        target_position: Sequence[float],
        target_orientation: Sequence[float] | None = None,
        force_scale: float = 1.5,
        position_gain: float = 0.5,
        velocity_gain: float = 0.9,
        max_velocity_scale: float = 1.6,
        reset_state: bool = False,
    ) -> dict[str, float]:
        pose = self.solve(target_position, target_orientation)
        apply_pose(
            self.robot_id,
            pose,
            force_scale=force_scale,
            position_gain=position_gain,
            velocity_gain=velocity_gain,
            max_velocity_scale=max_velocity_scale,
            reset_state=reset_state,
        )
        return pose

    def _is_same_target(
        self,
        target_position: tuple[float, ...],
        target_orientation: tuple[float, ...] | None,
        tolerance: float,
    ) -> bool:
        if self._last_target_position is None:
            return False
        if len(target_position) != len(self._last_target_position):
            return False
        if any(
            abs(current - previous) > tolerance
            for current, previous in zip(target_position, self._last_target_position)
        ):
            return False
        if target_orientation is None or self._last_target_orientation is None:
            return target_orientation is self._last_target_orientation
        if len(target_orientation) != len(self._last_target_orientation):
            return False
        return all(
            abs(current - previous) <= tolerance
            for current, previous in zip(target_orientation, self._last_target_orientation)
        )

    def _read_dof_metadata(self) -> None:
        for joint_index in range(p.getNumJoints(self.robot_id)):
            raw = p.getJointInfo(self.robot_id, joint_index)
            if raw[2] == p.JOINT_FIXED:
                continue

            lower = float(raw[8])
            upper = float(raw[9])
            if lower >= upper:
                lower, upper = -math.pi, math.pi

            self._dof_joint_indices.append(joint_index)
            self._dof_joint_names.append(raw[1].decode("utf-8"))
            self._lower_limits.append(lower)
            self._upper_limits.append(upper)
            self._joint_ranges.append(upper - lower)
