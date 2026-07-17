from __future__ import annotations

import math

import pybullet as p

from .sim import get_joint_infos
from .swerve_kinematics import ChassisSpeeds, MODULE_NAMES, SwerveDriveKinematics


class SwerveDriveController:
    """Apply swerve IK commands to the PyBullet model."""

    def __init__(
        self,
        robot_id: int,
        kinematics: SwerveDriveKinematics | None = None,
        steering_force: float = 80.0,
        wheel_force: float = 45.0,
    ) -> None:
        self.robot_id = robot_id
        self.kinematics = kinematics or SwerveDriveKinematics()
        self.steering_force = steering_force
        self.wheel_force = wheel_force

    def current_steering_angles(self) -> dict[str, float]:
        infos = get_joint_infos(self.robot_id)
        return {
            name: float(p.getJointState(self.robot_id, infos[f"{name}_steering_joint"].index)[0])
            for name in MODULE_NAMES
        }

    def command_modules(self, speeds: ChassisSpeeds) -> None:
        infos = get_joint_infos(self.robot_id)
        commands = self.kinematics.to_joint_commands(
            speeds,
            current_angles=self.current_steering_angles(),
        )

        for joint_name, angle in commands.steering_positions.items():
            p.setJointMotorControl2(
                self.robot_id,
                infos[joint_name].index,
                p.POSITION_CONTROL,
                targetPosition=angle,
                force=self.steering_force,
                maxVelocity=6.0,
                positionGain=0.35,
                velocityGain=0.8,
            )

        for joint_name, velocity in commands.wheel_angular_velocities.items():
            p.setJointMotorControl2(
                self.robot_id,
                infos[joint_name].index,
                p.VELOCITY_CONTROL,
                targetVelocity=velocity,
                force=self.wheel_force,
            )

    def integrate_base_pose(self, speeds: ChassisSpeeds, dt: float) -> None:
        base_pos, base_orn = p.getBasePositionAndOrientation(self.robot_id)
        _, _, yaw = p.getEulerFromQuaternion(base_orn)

        dx_world = (speeds.vx * math.cos(yaw) - speeds.vy * math.sin(yaw)) * dt
        dy_world = (speeds.vx * math.sin(yaw) + speeds.vy * math.cos(yaw)) * dt
        yaw_next = yaw + speeds.omega * dt

        p.resetBasePositionAndOrientation(
            self.robot_id,
            [base_pos[0] + dx_world, base_pos[1] + dy_world, base_pos[2]],
            p.getQuaternionFromEuler([0.0, 0.0, yaw_next]),
        )

    def step(self, speeds: ChassisSpeeds, dt: float, integrate_base: bool = True) -> None:
        self.command_modules(speeds)
        if integrate_base:
            self.integrate_base_pose(speeds, dt)

    def stop(self) -> None:
        self.command_modules(ChassisSpeeds())
