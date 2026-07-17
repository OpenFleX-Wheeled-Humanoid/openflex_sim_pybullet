#!/usr/bin/env python3
from __future__ import annotations

import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import imageio.v2 as imageio
import numpy as np
import pybullet as p

from openflex_sim_pybullet.arm_ik import ArmIKSolver
from openflex_sim_pybullet.sim import (
    HOME_POSE,
    apply_pose,
    connect,
    disconnect,
    load_robot,
    setup_world,
)
from openflex_sim_pybullet.swerve_control import SwerveDriveController
from openflex_sim_pybullet.swerve_kinematics import ChassisSpeeds


OUTPUT_DIR = Path(__file__).resolve().parent / "assets"
WIDTH = 360
HEIGHT = 270
FPS = 10


def camera(yaw: float = 90.0, pitch: float = -20.0, distance: float = 3.0):
    view = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[0.05, 0.0, 0.95],
        distance=distance,
        yaw=yaw,
        pitch=pitch,
        roll=0,
        upAxisIndex=2,
    )
    projection = p.computeProjectionMatrixFOV(
        fov=45,
        aspect=WIDTH / HEIGHT,
        nearVal=0.05,
        farVal=10.0,
    )
    return view, projection


def frame(view, projection) -> np.ndarray:
    _, _, rgba, _, _ = p.getCameraImage(
        WIDTH,
        HEIGHT,
        view,
        projection,
        renderer=p.ER_TINY_RENDERER,
    )
    return np.asarray(rgba, dtype=np.uint8).reshape(HEIGHT, WIDTH, 4)[:, :, :3]


def save(name: str, frames: list[np.ndarray]) -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    path = OUTPUT_DIR / name
    imageio.mimsave(path, frames, fps=FPS, loop=0)
    print(f"Wrote {path}")


def record_01_joint_control() -> None:
    connect(gui=False)
    try:
        setup_world()
        robot_id = load_robot(fixed_base=True)
        frames = []
        for index in range(32):
            t = index / FPS
            pose = dict(HOME_POSE)
            pose.update(
                {
                    "openarmx_left_joint1": 0.25 + 0.45 * math.sin(t),
                    "openarmx_right_joint1": -0.25 - 0.45 * math.sin(t),
                    "openarmx_head_yaw_joint": 0.40 * math.sin(t * 0.8),
                    "openarmx_head_pitch_joint": 0.10 + 0.12 * math.sin(t * 1.1),
                    "lift_joint": 0.12 + 0.10 * (0.5 + 0.5 * math.sin(t * 0.7)),
                }
            )
            apply_pose(robot_id, pose, reset_state=True)
            for _ in range(8):
                p.stepSimulation()
            frames.append(frame(*camera(yaw=95, distance=3.0)))
        save("01_joint_control.gif", frames)
    finally:
        disconnect()


def record_02_cartesian_control() -> None:
    connect(gui=False)
    try:
        setup_world()
        robot_id = load_robot(fixed_base=True)
        solvers = {
            "left": ArmIKSolver(robot_id, "left"),
            "right": ArmIKSolver(robot_id, "right"),
        }
        chassis = SwerveDriveController(robot_id)
        starts = {
            arm: solvers[arm].current_tcp_pose()[0]
            for arm in ("left", "right")
        }
        markers = {}
        for arm, rgba in (
            ("left", [0.1, 0.45, 1.0, 0.8]),
            ("right", [1.0, 0.25, 0.1, 0.8]),
        ):
            visual = p.createVisualShape(p.GEOM_SPHERE, radius=0.025, rgbaColor=rgba)
            markers[arm] = p.createMultiBody(
                baseMass=0.0,
                baseCollisionShapeIndex=-1,
                baseVisualShapeIndex=visual,
                basePosition=starts[arm],
            )

        frames = []
        for index in range(40):
            t = index / FPS
            left_target = [
                starts["left"][0] + 0.08 * math.sin(t * 1.1),
                starts["left"][1] + 0.08 * math.sin(t * 0.8),
                starts["left"][2] + 0.06 * math.sin(t * 1.0),
            ]
            right_target = [
                starts["right"][0] + 0.08 * math.sin(t * 1.0),
                starts["right"][1] - 0.08 * math.sin(t * 0.9),
                starts["right"][2] + 0.06 * math.sin(t * 1.2),
            ]
            solvers["left"].command(left_target, reset_state=True)
            solvers["right"].command(right_target, reset_state=True)
            p.resetBasePositionAndOrientation(markers["left"], left_target, [0, 0, 0, 1])
            p.resetBasePositionAndOrientation(markers["right"], right_target, [0, 0, 0, 1])

            pose = {
                "openarmx_head_yaw_joint": 0.35 * math.sin(t * 0.9),
                "openarmx_head_pitch_joint": 0.12 + 0.10 * math.sin(t * 1.1),
                "lift_joint": 0.12 + 0.08 * (0.5 + 0.5 * math.sin(t * 0.7)),
            }
            apply_pose(robot_id, pose, force_scale=1.3, reset_state=True)
            speeds = ChassisSpeeds(
                vx=0.20 * math.sin(t * 0.7),
                vy=0.18 * math.sin(t * 1.1),
                omega=0.45 * math.sin(t * 0.5),
            )
            for _ in range(8):
                chassis.step(speeds, 1.0 / 240.0)
                p.stepSimulation()
            frames.append(frame(*camera(yaw=92, distance=2.9)))
        save("02_cartesian_control.gif", frames)
    finally:
        disconnect()


def main() -> None:
    record_01_joint_control()
    record_02_cartesian_control()


if __name__ == "__main__":
    main()
