from __future__ import annotations

import argparse
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
import pybullet as p

from .paths import ASSETS_DIR
from .sim import (
    CAMERA_PRESETS,
    connect,
    get_joint_infos,
    load_robot,
    run_viewer,
    setup_world,
    step_demo,
)


def viewer_main() -> None:
    parser = argparse.ArgumentParser(description="OpenFlex PyBullet viewer")
    parser.add_argument("--check", action="store_true", help="只校验 URDF 可加载，不打开 GUI")
    parser.add_argument("--floating-base", action="store_true", help="使用非固定底座")
    parser.add_argument("--collisions", action="store_true", help="加载简化 box collision 模型")
    parser.add_argument("--head-view", action="store_true", help="使用头颈近景相机")
    args = parser.parse_args()

    if args.check:
        connect(gui=False)
        setup_world()
        robot_id = load_robot(
            fixed_base=not args.floating_base,
            enable_collisions=args.collisions,
        )
        print(f"OK: loaded OpenFlex PyBullet model, joints={p.getNumJoints(robot_id)}")
        p.disconnect()
        return

    camera = "head" if args.head_view else "full"
    run_viewer(
        fixed_base=not args.floating_base,
        enable_collisions=args.collisions,
        camera=camera,
    )


def check_main() -> None:
    connect(gui=False)
    setup_world()
    robot_id = load_robot(fixed_base=True)
    for i in range(240):
        step_demo(robot_id, i / 240.0)

    joint_count = p.getNumJoints(robot_id)
    movable = [
        info.name
        for info in get_joint_infos(robot_id).values()
        if info.joint_type != p.JOINT_FIXED
    ]
    print("OK: PyBullet load and 240 simulation steps completed")
    print(f"joints={joint_count}, movable={len(movable)}")
    p.disconnect()


def render_frame(width: int, height: int, camera: str = "full") -> np.ndarray:
    preset = CAMERA_PRESETS[camera]
    view = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=preset["target"],
        distance=preset["distance"],
        yaw=preset["yaw"],
        pitch=preset["pitch"],
        roll=0,
        upAxisIndex=2,
    )
    projection = p.computeProjectionMatrixFOV(
        fov=45,
        aspect=width / height,
        nearVal=0.05,
        farVal=10.0,
    )
    _, _, rgba, _, _ = p.getCameraImage(
        width,
        height,
        view,
        projection,
        renderer=p.ER_TINY_RENDERER,
    )
    return np.asarray(rgba, dtype=np.uint8).reshape(height, width, 4)[:, :, :3]


def record_gif_main() -> None:
    parser = argparse.ArgumentParser(description="Record OpenFlex PyBullet preview GIF")
    parser.add_argument("--output", type=Path, default=ASSETS_DIR / "preview.gif")
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--fps", type=int, default=16)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--head-view", action="store_true", help="录制头颈近景 GIF")
    args = parser.parse_args()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    connect(gui=False)
    setup_world()
    robot_id = load_robot(fixed_base=True)

    frames = []
    sim_steps_per_frame = max(1, int(240 / args.fps))
    total_frames = int(args.seconds * args.fps)
    for frame_idx in range(total_frames):
        sim_time = frame_idx / args.fps
        for step in range(sim_steps_per_frame):
            step_demo(robot_id, sim_time + step / 240.0)
        camera = "head" if args.head_view else "full"
        frames.append(render_frame(args.width, args.height, camera=camera))

    imageio.mimsave(args.output, frames, fps=args.fps, loop=0)
    p.disconnect()
    print(f"Wrote {args.output}")
