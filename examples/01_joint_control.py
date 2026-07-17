#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import pybullet as p

from openflex_sim_pybullet.sim import (
    CONTROLLED_JOINTS,
    HOME_POSE,
    apply_pose,
    connect,
    get_joint_infos,
    load_robot,
    set_debug_camera,
    setup_world,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Control OpenFlex joints interactively with PyBullet GUI sliders."
    )
    parser.add_argument("--collisions", action="store_true", help="load the collision model")
    parser.add_argument("--head-view", action="store_true", help="use the head close-up camera")
    parser.add_argument(
        "--only-controlled",
        action="store_true",
        help="show sliders only for joints used by the built-in controller",
    )
    parser.add_argument(
        "--continuous-range",
        type=float,
        default=math.pi,
        help="slider absolute limit for continuous joints without URDF position limits",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=0.0,
        help="run duration; 0 means run until the GUI window is closed",
    )
    parser.add_argument(
        "--dynamic-servo",
        action="store_true",
        help="use PyBullet PD motors instead of the default no-bounce kinematic servo",
    )
    return parser.parse_args()


def slider_limits(info, continuous_range: float) -> tuple[float, float]:
    if info.lower < info.upper:
        return info.lower, info.upper
    return -continuous_range, continuous_range


def slider_initial_value(name: str, lower: float, upper: float) -> float:
    value = HOME_POSE.get(name, 0.0)
    return max(lower, min(upper, value))


def selectable_joint_names(robot_id: int, only_controlled: bool) -> list[str]:
    infos = get_joint_infos(robot_id)
    if only_controlled:
        return [name for name in CONTROLLED_JOINTS if name in infos]

    names: list[str] = []
    for info in infos.values():
        if info.joint_type in (p.JOINT_REVOLUTE, p.JOINT_PRISMATIC):
            names.append(info.name)
    return names


def main() -> None:
    args = parse_args()
    connect(gui=True)
    setup_world()
    robot_id = load_robot(fixed_base=True, enable_collisions=args.collisions)
    set_debug_camera("head" if args.head_view else "full")

    infos = get_joint_infos(robot_id)
    joint_names = selectable_joint_names(robot_id, args.only_controlled)
    slider_ids: dict[str, int] = {}

    for name in joint_names:
        info = infos[name]
        lower, upper = slider_limits(info, args.continuous_range)
        slider_ids[name] = p.addUserDebugParameter(
            name,
            lower,
            upper,
            slider_initial_value(name, lower, upper),
        )

    print(f"Created {len(slider_ids)} joint sliders.")
    print("Drag sliders in the PyBullet GUI parameter panel to command joints.")

    start = time.time()
    while p.isConnected():
        pose = {
            name: p.readUserDebugParameter(slider_id)
            for name, slider_id in slider_ids.items()
        }
        apply_pose(robot_id, pose, reset_state=not args.dynamic_servo)
        p.stepSimulation()
        time.sleep(1.0 / 240.0)

        if args.seconds > 0.0 and time.time() - start >= args.seconds:
            break


if __name__ == "__main__":
    main()
