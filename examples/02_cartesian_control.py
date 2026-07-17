#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import ttk

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import pybullet as p

from openflex_sim_pybullet.arm_ik import ArmIKSolver
from openflex_sim_pybullet.sim import (
    HOME_POSE,
    apply_pose,
    connect,
    get_joint_infos,
    load_robot,
    set_debug_camera,
    setup_world,
)
from openflex_sim_pybullet.swerve_control import SwerveDriveController
from openflex_sim_pybullet.swerve_kinematics import ChassisSpeeds


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Cartesian GUI for head, dual-arm IK, lift, and swerve chassis control."
    )
    parser.add_argument("--collisions", action="store_true", help="load the collision model")
    parser.add_argument("--seconds", type=float, default=0.0)
    parser.add_argument("--target-radius", type=float, default=0.30)
    parser.add_argument("--linear-speed", type=float, default=0.35, help="chassis m/s")
    parser.add_argument("--angular-speed", type=float, default=0.8, help="chassis rad/s")
    parser.add_argument(
        "--lang",
        choices=("en", "zh"),
        default="en",
        help="GUI language: en or zh",
    )
    parser.add_argument(
        "--orientation",
        action="store_true",
        help="enable roll/pitch/yaw IK targets at startup; kept for compatibility because this is now the default",
    )
    parser.add_argument(
        "--position-only",
        dest="orientation",
        action="store_false",
        help="disable roll/pitch/yaw IK targets at startup",
    )
    parser.set_defaults(orientation=True)
    parser.add_argument(
        "--check",
        action="store_true",
        help="run a short DIRECT-mode smoke test without opening GUI windows",
    )
    parser.add_argument(
        "--dynamic-servo",
        action="store_true",
        help="use PyBullet PD motors instead of the default no-bounce kinematic servo",
    )
    return parser.parse_args()


DANGLING_ARM_POSE = {
    **{f"openarmx_left_joint{i}": 0.0 for i in range(1, 8)},
    **{f"openarmx_right_joint{i}": 0.0 for i in range(1, 8)},
}

TEXT = {
    "en": {
        "title": "OpenFlex Unified Control",
        "switch_language": "中文界面",
        "head": "1. Head",
        "head_pitch": "Pitch",
        "head_yaw": "Yaw",
        "head_center": "Center",
        "arms": "2. Dual-arm Cartesian IK",
        "use_orientation": "Use roll/pitch/yaw orientation targets",
        "reset_both_arms": "Reset both arms",
        "left_arm": "Left arm",
        "right_arm": "Right arm",
        "target": "Target",
        "position": "Position",
        "orientation": "Orientation",
        "reset_arm": "Reset arm",
        "lift": "3. Lift",
        "lift_height": "Height",
        "lift_velocity": "Velocity",
        "chassis": "4. Chassis",
        "chassis_hint": "Hold buttons or use W/S/A/D, Q/E, Space",
        "forward": "Forward",
        "left": "Left",
        "stop": "Stop",
        "right": "Right",
        "back": "Back",
        "rotate_l": "Rotate L",
        "rotate_r": "Rotate R",
        "axis_roll": "Roll",
        "axis_pitch": "Pitch",
        "axis_yaw": "Yaw",
        "y_up": "Y ↑",
        "x_down": "← X",
        "x_up": "X →",
        "y_down": "Y ↓",
        "z_up": "Z ↑",
        "z_down": "Z ↓",
        "roll_ccw": "Roll ↺",
        "roll_cw": "Roll ↻",
        "pitch_down": "Pitch ↓",
        "pitch_up": "Pitch ↑",
        "yaw_left": "Yaw ←",
        "yaw_right": "Yaw →",
    },
    "zh": {
        "title": "OpenFlex 统一控制",
        "switch_language": "English UI",
        "head": "1. 头部",
        "head_pitch": "俯仰",
        "head_yaw": "偏航",
        "head_center": "回中",
        "arms": "2. 双臂笛卡尔 IK",
        "use_orientation": "启用 Roll/Pitch/Yaw 姿态目标",
        "reset_both_arms": "双臂复位",
        "left_arm": "左臂",
        "right_arm": "右臂",
        "target": "目标",
        "position": "位置",
        "orientation": "姿态",
        "reset_arm": "手臂复位",
        "lift": "3. 升降柱",
        "lift_height": "高度",
        "lift_velocity": "速度",
        "chassis": "4. 底盘",
        "chassis_hint": "按住按钮，或使用 W/S/A/D、Q/E、空格",
        "forward": "前进",
        "left": "左移",
        "stop": "停止",
        "right": "右移",
        "back": "后退",
        "rotate_l": "左转",
        "rotate_r": "右转",
        "axis_roll": "横滚",
        "axis_pitch": "俯仰",
        "axis_yaw": "偏航",
        "y_up": "Y ↑",
        "x_down": "← X",
        "x_up": "X →",
        "y_down": "Y ↓",
        "z_up": "Z ↑",
        "z_down": "Z ↓",
        "roll_ccw": "横滚 ↺",
        "roll_cw": "横滚 ↻",
        "pitch_down": "俯仰 ↓",
        "pitch_up": "俯仰 ↑",
        "yaw_left": "偏航 ←",
        "yaw_right": "偏航 →",
    },
}


def slider(
    parent: tk.Widget,
    label: str,
    variable: tk.DoubleVar,
    low: float,
    high: float,
    row: int,
    resolution: float = 0.01,
) -> ttk.Label:
    label_widget = ttk.Label(parent, text=label, width=11)
    label_widget.grid(row=row, column=0, sticky="w", padx=4, pady=2)
    scale = ttk.Scale(parent, variable=variable, from_=low, to=high, orient="horizontal", length=180)
    scale.grid(row=row, column=1, sticky="ew", padx=4, pady=2)
    spin = ttk.Spinbox(
        parent,
        textvariable=variable,
        from_=low,
        to=high,
        increment=resolution,
        width=8,
        format="%.3f",
    )
    spin.grid(row=row, column=2, sticky="ew", padx=4, pady=2)
    return label_widget


class UnifiedControlPanel:
    def __init__(
        self,
        robot_id: int,
        arm_solvers: dict[str, ArmIKSolver],
        target_radius: float,
        linear_speed: float,
        angular_speed: float,
        orientation_enabled: bool,
        language: str,
    ) -> None:
        self.robot_id = robot_id
        self.arm_solvers = arm_solvers
        self.target_radius = target_radius
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed
        self.language = language
        self.text = TEXT[language]
        self._translated_widgets: list[tuple[tk.Widget, str]] = []
        self.command = ChassisSpeeds()
        self.root = tk.Tk()
        self.root.title(self.text["title"])
        self.root.resizable(False, False)

        self.head_vars: dict[str, tk.DoubleVar] = {}
        self.lift_height = tk.DoubleVar(value=HOME_POSE["lift_joint"])
        self.lift_velocity = tk.DoubleVar(value=0.35)
        self.use_orientation = tk.BooleanVar(value=orientation_enabled)
        self.arm_vars: dict[str, dict[str, tk.DoubleVar]] = {}
        self.arm_readouts: dict[str, dict[str, tk.StringVar]] = {}
        self.arm_limits: dict[str, dict[str, tuple[float, float]]] = {}
        self._arm_repeat_job: str | None = None
        self._build()
        self._bind_keys()

    def arm_target(self, arm: str) -> tuple[list[float], list[float] | None]:
        values = self.arm_vars[arm]
        target_position = [
            values["x"].get(),
            values["y"].get(),
            values["z"].get(),
        ]
        if not self.use_orientation.get():
            return target_position, None
        target_orientation = p.getQuaternionFromEuler(
            [
                values["roll"].get(),
                values["pitch"].get(),
                values["yaw"].get(),
            ]
        )
        return target_position, list(target_orientation)

    def head_pose(self) -> dict[str, float]:
        return {
            "openarmx_head_pitch_joint": self.head_vars["pitch"].get(),
            "openarmx_head_yaw_joint": self.head_vars["yaw"].get(),
        }

    def update(self) -> bool:
        try:
            self.root.update_idletasks()
            self.root.update()
            return True
        except tk.TclError:
            return False

    def destroy(self) -> None:
        try:
            self.root.destroy()
        except tk.TclError:
            pass

    def set_chassis_command(self, command: ChassisSpeeds) -> None:
        self.command = command

    def stop_chassis(self) -> None:
        self.command = ChassisSpeeds()

    def _tr(self, key: str) -> str:
        return self.text[key]

    def _register_text(self, widget: tk.Widget, key: str) -> tk.Widget:
        self._translated_widgets.append((widget, key))
        widget.configure(text=self._tr(key))
        return widget

    def _toggle_language(self) -> None:
        self._set_language("zh" if self.language == "en" else "en")

    def _set_language(self, language: str) -> None:
        self.language = language
        self.text = TEXT[language]
        self.root.title(self._tr("title"))
        for widget, key in self._translated_widgets:
            widget.configure(text=self._tr(key))

    def _build(self) -> None:
        outer = ttk.Frame(self.root, padding=8)
        outer.grid(row=0, column=0, sticky="nsew")

        self._build_language_bar(outer, row=0)
        self._build_head(outer, row=1)
        self._build_arms(outer, row=2)
        self._build_lift(outer, row=3)
        self._build_chassis(outer, row=4)

    def _build_language_bar(self, parent: tk.Widget, row: int) -> None:
        frame = ttk.Frame(parent)
        frame.grid(row=row, column=0, sticky="ew", padx=4, pady=(0, 4))
        frame.columnconfigure(0, weight=1)
        button = ttk.Button(frame, command=self._toggle_language)
        self._register_text(button, "switch_language")
        button.grid(row=0, column=1, sticky="e")

    def _build_head(self, parent: tk.Widget, row: int) -> None:
        frame = self._register_text(ttk.LabelFrame(parent), "head")
        frame.grid(row=row, column=0, sticky="ew", padx=4, pady=4)
        frame.columnconfigure(1, weight=1)
        infos = get_joint_infos(self.robot_id)
        pitch = infos["openarmx_head_pitch_joint"]
        yaw = infos["openarmx_head_yaw_joint"]
        self.head_vars = {
            "pitch": tk.DoubleVar(value=HOME_POSE["openarmx_head_pitch_joint"]),
            "yaw": tk.DoubleVar(value=HOME_POSE["openarmx_head_yaw_joint"]),
        }
        self._register_text(slider(frame, self._tr("head_pitch"), self.head_vars["pitch"], pitch.lower, pitch.upper, 0), "head_pitch")
        self._register_text(slider(frame, self._tr("head_yaw"), self.head_vars["yaw"], yaw.lower, yaw.upper, 1), "head_yaw")
        button = ttk.Button(frame, command=self._center_head)
        self._register_text(button, "head_center")
        button.grid(
            row=2,
            column=0,
            columnspan=3,
            sticky="ew",
            padx=4,
            pady=4,
        )

    def _build_arms(self, parent: tk.Widget, row: int) -> None:
        frame = self._register_text(ttk.LabelFrame(parent), "arms")
        frame.grid(row=row, column=0, sticky="ew", padx=4, pady=4)
        check = ttk.Checkbutton(
            frame,
            variable=self.use_orientation,
        )
        self._register_text(check, "use_orientation")
        check.grid(row=0, column=0, sticky="w", padx=4, pady=4)
        button = ttk.Button(frame, command=self._reset_arms)
        self._register_text(button, "reset_both_arms")
        button.grid(
            row=0,
            column=1,
            sticky="e",
            padx=4,
            pady=4,
        )

        for column, arm in enumerate(("left", "right")):
            arm_frame = self._register_text(ttk.LabelFrame(frame), f"{arm}_arm")
            arm_frame.grid(row=1, column=column, sticky="nsew", padx=4, pady=4)
            arm_frame.columnconfigure(1, weight=1)
            self._build_arm_controls(arm_frame, arm)

    def _build_arm_controls(self, frame: tk.Widget, arm: str) -> None:
        position, orientation = self.arm_solvers[arm].current_tcp_pose()
        rpy = p.getEulerFromQuaternion(orientation)
        values = {
            "x": tk.DoubleVar(value=position[0]),
            "y": tk.DoubleVar(value=position[1]),
            "z": tk.DoubleVar(value=position[2]),
            "roll": tk.DoubleVar(value=rpy[0]),
            "pitch": tk.DoubleVar(value=rpy[1]),
            "yaw": tk.DoubleVar(value=rpy[2]),
        }
        self.arm_vars[arm] = values
        self.arm_limits[arm] = {
            "x": (position[0] - self.target_radius, position[0] + self.target_radius),
            "y": (position[1] - self.target_radius, position[1] + self.target_radius),
            "z": (max(0.2, position[2] - self.target_radius), position[2] + self.target_radius),
            "roll": (rpy[0] - math.pi, rpy[0] + math.pi),
            "pitch": (rpy[1] - math.pi, rpy[1] + math.pi),
            "yaw": (rpy[2] - math.pi, rpy[2] + math.pi),
        }
        self.arm_readouts[arm] = {
            key: tk.StringVar()
            for key in ("x", "y", "z", "roll", "pitch", "yaw")
        }

        target_frame = self._register_text(ttk.LabelFrame(frame), "target")
        target_frame.grid(row=0, column=0, sticky="ew", padx=4, pady=4)
        for column, key in enumerate(("x", "y", "z")):
            ttk.Label(target_frame, text=key.upper()).grid(row=0, column=column * 2, sticky="e", padx=(4, 1), pady=2)
            ttk.Label(target_frame, textvariable=self.arm_readouts[arm][key], width=8).grid(
                row=0,
                column=column * 2 + 1,
                sticky="w",
                padx=(1, 4),
                pady=2,
            )
        for column, key in enumerate(("roll", "pitch", "yaw")):
            label = ttk.Label(target_frame)
            self._register_text(label, f"axis_{key}")
            label.grid(row=1, column=column * 2, sticky="e", padx=(4, 1), pady=2)
            ttk.Label(target_frame, textvariable=self.arm_readouts[arm][key], width=8).grid(
                row=1,
                column=column * 2 + 1,
                sticky="w",
                padx=(1, 4),
                pady=2,
            )

        move_frame = self._register_text(ttk.LabelFrame(frame), "position")
        move_frame.grid(row=1, column=0, sticky="ew", padx=4, pady=4)
        self._nudge_button(move_frame, arm, "y_up", "y", 0.01, 0, 1)
        self._nudge_button(move_frame, arm, "x_down", "x", -0.01, 1, 0)
        self._nudge_button(move_frame, arm, "x_up", "x", 0.01, 1, 2)
        self._nudge_button(move_frame, arm, "y_down", "y", -0.01, 2, 1)
        self._nudge_button(move_frame, arm, "z_up", "z", 0.01, 0, 3)
        self._nudge_button(move_frame, arm, "z_down", "z", -0.01, 2, 3)

        rotate_frame = self._register_text(ttk.LabelFrame(frame), "orientation")
        rotate_frame.grid(row=2, column=0, sticky="ew", padx=4, pady=4)
        self._nudge_button(rotate_frame, arm, "roll_ccw", "roll", -0.05, 0, 0)
        self._nudge_button(rotate_frame, arm, "roll_cw", "roll", 0.05, 0, 1)
        self._nudge_button(rotate_frame, arm, "pitch_down", "pitch", -0.05, 1, 0)
        self._nudge_button(rotate_frame, arm, "pitch_up", "pitch", 0.05, 1, 1)
        self._nudge_button(rotate_frame, arm, "yaw_left", "yaw", -0.05, 2, 0)
        self._nudge_button(rotate_frame, arm, "yaw_right", "yaw", 0.05, 2, 1)

        button = ttk.Button(frame, command=lambda: self._reset_arm(arm))
        self._register_text(button, "reset_arm")
        button.grid(
            row=3,
            column=0,
            sticky="ew",
            padx=4,
            pady=4,
        )
        self._refresh_arm_readout(arm)

    def _build_lift(self, parent: tk.Widget, row: int) -> None:
        frame = self._register_text(ttk.LabelFrame(parent), "lift")
        frame.grid(row=row, column=0, sticky="ew", padx=4, pady=4)
        frame.columnconfigure(1, weight=1)
        info = get_joint_infos(self.robot_id)["lift_joint"]
        self._register_text(slider(frame, self._tr("lift_height"), self.lift_height, info.lower, info.upper, 0, resolution=0.005), "lift_height")
        self._register_text(slider(frame, self._tr("lift_velocity"), self.lift_velocity, 0.02, 1.0, 1, resolution=0.01), "lift_velocity")

    def _build_chassis(self, parent: tk.Widget, row: int) -> None:
        frame = self._register_text(ttk.LabelFrame(parent), "chassis")
        frame.grid(row=row, column=0, sticky="ew", padx=4, pady=4)

        label = ttk.Label(frame)
        self._register_text(label, "chassis_hint")
        label.grid(
            row=0,
            column=0,
            columnspan=3,
            sticky="ew",
            padx=4,
            pady=2,
        )
        self._button(frame, "forward", 1, 1, ChassisSpeeds(vx=self.linear_speed))
        self._button(frame, "left", 2, 0, ChassisSpeeds(vy=self.linear_speed))
        self._button(frame, "stop", 2, 1, ChassisSpeeds())
        self._button(frame, "right", 2, 2, ChassisSpeeds(vy=-self.linear_speed))
        self._button(frame, "back", 3, 1, ChassisSpeeds(vx=-self.linear_speed))
        self._button(frame, "rotate_l", 4, 0, ChassisSpeeds(omega=self.angular_speed))
        self._button(frame, "rotate_r", 4, 2, ChassisSpeeds(omega=-self.angular_speed))

    def _button(self, parent: tk.Widget, text_key: str, row: int, column: int, command: ChassisSpeeds) -> None:
        button = ttk.Button(parent, width=12)
        self._register_text(button, text_key)
        button.grid(row=row, column=column, sticky="ew", padx=4, pady=4)
        button.bind("<ButtonPress-1>", lambda _: self.set_chassis_command(command))
        button.bind("<ButtonRelease-1>", lambda _: self.stop_chassis())

    def _nudge_button(
        self,
        parent: tk.Widget,
        arm: str,
        text_key: str,
        key: str,
        delta: float,
        row: int,
        column: int,
    ) -> None:
        button = ttk.Button(parent, width=8)
        self._register_text(button, text_key)
        button.grid(row=row, column=column, sticky="ew", padx=3, pady=3)
        button.bind("<ButtonPress-1>", lambda _: self._start_arm_nudge(arm, key, delta))
        button.bind("<ButtonRelease-1>", lambda _: self._stop_arm_nudge())
        button.bind("<Leave>", lambda _: self._stop_arm_nudge())

    def _bind_keys(self) -> None:
        self.root.bind("<KeyPress-w>", lambda _: self.set_chassis_command(ChassisSpeeds(vx=self.linear_speed)))
        self.root.bind("<KeyPress-s>", lambda _: self.set_chassis_command(ChassisSpeeds(vx=-self.linear_speed)))
        self.root.bind("<KeyPress-a>", lambda _: self.set_chassis_command(ChassisSpeeds(vy=self.linear_speed)))
        self.root.bind("<KeyPress-d>", lambda _: self.set_chassis_command(ChassisSpeeds(vy=-self.linear_speed)))
        self.root.bind("<KeyPress-q>", lambda _: self.set_chassis_command(ChassisSpeeds(omega=self.angular_speed)))
        self.root.bind("<KeyPress-e>", lambda _: self.set_chassis_command(ChassisSpeeds(omega=-self.angular_speed)))
        self.root.bind("<KeyPress-space>", lambda _: self.stop_chassis())
        self.root.bind("<KeyRelease>", lambda _: self.stop_chassis())

    def _center_head(self) -> None:
        self.head_vars["pitch"].set(0.0)
        self.head_vars["yaw"].set(0.0)

    def _start_arm_nudge(self, arm: str, key: str, delta: float) -> None:
        self._stop_arm_nudge()
        self._repeat_arm_nudge(arm, key, delta)

    def _repeat_arm_nudge(self, arm: str, key: str, delta: float) -> None:
        self._nudge_arm(arm, key, delta)
        self._arm_repeat_job = self.root.after(80, lambda: self._repeat_arm_nudge(arm, key, delta))

    def _stop_arm_nudge(self) -> None:
        if self._arm_repeat_job is None:
            return
        try:
            self.root.after_cancel(self._arm_repeat_job)
        except tk.TclError:
            pass
        self._arm_repeat_job = None

    def _nudge_arm(self, arm: str, key: str, delta: float) -> None:
        if key in {"roll", "pitch", "yaw"}:
            self.use_orientation.set(True)
        low, high = self.arm_limits[arm][key]
        value = self.arm_vars[arm][key].get() + delta
        self.arm_vars[arm][key].set(max(low, min(high, value)))
        self._refresh_arm_readout(arm)

    def _set_arm_target_from_current_pose(self, arm: str) -> None:
        position, orientation = self.arm_solvers[arm].current_tcp_pose()
        rpy = p.getEulerFromQuaternion(orientation)
        values = self.arm_vars[arm]
        values["x"].set(position[0])
        values["y"].set(position[1])
        values["z"].set(position[2])
        values["roll"].set(rpy[0])
        values["pitch"].set(rpy[1])
        values["yaw"].set(rpy[2])
        self.arm_limits[arm] = {
            "x": (position[0] - self.target_radius, position[0] + self.target_radius),
            "y": (position[1] - self.target_radius, position[1] + self.target_radius),
            "z": (max(0.2, position[2] - self.target_radius), position[2] + self.target_radius),
            "roll": (rpy[0] - math.pi, rpy[0] + math.pi),
            "pitch": (rpy[1] - math.pi, rpy[1] + math.pi),
            "yaw": (rpy[2] - math.pi, rpy[2] + math.pi),
        }
        self._refresh_arm_readout(arm)

    def _refresh_arm_readout(self, arm: str) -> None:
        for key, value in self.arm_vars[arm].items():
            self.arm_readouts[arm][key].set(f"{value.get():.3f}")

    def _reset_arms(self) -> None:
        for arm in self.arm_vars:
            self._reset_arm(arm)

    def _reset_arm(self, arm: str) -> None:
        apply_pose(self.robot_id, dangling_arm_pose(arm), reset_state=True)
        self.arm_solvers[arm].clear_cache()
        self._set_arm_target_from_current_pose(arm)


def create_marker(position: tuple[float, float, float], rgba: list[float]) -> int:
    visual_shape = p.createVisualShape(p.GEOM_SPHERE, radius=0.025, rgbaColor=rgba)
    return p.createMultiBody(
        baseMass=0.0,
        baseCollisionShapeIndex=-1,
        baseVisualShapeIndex=visual_shape,
        basePosition=position,
    )


def command_lift(
    robot_id: int,
    target: float,
    max_velocity: float,
    reset_state: bool = False,
) -> None:
    info = get_joint_infos(robot_id)["lift_joint"]
    target = max(info.lower, min(info.upper, target))
    if reset_state:
        p.resetJointState(robot_id, info.index, target, targetVelocity=0.0)
    p.setJointMotorControl2(
        robot_id,
        info.index,
        p.POSITION_CONTROL,
        targetPosition=target,
        targetVelocity=0.0,
        force=1200.0,
        maxVelocity=max(0.02, max_velocity),
        positionGain=0.55,
        velocityGain=0.95,
    )


def dangling_arm_pose(arm: str | None = None) -> dict[str, float]:
    if arm is None:
        return dict(DANGLING_ARM_POSE)
    prefix = f"openarmx_{arm}_joint"
    return {
        name: value
        for name, value in DANGLING_ARM_POSE.items()
        if name.startswith(prefix)
    }


def reset_arms_to_dangling_pose(robot_id: int) -> None:
    pose = dangling_arm_pose()
    apply_pose(robot_id, pose, reset_state=True)


def run_check(args: argparse.Namespace) -> None:
    connect(gui=False)
    setup_world()
    robot_id = load_robot(fixed_base=True, enable_collisions=args.collisions)
    reset_arms_to_dangling_pose(robot_id)
    arm_solvers = {
        "left": ArmIKSolver(robot_id, "left"),
        "right": ArmIKSolver(robot_id, "right"),
    }
    chassis = SwerveDriveController(robot_id)

    for arm, solver in arm_solvers.items():
        position, orientation = solver.current_tcp_pose()
        rpy = p.getEulerFromQuaternion(orientation)
        direction = 1.0 if arm == "left" else -1.0
        target = [position[0] + 0.03, position[1] + 0.03 * direction, position[2] + 0.02]
        target_orientation = p.getQuaternionFromEuler([rpy[0] + 0.12, rpy[1], rpy[2]])
        solver.command(target, target_orientation, reset_state=not args.dynamic_servo)

    apply_pose(
        robot_id,
        {
            "openarmx_head_pitch_joint": 0.15,
            "openarmx_head_yaw_joint": 0.25,
        },
        position_gain=0.55,
        velocity_gain=0.9,
        max_velocity_scale=2.0,
        reset_state=not args.dynamic_servo,
    )
    command_lift(robot_id, 0.12, 0.35, reset_state=not args.dynamic_servo)
    chassis.step(ChassisSpeeds(vx=0.2, vy=0.1, omega=0.25), 1.0 / 240.0)

    for _ in range(80):
        p.stepSimulation()

    print("OK: unified GUI control smoke test completed")


def main() -> None:
    args = parse_args()
    if args.check:
        run_check(args)
        return

    connect(gui=True)
    setup_world()
    robot_id = load_robot(fixed_base=True, enable_collisions=args.collisions)
    reset_arms_to_dangling_pose(robot_id)
    set_debug_camera("full")

    arm_solvers = {
        "left": ArmIKSolver(robot_id, "left"),
        "right": ArmIKSolver(robot_id, "right"),
    }
    chassis = SwerveDriveController(robot_id)
    panel = UnifiedControlPanel(
        robot_id,
        arm_solvers,
        args.target_radius,
        args.linear_speed,
        args.angular_speed,
        args.orientation,
        args.lang,
    )
    markers = {
        "left": create_marker(arm_solvers["left"].current_tcp_pose()[0], [0.1, 0.45, 1.0, 0.8]),
        "right": create_marker(arm_solvers["right"].current_tcp_pose()[0], [1.0, 0.25, 0.1, 0.8]),
    }

    start = time.time()
    last = start
    try:
        while p.isConnected() and panel.update():
            now = time.time()
            dt = min(0.05, max(1e-4, now - last))
            last = now

            for arm, solver in arm_solvers.items():
                target_position, target_orientation = panel.arm_target(arm)
                solver.command(
                    target_position,
                    target_orientation,
                    force_scale=2.0,
                    position_gain=0.55,
                    velocity_gain=0.9,
                    max_velocity_scale=2.0,
                    reset_state=not args.dynamic_servo,
                )
                p.resetBasePositionAndOrientation(markers[arm], target_position, [0, 0, 0, 1])

            apply_pose(
                robot_id,
                panel.head_pose(),
                force_scale=1.5,
                position_gain=0.6,
                velocity_gain=0.9,
                max_velocity_scale=2.5,
                reset_state=not args.dynamic_servo,
            )
            command_lift(
                robot_id,
                panel.lift_height.get(),
                panel.lift_velocity.get(),
                reset_state=not args.dynamic_servo,
            )
            chassis.step(panel.command, dt)
            p.stepSimulation()
            time.sleep(1.0 / 240.0)

            if args.seconds > 0.0 and now - start >= args.seconds:
                break
    finally:
        panel.destroy()


if __name__ == "__main__":
    main()
