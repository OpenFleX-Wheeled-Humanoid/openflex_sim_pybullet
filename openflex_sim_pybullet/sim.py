from __future__ import annotations

import math
import time
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import pybullet as p
import pybullet_data

from .paths import COLLISION_MODEL_PATH, MODEL_PATH


CONTROLLED_JOINTS = [
    "lift_joint",
    "openarmx_left_joint1",
    "openarmx_left_joint2",
    "openarmx_left_joint3",
    "openarmx_left_joint4",
    "openarmx_left_joint5",
    "openarmx_left_joint6",
    "openarmx_left_joint7",
    "openarmx_right_joint1",
    "openarmx_right_joint2",
    "openarmx_right_joint3",
    "openarmx_right_joint4",
    "openarmx_right_joint5",
    "openarmx_right_joint6",
    "openarmx_right_joint7",
    "openarmx_left_finger_joint1",
    "openarmx_left_finger_joint2",
    "openarmx_right_finger_joint1",
    "openarmx_right_finger_joint2",
    "openarmx_head_pitch_joint",
    "openarmx_head_yaw_joint",
    "fl_steering_joint",
    "fr_steering_joint",
    "bl_steering_joint",
    "br_steering_joint",
]

WHEEL_JOINTS = [
    "fl_wheel_joint",
    "fr_wheel_joint",
    "bl_wheel_joint",
    "br_wheel_joint",
]
WHEEL_RADIUS = 0.075
MIN_WHEEL_AABB_HEIGHT = 0.02


HOME_POSE = {
    "lift_joint": 0.18,
    "openarmx_left_joint1": 0.25,
    "openarmx_left_joint2": -0.55,
    "openarmx_left_joint3": 0.0,
    "openarmx_left_joint4": -1.1,
    "openarmx_left_joint5": 0.0,
    "openarmx_left_joint6": 0.7,
    "openarmx_left_joint7": 0.15,
    "openarmx_right_joint1": -0.25,
    "openarmx_right_joint2": 0.55,
    "openarmx_right_joint3": 0.0,
    "openarmx_right_joint4": 1.1,
    "openarmx_right_joint5": 0.0,
    "openarmx_right_joint6": -0.7,
    "openarmx_right_joint7": -0.15,
    "openarmx_left_finger_joint1": 0.018,
    "openarmx_left_finger_joint2": 0.018,
    "openarmx_right_finger_joint1": 0.018,
    "openarmx_right_finger_joint2": 0.018,
    "openarmx_head_pitch_joint": 0.1,
    "openarmx_head_yaw_joint": 0.0,
    "fl_steering_joint": 0.0,
    "fr_steering_joint": 0.0,
    "bl_steering_joint": 0.0,
    "br_steering_joint": 0.0,
}


@dataclass(frozen=True)
class JointInfo:
    index: int
    name: str
    joint_type: int
    lower: float
    upper: float
    max_force: float
    max_velocity: float


def connect(gui: bool) -> int:
    mode = p.GUI if gui else p.DIRECT
    client_id = p.connect(mode)
    if client_id < 0:
        raise RuntimeError("Failed to connect to PyBullet")
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    return client_id


def disconnect() -> None:
    if p.isConnected():
        p.disconnect()


def setup_world(gravity: float = -9.81) -> None:
    p.resetSimulation()
    p.setGravity(0, 0, gravity)
    p.setTimeStep(1.0 / 240.0)
    p.setPhysicsEngineParameter(numSolverIterations=120)
    p.loadURDF("plane.urdf")


def load_robot(
    model_path: Path | None = None,
    fixed_base: bool = True,
    enable_collisions: bool = False,
) -> int:
    if model_path is None:
        model_path = COLLISION_MODEL_PATH if enable_collisions else MODEL_PATH
    if not model_path.exists():
        raise FileNotFoundError(f"URDF not found: {model_path}")

    flags = (
        p.URDF_USE_INERTIA_FROM_FILE
        | p.URDF_USE_MATERIAL_COLORS_FROM_MTL
    )
    if not enable_collisions:
        flags |= p.URDF_IGNORE_COLLISION_SHAPES
    robot_id = p.loadURDF(
        str(model_path),
        basePosition=[0, 0, 0.35],
        baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
        useFixedBase=fixed_base,
        flags=flags,
    )
    tune_dynamics(robot_id)
    colorize_robot(robot_id)
    reset_to_home(robot_id)
    snap_wheels_to_ground(robot_id)
    return robot_id


def lift_robot_to_ground(robot_id: int, clearance: float = 0.0) -> None:
    aabbs = [p.getAABB(robot_id, -1)]
    aabbs.extend(p.getAABB(robot_id, joint_index) for joint_index in range(p.getNumJoints(robot_id)))
    aabb_min = min((aabb[0] for aabb in aabbs), key=lambda value: value[2])
    base_pos, base_orn = p.getBasePositionAndOrientation(robot_id)
    dz = clearance - aabb_min[2]
    p.resetBasePositionAndOrientation(
        robot_id,
        [base_pos[0], base_pos[1], base_pos[2] + dz],
        base_orn,
    )


def snap_wheels_to_ground(
    robot_id: int,
    clearance: float = 0.0,
    wheel_radius: float = WHEEL_RADIUS,
) -> None:
    infos = get_joint_infos(robot_id)
    wheel_indices = [
        infos[name].index
        for name in WHEEL_JOINTS
        if name in infos
    ]
    if not wheel_indices:
        lift_robot_to_ground(robot_id, clearance=clearance)
        return

    wheel_min_z = visual_wheel_min_z(robot_id, wheel_indices)
    if wheel_min_z is None:
        wheel_min_z = collision_wheel_min_z(robot_id, wheel_indices)
    if wheel_min_z is None:
        wheel_center_z = min(
            float(p.getLinkState(robot_id, joint_index, computeForwardKinematics=True)[4][2])
            for joint_index in wheel_indices
        )
        wheel_min_z = wheel_center_z - wheel_radius

    dz = clearance - wheel_min_z
    base_pos, base_orn = p.getBasePositionAndOrientation(robot_id)
    p.resetBasePositionAndOrientation(
        robot_id,
        [base_pos[0], base_pos[1], base_pos[2] + dz],
        base_orn,
    )


def collision_wheel_min_z(robot_id: int, wheel_indices: list[int]) -> float | None:
    wheel_aabbs = [p.getAABB(robot_id, joint_index) for joint_index in wheel_indices]
    useful_aabbs = [
        aabb
        for aabb in wheel_aabbs
        if float(aabb[1][2] - aabb[0][2]) >= MIN_WHEEL_AABB_HEIGHT
    ]
    if not useful_aabbs:
        return None
    return min(float(aabb[0][2]) for aabb in useful_aabbs)


def visual_wheel_min_z(robot_id: int, wheel_indices: list[int]) -> float | None:
    wheel_index_set = set(wheel_indices)
    mins: list[float] = []
    for visual_shape in p.getVisualShapeData(robot_id):
        link_index = int(visual_shape[1])
        if link_index not in wheel_index_set:
            continue
        filename = visual_shape[4].decode("utf-8") if isinstance(visual_shape[4], bytes) else str(visual_shape[4])
        if not filename or "wheel_link" not in filename:
            continue
        path = Path(filename)
        if not path.exists():
            continue

        scale = tuple(float(value) for value in visual_shape[3])
        local_pos = tuple(float(value) for value in visual_shape[5])
        local_orn = tuple(float(value) for value in visual_shape[6])
        link_pos, link_orn = p.getLinkState(
            robot_id,
            link_index,
            computeForwardKinematics=True,
        )[4:6]
        visual_pos, visual_orn = p.multiplyTransforms(link_pos, link_orn, local_pos, local_orn)

        for vertex in load_obj_vertices(str(path)):
            scaled_vertex = (
                vertex[0] * scale[0],
                vertex[1] * scale[1],
                vertex[2] * scale[2],
            )
            world_pos = p.multiplyTransforms(visual_pos, visual_orn, scaled_vertex, [0, 0, 0, 1])[0]
            mins.append(float(world_pos[2]))

    if not mins:
        return None
    return min(mins)


@lru_cache(maxsize=32)
def load_obj_vertices(path: str) -> tuple[tuple[float, float, float], ...]:
    vertices: list[tuple[float, float, float]] = []
    with Path(path).open("r", encoding="utf-8", errors="ignore") as mesh_file:
        for line in mesh_file:
            if not line.startswith("v "):
                continue
            parts = line.split()
            if len(parts) < 4:
                continue
            vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
    return tuple(vertices)


def tune_dynamics(robot_id: int) -> None:
    p.changeDynamics(robot_id, -1, lateralFriction=0.9, linearDamping=0.02, angularDamping=0.02)
    for joint_index in range(p.getNumJoints(robot_id)):
        p.changeDynamics(
            robot_id,
            joint_index,
            lateralFriction=0.9,
            linearDamping=0.02,
            angularDamping=0.02,
            jointDamping=0.035,
        )


def colorize_robot(robot_id: int) -> None:
    p.changeVisualShape(robot_id, -1, rgbaColor=[0.18, 0.20, 0.22, 1.0])
    for joint_index in range(p.getNumJoints(robot_id)):
        link_name = p.getJointInfo(robot_id, joint_index)[12].decode("utf-8")
        color = [0.55, 0.58, 0.62, 1.0]
        if "wheel" in link_name:
            color = [0.04, 0.04, 0.045, 1.0]
        elif "left" in link_name or "right" in link_name:
            color = [0.82, 0.86, 0.88, 1.0]
        elif "hand" in link_name or "finger" in link_name:
            color = [0.12, 0.13, 0.14, 1.0]
        elif link_name.startswith("head_"):
            continue
        elif "lift" in link_name or "chest" in link_name:
            color = [0.34, 0.38, 0.42, 1.0]
        elif "d435" in link_name or "mid360" in link_name or "camera" in link_name:
            color = [0.08, 0.09, 0.10, 1.0]
        p.changeVisualShape(robot_id, joint_index, rgbaColor=color)
    colorize_head_visual_links(robot_id)


def colorize_head_visual_links(robot_id: int) -> None:
    link_names = {
        joint_index: p.getJointInfo(robot_id, joint_index)[12].decode("utf-8")
        for joint_index in range(p.getNumJoints(robot_id))
    }
    for visual_shape in p.getVisualShapeData(robot_id):
        link_index = int(visual_shape[1])
        link_name = link_names.get(link_index, "")
        if not link_name.startswith("head_") or "_visual_" not in link_name:
            continue

        filename = visual_shape[4].decode("utf-8") if isinstance(visual_shape[4], bytes) else str(visual_shape[4])
        color = [0.50, 0.53, 0.53, 1.0]
        if "DY_01" in filename or "DY_02" in filename or "DY_03" in filename:
            color = [0.88, 0.88, 0.84, 1.0]
        elif "femto" in filename:
            color = [0.025, 0.026, 0.028, 1.0]
        elif "RS00" in filename:
            color = [0.12, 0.13, 0.14, 1.0]
        elif "TBBJ" in filename or "TB_" in filename:
            color = [0.48, 0.51, 0.51, 1.0]
        p.changeVisualShape(robot_id, link_index, rgbaColor=color)


def get_joint_infos(robot_id: int) -> dict[str, JointInfo]:
    infos: dict[str, JointInfo] = {}
    for joint_index in range(p.getNumJoints(robot_id)):
        raw = p.getJointInfo(robot_id, joint_index)
        name = raw[1].decode("utf-8")
        infos[name] = JointInfo(
            index=joint_index,
            name=name,
            joint_type=raw[2],
            lower=float(raw[8]),
            upper=float(raw[9]),
            max_force=float(raw[10]) if raw[10] > 0 else 200.0,
            max_velocity=float(raw[11]) if raw[11] > 0 else 2.0,
        )
    return infos


def clamp_to_limits(info: JointInfo, target: float) -> float:
    if info.lower < info.upper:
        return max(info.lower, min(info.upper, target))
    return target


def reset_to_home(robot_id: int) -> None:
    infos = get_joint_infos(robot_id)
    for name, value in HOME_POSE.items():
        info = infos.get(name)
        if info is None:
            continue
        p.resetJointState(robot_id, info.index, clamp_to_limits(info, value))
    apply_pose(robot_id, HOME_POSE)


def apply_pose(
    robot_id: int,
    pose: dict[str, float],
    force_scale: float = 1.0,
    position_gain: float = 0.32,
    velocity_gain: float = 0.9,
    max_velocity_scale: float = 1.0,
    reset_state: bool = False,
) -> None:
    infos = get_joint_infos(robot_id)
    for name, target in pose.items():
        info = infos.get(name)
        if info is None:
            continue
        target = clamp_to_limits(info, target)
        if reset_state:
            p.resetJointState(robot_id, info.index, target, targetVelocity=0.0)

        force = max(info.max_force, 80.0) * force_scale
        if name == "lift_joint":
            force = 1200.0 * force_scale
        elif "finger_joint" in name:
            force = 40.0 * force_scale
        elif "steering_joint" in name:
            force = 80.0 * force_scale

        p.setJointMotorControl2(
            robot_id,
            info.index,
            p.POSITION_CONTROL,
            targetPosition=target,
            targetVelocity=0.0,
            force=force,
            maxVelocity=max(info.max_velocity * max_velocity_scale, 0.8),
            positionGain=position_gain,
            velocityGain=velocity_gain,
        )


def demo_pose(t: float) -> dict[str, float]:
    pose = dict(HOME_POSE)
    wave = math.sin(t)
    slow = math.sin(t * 0.55)
    fingers = 0.022 + 0.014 * (0.5 + 0.5 * math.sin(t * 1.7))

    pose.update(
        {
            "lift_joint": 0.15 + 0.06 * (0.5 + 0.5 * slow),
            "openarmx_left_joint1": 0.25 + 0.25 * wave,
            "openarmx_left_joint2": -0.55 + 0.15 * math.sin(t * 0.8),
            "openarmx_left_joint4": -1.05 + 0.25 * math.sin(t * 1.1),
            "openarmx_left_joint6": 0.65 + 0.2 * math.sin(t * 1.3),
            "openarmx_right_joint1": -0.25 - 0.25 * wave,
            "openarmx_right_joint2": 0.55 - 0.15 * math.sin(t * 0.8),
            "openarmx_right_joint4": 1.05 - 0.25 * math.sin(t * 1.1),
            "openarmx_right_joint6": -0.65 - 0.2 * math.sin(t * 1.3),
            "openarmx_left_finger_joint1": fingers,
            "openarmx_left_finger_joint2": fingers,
            "openarmx_right_finger_joint1": fingers,
            "openarmx_right_finger_joint2": fingers,
            "openarmx_head_pitch_joint": 0.08 + 0.08 * math.sin(t * 0.9),
            "openarmx_head_yaw_joint": 0.25 * math.sin(t * 0.7),
            "fl_steering_joint": 0.35 * math.sin(t * 0.6),
            "fr_steering_joint": 0.35 * math.sin(t * 0.6),
            "bl_steering_joint": -0.35 * math.sin(t * 0.6),
            "br_steering_joint": -0.35 * math.sin(t * 0.6),
        }
    )
    return pose


def step_demo(robot_id: int, sim_time: float) -> None:
    apply_pose(robot_id, demo_pose(sim_time))
    p.stepSimulation()


CAMERA_PRESETS = {
    "full": {
        "distance": 3.0,
        "yaw": 55,
        "pitch": -22,
        "target": [0.08, 0.0, 0.95],
    },
    "head": {
        "distance": 0.65,
        "yaw": 45,
        "pitch": -8,
        "target": [0.15, 0.0, 1.43],
    },
}


def set_debug_camera(camera: str = "full") -> None:
    if p.isConnected():
        preset = CAMERA_PRESETS[camera]
        p.resetDebugVisualizerCamera(
            cameraDistance=preset["distance"],
            cameraYaw=preset["yaw"],
            cameraPitch=preset["pitch"],
            cameraTargetPosition=preset["target"],
        )


def run_viewer(
    fixed_base: bool = True,
    enable_collisions: bool = False,
    camera: str = "full",
) -> None:
    connect(gui=True)
    setup_world(gravity=-9.81)
    robot_id = load_robot(fixed_base=fixed_base, enable_collisions=enable_collisions)
    set_debug_camera(camera)
    print(f"Loaded OpenFlex PyBullet model: joints={p.getNumJoints(robot_id)}")
    start = time.time()
    while p.isConnected():
        step_demo(robot_id, time.time() - start)
        time.sleep(1.0 / 240.0)
