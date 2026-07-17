from __future__ import annotations

import math
from dataclasses import dataclass


MODULE_NAMES = ("fl", "fr", "bl", "br")
STEERING_JOINT_NAMES = tuple(f"{name}_steering_joint" for name in MODULE_NAMES)
WHEEL_JOINT_NAMES = tuple(f"{name}_wheel_joint" for name in MODULE_NAMES)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class ChassisSpeeds:
    vx: float = 0.0
    vy: float = 0.0
    omega: float = 0.0


@dataclass(frozen=True)
class ModulePosition:
    x: float
    y: float


@dataclass
class SwerveModuleState:
    speed: float = 0.0
    angle: float = 0.0
    clamp_error: float = 0.0


@dataclass(frozen=True)
class SwerveJointCommands:
    steering_positions: dict[str, float]
    wheel_speeds_mps: dict[str, float]
    wheel_angular_velocities: dict[str, float]
    module_states: dict[str, SwerveModuleState]


class SwerveDriveKinematics:
    """Four-wheel independent steering and drive kinematics.

    Body-frame convention:
    - +x is forward
    - +y is left
    - +omega is counter-clockwise yaw
    """

    def __init__(
        self,
        module_positions: dict[str, ModulePosition] | None = None,
        steering_limits: dict[str, tuple[float, float]] | None = None,
        wheel_radius: float = 0.075,
        max_wheel_speed: float = 2.0,
    ) -> None:
        self.module_positions = module_positions or {
            "fl": ModulePosition(0.21, 0.26),
            "fr": ModulePosition(0.21, -0.26),
            "bl": ModulePosition(-0.21, 0.26),
            "br": ModulePosition(-0.21, -0.26),
        }
        self.steering_limits = steering_limits or {
            name: (-1.5708, 1.5708) for name in MODULE_NAMES
        }
        self.wheel_radius = wheel_radius
        self.max_wheel_speed = max_wheel_speed
        if self.wheel_radius <= 0.0:
            raise ValueError("wheel_radius must be positive")
        if self.max_wheel_speed <= 0.0:
            raise ValueError("max_wheel_speed must be positive")

        self._ik_matrix = self._build_ik_matrix()
        self._fk_matrix = self._build_fk_matrix()

    def to_module_states(
        self,
        speeds: ChassisSpeeds,
        current_angles: dict[str, float] | None = None,
        desaturate: bool = True,
    ) -> dict[str, SwerveModuleState]:
        current_angles = current_angles or {name: 0.0 for name in MODULE_NAMES}
        states: dict[str, SwerveModuleState] = {}

        for name in MODULE_NAMES:
            pos = self.module_positions[name]
            vx_i = speeds.vx - speeds.omega * pos.y
            vy_i = speeds.vy + speeds.omega * pos.x
            speed = math.hypot(vx_i, vy_i)

            if speed < 1e-4:
                states[name] = SwerveModuleState(
                    speed=0.0,
                    angle=current_angles.get(name, 0.0),
                    clamp_error=0.0,
                )
                continue

            desired = SwerveModuleState(speed=speed, angle=math.atan2(vy_i, vx_i))
            lower, upper = self.steering_limits[name]
            states[name] = self.optimize(
                desired,
                current_angles.get(name, 0.0),
                lower,
                upper,
            )

        if desaturate:
            self.desaturate_wheel_speeds(states, self.max_wheel_speed)
        return states

    def to_chassis_speeds(self, states: dict[str, SwerveModuleState]) -> ChassisSpeeds:
        module_velocities: list[float] = []
        for name in MODULE_NAMES:
            state = states[name]
            module_velocities.append(state.speed * math.cos(state.angle))
            module_velocities.append(state.speed * math.sin(state.angle))

        result = [0.0, 0.0, 0.0]
        for row in range(3):
            for col in range(8):
                result[row] += self._fk_matrix[row][col] * module_velocities[col]
        return ChassisSpeeds(vx=result[0], vy=result[1], omega=result[2])

    def to_joint_commands(
        self,
        speeds: ChassisSpeeds,
        current_angles: dict[str, float] | None = None,
        desaturate: bool = True,
    ) -> SwerveJointCommands:
        states = self.to_module_states(speeds, current_angles, desaturate=desaturate)
        steering_positions = {
            f"{name}_steering_joint": state.angle for name, state in states.items()
        }
        wheel_speeds_mps = {
            f"{name}_wheel_joint": state.speed for name, state in states.items()
        }
        wheel_angular_velocities = {
            joint_name: speed / self.wheel_radius
            for joint_name, speed in wheel_speeds_mps.items()
        }
        return SwerveJointCommands(
            steering_positions=steering_positions,
            wheel_speeds_mps=wheel_speeds_mps,
            wheel_angular_velocities=wheel_angular_velocities,
            module_states=states,
        )

    @staticmethod
    def desaturate_wheel_speeds(
        states: dict[str, SwerveModuleState],
        max_speed: float,
    ) -> None:
        highest = max(abs(state.speed) for state in states.values())
        if highest > max_speed and highest > 0.0:
            scale = max_speed / highest
            for state in states.values():
                state.speed *= scale

    @staticmethod
    def optimize(
        desired: SwerveModuleState,
        current_angle: float,
        min_angle: float,
        max_angle: float,
    ) -> SwerveModuleState:
        fwd_delta = normalize_angle(desired.angle - current_angle)
        fwd_angle = current_angle + fwd_delta
        fwd_speed = desired.speed

        rev_target = normalize_angle(desired.angle + math.pi)
        rev_delta = normalize_angle(rev_target - current_angle)
        rev_angle = current_angle + rev_delta
        rev_speed = -desired.speed

        fwd_clamped = max(min_angle, min(max_angle, fwd_angle))
        rev_clamped = max(min_angle, min(max_angle, rev_angle))
        fwd_error = abs(fwd_angle - fwd_clamped)
        rev_error = abs(rev_angle - rev_clamped)

        fwd_cost = abs(fwd_delta) + fwd_error * 2.0
        rev_cost = abs(rev_delta) + rev_error * 2.0

        if fwd_cost <= rev_cost:
            return SwerveModuleState(
                speed=fwd_speed,
                angle=fwd_clamped,
                clamp_error=fwd_error,
            )
        return SwerveModuleState(
            speed=rev_speed,
            angle=rev_clamped,
            clamp_error=rev_error,
        )

    def _build_ik_matrix(self) -> list[list[float]]:
        matrix: list[list[float]] = []
        for name in MODULE_NAMES:
            pos = self.module_positions[name]
            matrix.append([1.0, 0.0, -pos.y])
            matrix.append([0.0, 1.0, pos.x])
        return matrix

    def _build_fk_matrix(self) -> list[list[float]]:
        ata = [[0.0 for _ in range(3)] for _ in range(3)]
        for row in range(3):
            for col in range(3):
                ata[row][col] = sum(
                    self._ik_matrix[k][row] * self._ik_matrix[k][col]
                    for k in range(8)
                )

        det = (
            ata[0][0] * (ata[1][1] * ata[2][2] - ata[1][2] * ata[2][1])
            - ata[0][1] * (ata[1][0] * ata[2][2] - ata[1][2] * ata[2][0])
            + ata[0][2] * (ata[1][0] * ata[2][1] - ata[1][1] * ata[2][0])
        )
        if abs(det) < 1e-10:
            return [[0.0 for _ in range(8)] for _ in range(3)]

        inv_det = 1.0 / det
        inv = [
            [
                (ata[1][1] * ata[2][2] - ata[1][2] * ata[2][1]) * inv_det,
                (ata[0][2] * ata[2][1] - ata[0][1] * ata[2][2]) * inv_det,
                (ata[0][1] * ata[1][2] - ata[0][2] * ata[1][1]) * inv_det,
            ],
            [
                (ata[1][2] * ata[2][0] - ata[1][0] * ata[2][2]) * inv_det,
                (ata[0][0] * ata[2][2] - ata[0][2] * ata[2][0]) * inv_det,
                (ata[0][2] * ata[1][0] - ata[0][0] * ata[1][2]) * inv_det,
            ],
            [
                (ata[1][0] * ata[2][1] - ata[1][1] * ata[2][0]) * inv_det,
                (ata[0][1] * ata[2][0] - ata[0][0] * ata[2][1]) * inv_det,
                (ata[0][0] * ata[1][1] - ata[0][1] * ata[1][0]) * inv_det,
            ],
        ]

        fk = [[0.0 for _ in range(8)] for _ in range(3)]
        for row in range(3):
            for col in range(8):
                fk[row][col] = sum(
                    inv[row][k] * self._ik_matrix[col][k]
                    for k in range(3)
                )
        return fk
