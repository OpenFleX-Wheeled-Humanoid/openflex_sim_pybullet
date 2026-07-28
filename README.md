# openflex_sim_pybullet

[🌐 Chinese version →](README_CN.md)

`openflex_sim_pybullet` is a self-contained PyBullet package for loading,
viewing, and controlling the OpenFlex mobile manipulator. The package includes
URDF models, mesh assets, a collision model, a viewer, Python control helpers,
and two beginner-oriented GUI demos.

## Scope And Safety

This project is a standalone PyBullet simulation package. It is not connected
to the physical robot body and does not require ROS 2.

- It does not connect to real OpenFlex hardware.
- It does not publish ROS 2 topics, call ROS 2 services, or send commands to a
  real robot controller.
- All demo controls affect only the robot model loaded inside the local
  PyBullet simulation.

## Preview

Full robot preview:

![OpenFlex PyBullet preview](openflex_sim_pybullet/assets/preview.gif)

Head and neck close-up:

![OpenFlex PyBullet head preview](openflex_sim_pybullet/assets/head_preview.gif)

## Features

- Self-contained URDF models and mesh assets.
- Visual model for fast rendering and interactive control.
- Collision model with simplified box collision geometry for basic contact queries.
- PyBullet GUI viewer with full-body and head close-up camera presets.
- Joint slider demo for learning the robot joint layout.
- Unified GUI demo for head, dual-arm Cartesian IK, lift, and swerve chassis control.
- Importable Python API for simulation setup, arm IK, and chassis IK.
- No ROS 2 runtime and no real-robot communication are used by the demos.

## Installation

Run from the package root:

```bash
cd /home/lihelin/openflex/openflex_ws/src/openflex_sim_pybullet
python3 -m pip install -r requirements.txt
```

For development, install the package in editable mode:

```bash
python3 -m pip install -e .
```

After installation:

```python
import openflex_sim_pybullet
```

## Quick Start

```bash
cd /home/lihelin/openflex/openflex_ws/src/openflex_sim_pybullet

# Check that PyBullet can load and step the model without opening a GUI.
python3 check.py

# Open the default PyBullet viewer.
python3 viewer.py
```

Installed console commands are also available after `pip install -e .`:

```bash
openflex-sim-pybullet-check
openflex-sim-pybullet-viewer
```

Viewer options:

```bash
# Validate the visual model in DIRECT mode.
python3 viewer.py --check

# Open a close-up camera on the head and neck assembly.
python3 viewer.py --head-view

# Load the collision model for contact queries.
python3 viewer.py --collisions

# Validate the collision model in DIRECT mode.
python3 viewer.py --check --collisions
```

## Demo Overview

The package intentionally keeps only two runnable beginner demos:

| Script | Purpose | Best for |
| --- | --- | --- |
| `examples/01_joint_control.py` | Direct joint slider control in the PyBullet parameter panel. | Learning joint names, limits, and basic motion. |
| `examples/02_cartesian_control.py` | Unified GUI for head, dual-arm Cartesian IK, lift, and chassis motion. | Operating the full robot from task-space controls. |

Example preview GIFs:

![01 Joint Control](examples/assets/01_joint_control.gif)

![02 Cartesian Control](examples/assets/02_cartesian_control.gif)

## Demo 01: Joint Slider Control

Start it from the package root:

```bash
cd /home/lihelin/openflex/openflex_ws/src/openflex_sim_pybullet
python3 examples/01_joint_control.py
```

What you should see:

1. A PyBullet window opens with the OpenFlex model.
2. The right-side PyBullet parameter panel contains one slider per controllable joint.
3. Drag a slider to command that joint immediately.
4. Release the slider and the joint holds the requested position.

Useful commands:

```bash
# Use the head close-up camera.
python3 examples/01_joint_control.py --head-view

# Show only joints used by the built-in controller list.
python3 examples/01_joint_control.py --only-controlled

# Load the collision model instead of the visual-only model.
python3 examples/01_joint_control.py --collisions

# Run for 10 seconds and exit automatically.
python3 examples/01_joint_control.py --seconds 10

# Use PyBullet PD motor dynamics instead of the default no-bounce servo.
python3 examples/01_joint_control.py --dynamic-servo
```

Learning workflow:

1. Start with `--only-controlled` so the panel is shorter.
2. Move `openarmx_head_yaw_joint` and `openarmx_head_pitch_joint` to understand the head axes.
3. Move `lift_joint` to see the vertical lift range.
4. Move one arm joint at a time and observe which physical joint changes.
5. Use `--head-view` when checking head and neck alignment.

## Demo 02: Unified Cartesian Control

Start it from the package root:

```bash
cd /home/lihelin/openflex/openflex_ws/src/openflex_sim_pybullet
python3 examples/02_cartesian_control.py
```

Chinese UI:

```bash
python3 examples/02_cartesian_control.py --lang zh
```

English UI:

```bash
python3 examples/02_cartesian_control.py --lang en
```

The language can also be switched from the button at the top of the GUI while
the demo is running.

### Control Layout

The GUI is arranged by robot subsystem:

| Section | Controls | Behavior |
| --- | --- | --- |
| Head | Pitch and yaw sliders, center button | Commands the two head joints. |
| Dual arms | Left and right Cartesian arrow buttons, RPY buttons, reset buttons | Uses `ArmIKSolver` to move each TCP in task space. |
| Lift | Lift position slider and reset button | Commands the vertical lift joint. |
| Chassis | Arrow buttons and rotation buttons | Uses swerve IK to move the base in the PyBullet scene. |

### Arm Cartesian Buttons

For each arm:

- `X+` and `X-` move the TCP forward/backward in world coordinates.
- `Y+` and `Y-` move the TCP left/right.
- `Z+` and `Z-` move the TCP up/down.
- Roll, pitch, and yaw buttons rotate the TCP orientation when orientation
  targets are enabled.
- Reset returns the arm to the default vertical dangling pose.

Useful options:

```bash
# Disable roll/pitch/yaw orientation targets at startup.
python3 examples/02_cartesian_control.py --position-only

# Increase or reduce the Cartesian workspace radius around the initial TCP pose.
python3 examples/02_cartesian_control.py --target-radius 0.20

# Change chassis button speed.
python3 examples/02_cartesian_control.py --linear-speed 0.25 --angular-speed 0.5

# Load the collision model.
python3 examples/02_cartesian_control.py --collisions

# Use PyBullet PD motor dynamics instead of the default no-bounce servo.
python3 examples/02_cartesian_control.py --dynamic-servo

# Run a non-GUI smoke test.
python3 examples/02_cartesian_control.py --check --lang zh
```

Recommended beginner workflow:

1. Run `python3 examples/02_cartesian_control.py --lang zh`.
2. Use the head sliders first and confirm the head pitch/yaw axes.
3. Press the left arm `Z-` and `Z+` buttons to see TCP vertical motion.
4. Press the left arm reset button and confirm the arm returns to the dangling pose.
5. Repeat the same test for the right arm.
6. Move the lift slider slowly.
7. Use the chassis arrow buttons last, because chassis motion changes the whole robot pose.
8. Use `--position-only` if you only want to learn XYZ control before trying RPY.

## Python API

Basic model loading:

```python
from openflex_sim_pybullet.sim import (
    HOME_POSE,
    apply_pose,
    connect,
    disconnect,
    load_robot,
    setup_world,
)

connect(gui=False)
setup_world()
robot_id = load_robot(fixed_base=True)

pose = dict(HOME_POSE)
pose["openarmx_head_yaw_joint"] = 0.3
apply_pose(robot_id, pose)

disconnect()
```

Common helpers:

- `connect(gui: bool)`: connect to PyBullet in GUI or DIRECT mode.
- `setup_world()`: reset the simulation and load the ground plane.
- `load_robot(fixed_base=True, enable_collisions=False)`: load the visual or collision model.
- `apply_pose(robot_id, pose)`: command named joints by target position.
- `get_joint_infos(robot_id)`: return joint metadata keyed by joint name.
- `step_demo(robot_id, sim_time)`: run the built-in viewer motion.

Arm IK:

```python
from openflex_sim_pybullet.arm_ik import ArmIKSolver

left_ik = ArmIKSolver(robot_id, "left")
position, orientation = left_ik.current_tcp_pose()
target = [position[0] + 0.05, position[1], position[2] + 0.03]
left_ik.command(target, orientation)
```

Swerve chassis IK:

```python
from openflex_sim_pybullet.swerve_kinematics import ChassisSpeeds, SwerveDriveKinematics

kinematics = SwerveDriveKinematics()
commands = kinematics.to_joint_commands(ChassisSpeeds(vx=0.3, vy=0.1, omega=0.4))
print(commands.steering_positions)
print(commands.wheel_angular_velocities)
```

Chassis controller:

```python
from openflex_sim_pybullet.swerve_control import SwerveDriveController
from openflex_sim_pybullet.swerve_kinematics import ChassisSpeeds

controller = SwerveDriveController(robot_id)
controller.step(ChassisSpeeds(vx=0.3, vy=0.0, omega=0.2), dt=1.0 / 240.0)
```

Coordinate convention: `+x` is forward, `+y` is left, and positive `omega` is
counter-clockwise in the robot base frame.

## Models And Collision

Important package files:

```text
openflex_sim_pybullet/
├── README.md
├── README_CN.md
├── check.py
├── viewer.py
├── record_gif.py
├── examples/
│   ├── 01_joint_control.py
│   ├── 02_cartesian_control.py
│   ├── record_example_gifs.py
│   └── assets/
├── tools/
│   └── build_assets.py
└── openflex_sim_pybullet/
    ├── arm_ik.py
    ├── cli.py
    ├── sim.py
    ├── swerve_control.py
    ├── swerve_kinematics.py
    ├── assets/
    ├── models/openflex_pybullet.urdf
    ├── models/openflex_pybullet_collision.urdf
    ├── meshes/
    └── pybullet_meshes/
```

The default model is optimized for visualization and interactive control. Use
`--collisions` or `enable_collisions=True` when you need contact queries.

The collision model uses simplified box collision geometry. This makes loading
and simulation stable in PyBullet while supporting basic contact checks. For
high-precision grasping contacts, replace selected links with carefully authored
convex hulls, VHACD meshes, or multiple primitive collision shapes.

## Recording GIFs

Package preview GIFs:

```bash
# Full-body package preview.
python3 record_gif.py --seconds 4 --fps 12 --width 480 --height 360

# Head close-up package preview.
python3 record_gif.py --head-view --seconds 3 --fps 10 --width 480 --height 480
```

Example GIFs for this README:

```bash
python3 examples/record_example_gifs.py
```

That command regenerates:

- `examples/assets/01_joint_control.gif`
- `examples/assets/02_cartesian_control.gif`

## Regenerating Assets

If the source robot description or meshes change, regenerate the packaged URDF
and PyBullet-friendly OBJ meshes:

```bash
cd /home/lihelin/openflex/openflex_ws
python3 src/openflex_sim_pybullet/tools/build_assets.py
```

Generated files are written back into `src/openflex_sim_pybullet`.

## Troubleshooting

This package only controls the PyBullet model in the local process. If a real
robot is powered on nearby, these demos still do not connect to it or send it
commands.

PyBullet prints many `No inertial data for link` warnings when loading helper
links. These warnings are expected and do not prevent the demos from running.

If a GUI looks unchanged after a code update, close the old PyBullet window and
start the script again. Camera presets and GUI layout are applied at startup.

If the robot looks visual-only, run with `--collisions` when you need collision
shapes and contact queries.

If arm motion feels elastic, make sure you are not using `--dynamic-servo`. The
default mode uses a no-bounce kinematic position update for beginner-friendly
teleoperation.

## Verification

Recommended checks:

```bash
cd /home/lihelin/openflex/openflex_ws
python3 src/openflex_sim_pybullet/check.py
python3 src/openflex_sim_pybullet/viewer.py --check --collisions
python3 src/openflex_sim_pybullet/examples/02_cartesian_control.py --check --lang zh
python3 -m compileall -q src/openflex_sim_pybullet/openflex_sim_pybullet src/openflex_sim_pybullet/examples
```
