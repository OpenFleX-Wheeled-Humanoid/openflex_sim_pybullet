# openflex_sim_pybullet

[🌐 Switch to English →](README.md)

`openflex_sim_pybullet` 是一个独立的 OpenFlex PyBullet 仿真/可视化包。它包含 URDF 模型、mesh 资源、碰撞模型、viewer、Python 控制接口，以及两个面向初学者的 GUI demo。

## 范围与安全说明

本项目是一个独立的 PyBullet 仿真包。它与机器人本体、ROS 2 运行环境无关。

- 不连接真实 OpenFlex 机器人硬件。
- 不发布 ROS 2 topic，不调用 ROS 2 service，也不向真实机器人控制器发送控制指令。
- 所有 demo 控制都只作用于本地 PyBullet 仿真中的机器人模型。

## 预览

整机预览：

![OpenFlex PyBullet 预览](openflex_sim_pybullet/assets/preview.gif)

头颈近景：

![OpenFlex PyBullet 头颈近景](openflex_sim_pybullet/assets/head_preview.gif)

## 功能

- 包内自带 URDF 模型和 mesh 资源，可以独立加载。
- 默认视觉模型适合快速显示和交互控制。
- 碰撞模型使用简化 box collision，适合基础接触/碰撞查询。
- PyBullet GUI viewer 支持整机视角和头颈近景视角。
- 关节滑条 demo 适合理解机器人关节名称、限位和运动方向。
- 统一 GUI demo 支持头部、双臂笛卡尔 IK、升降柱和全向底盘控制。
- 提供可导入的 Python API，包括仿真加载、手臂 IK、底盘 IK 和底盘控制器。
- demo 不依赖 ROS 2，也不会与真实机器人通信。

## 安装

进入包目录安装依赖：

```bash
cd /home/lihelin/openflex/openflex_ws/src/openflex_sim_pybullet
python3 -m pip install -r requirements.txt
```

开发模式安装：

```bash
python3 -m pip install -e .
```

安装后可以导入：

```python
import openflex_sim_pybullet
```

## 快速开始

```bash
cd /home/lihelin/openflex/openflex_ws/src/openflex_sim_pybullet

# 不打开 GUI，只检查模型能否加载并正常 step。
python3 check.py

# 打开默认 PyBullet viewer。
python3 viewer.py
```

如果已经 `pip install -e .`，也可以使用命令行入口：

```bash
openflex-sim-pybullet-check
openflex-sim-pybullet-viewer
```

常用 viewer 参数：

```bash
# DIRECT 模式校验视觉模型。
python3 viewer.py --check

# 打开头颈近景相机。
python3 viewer.py --head-view

# 加载碰撞模型，用于接触查询。
python3 viewer.py --collisions

# DIRECT 模式校验碰撞模型。
python3 viewer.py --check --collisions
```

## Demo 总览

当前只保留两个可运行的初学者 demo：

| 脚本 | 用途 | 适合学习 |
| --- | --- | --- |
| `examples/01_joint_control.py` | 在 PyBullet 参数面板中直接用滑条控制关节。 | 关节名称、关节限位、单关节运动方向。 |
| `examples/02_cartesian_control.py` | 统一 GUI：头部、双臂笛卡尔 IK、升降柱、全向底盘。 | 用任务空间控件操作完整机器人。 |

示例 GIF：

![01 关节滑条控制](examples/assets/01_joint_control.gif)

![02 统一笛卡尔控制](examples/assets/02_cartesian_control.gif)

## Demo 01：关节滑条控制

从包根目录启动：

```bash
cd /home/lihelin/openflex/openflex_ws/src/openflex_sim_pybullet
python3 examples/01_joint_control.py
```

启动后你会看到：

1. PyBullet 窗口加载 OpenFlex 模型。
2. 右侧 PyBullet 参数面板出现多个 joint slider。
3. 拖动某个滑条，对应关节会立即运动。
4. 松开滑条后，关节保持在目标位置。

常用命令：

```bash
# 使用头颈近景相机。
python3 examples/01_joint_control.py --head-view

# 只显示内置控制器使用的关节，面板更短，更适合初学者。
python3 examples/01_joint_control.py --only-controlled

# 加载碰撞模型。
python3 examples/01_joint_control.py --collisions

# 运行 10 秒后自动退出。
python3 examples/01_joint_control.py --seconds 10

# 使用 PyBullet PD 电机动态，而不是默认的无回弹位置更新。
python3 examples/01_joint_control.py --dynamic-servo
```

推荐学习流程：

1. 先用 `--only-controlled` 启动，减少滑条数量。
2. 拖动 `openarmx_head_yaw_joint` 和 `openarmx_head_pitch_joint`，理解头部两个轴。
3. 拖动 `lift_joint`，观察升降柱运动范围。
4. 每次只拖动一个手臂关节，观察它对应机器人哪一段结构。
5. 检查头颈结构时使用 `--head-view`。

## Demo 02：统一笛卡尔控制

从包根目录启动：

```bash
cd /home/lihelin/openflex/openflex_ws/src/openflex_sim_pybullet
python3 examples/02_cartesian_control.py
```

中文界面：

```bash
python3 examples/02_cartesian_control.py --lang zh
```

英文界面：

```bash
python3 examples/02_cartesian_control.py --lang en
```

运行时也可以点击 GUI 顶部的语言按钮，在中文和英文之间切换。

### 控件布局

GUI 按机器人子系统分区：

| 区域 | 控件 | 作用 |
| --- | --- | --- |
| 头部 | pitch/yaw 滑条、居中按钮 | 控制头部俯仰和偏航两个关节。 |
| 双臂 | 左/右臂笛卡尔箭头按钮、RPY 按钮、复位按钮 | 通过 `ArmIKSolver` 控制左右手 TCP。 |
| 升降 | 升降位置滑条、复位按钮 | 控制垂直升降关节。 |
| 底盘 | 平移箭头按钮、旋转按钮 | 通过舵轮底盘 IK 控制机器人底盘运动。 |

### 手臂笛卡尔按钮

每条手臂都有一组按钮：

- `X+` / `X-`：控制 TCP 在世界坐标下前后移动。
- `Y+` / `Y-`：控制 TCP 左右移动。
- `Z+` / `Z-`：控制 TCP 上下移动。
- Roll / Pitch / Yaw：启用姿态目标时，控制末端姿态。
- Reset：把该手臂恢复到默认垂悬姿态。

常用参数：

```bash
# 启动时禁用 RPY 姿态目标，只学习 XYZ 位置控制。
python3 examples/02_cartesian_control.py --position-only

# 调整初始 TCP 附近允许移动的笛卡尔范围。
python3 examples/02_cartesian_control.py --target-radius 0.20

# 调整底盘按钮速度。
python3 examples/02_cartesian_control.py --linear-speed 0.25 --angular-speed 0.5

# 加载碰撞模型。
python3 examples/02_cartesian_control.py --collisions

# 使用 PyBullet PD 电机动态，而不是默认无回弹位置更新。
python3 examples/02_cartesian_control.py --dynamic-servo

# 不打开 GUI，做一次快速 smoke test。
python3 examples/02_cartesian_control.py --check --lang zh
```

推荐学习流程：

1. 运行 `python3 examples/02_cartesian_control.py --lang zh`。
2. 先拖动头部 pitch/yaw 滑条，确认头部两个关节方向。
3. 点击左臂 `Z-` 和 `Z+`，观察 TCP 上下移动。
4. 点击左臂 Reset，确认手臂回到垂悬姿态。
5. 对右臂重复同样操作。
6. 慢慢拖动升降柱滑条。
7. 最后再使用底盘箭头按钮，因为底盘运动会改变整机位置。
8. 初学 XYZ 控制时建议加 `--position-only`，熟悉后再使用 RPY 姿态控制。

## Python API

基础模型加载：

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

常用函数：

- `connect(gui: bool)`：连接 PyBullet，支持 GUI 或 DIRECT 模式。
- `setup_world()`：重置仿真并加载地面。
- `load_robot(fixed_base=True, enable_collisions=False)`：加载视觉模型或碰撞模型。
- `apply_pose(robot_id, pose)`：按关节名设置目标位置。
- `get_joint_infos(robot_id)`：按关节名返回索引、限位、速度和力矩信息。
- `step_demo(robot_id, sim_time)`：运行 viewer 内置演示动作。

手臂 IK：

```python
from openflex_sim_pybullet.arm_ik import ArmIKSolver

left_ik = ArmIKSolver(robot_id, "left")
position, orientation = left_ik.current_tcp_pose()
target = [position[0] + 0.05, position[1], position[2] + 0.03]
left_ik.command(target, orientation)
```

舵轮底盘 IK：

```python
from openflex_sim_pybullet.swerve_kinematics import ChassisSpeeds, SwerveDriveKinematics

kinematics = SwerveDriveKinematics()
commands = kinematics.to_joint_commands(ChassisSpeeds(vx=0.3, vy=0.1, omega=0.4))
print(commands.steering_positions)
print(commands.wheel_angular_velocities)
```

底盘控制器：

```python
from openflex_sim_pybullet.swerve_control import SwerveDriveController
from openflex_sim_pybullet.swerve_kinematics import ChassisSpeeds

controller = SwerveDriveController(robot_id)
controller.step(ChassisSpeeds(vx=0.3, vy=0.0, omega=0.2), dt=1.0 / 240.0)
```

坐标约定：机器人底盘坐标系下，`+x` 向前，`+y` 向左，正 `omega` 为逆时针旋转。

## 模型与碰撞

主要文件结构：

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

默认模型偏向可视化和交互控制。如果需要接触/碰撞检测，请使用 `--collisions` 或在 Python 中设置 `enable_collisions=True`。

碰撞模型使用简化 box collision。这样 PyBullet 加载和 step 更稳定，也能支持基础 contact 查询。如果后续需要高精度夹取接触，可以针对关键 link 制作 convex hull、VHACD mesh 或多个 primitive collision shape。

## 录制 GIF

包预览 GIF：

```bash
# 整机预览。
python3 record_gif.py --seconds 4 --fps 12 --width 480 --height 360

# 头颈近景预览。
python3 record_gif.py --head-view --seconds 3 --fps 10 --width 480 --height 480
```

本文档中的 demo GIF：

```bash
python3 examples/record_example_gifs.py
```

该命令会重新生成：

- `examples/assets/01_joint_control.gif`
- `examples/assets/02_cartesian_control.gif`

## 重新生成资源

如果源机器人描述或 mesh 资源发生变化，可以重新生成包内 URDF 和 PyBullet 友好的 OBJ mesh：

```bash
cd /home/lihelin/openflex/openflex_ws
python3 src/openflex_sim_pybullet/tools/build_assets.py
```

生成结果会写回 `src/openflex_sim_pybullet`。

## 常见问题

本包只控制当前进程中的 PyBullet 模型。即使旁边有真实机器人处于上电状态，这些 demo 也不会连接它，更不会向它发送控制指令。

PyBullet 加载时会打印大量 `No inertial data for link` warning。这些主要来自辅助 link，属于已知非致命信息，不影响 demo 运行。

如果修改代码后 GUI 看起来没有变化，请关闭旧 PyBullet 窗口并重新运行脚本。相机预设和 GUI 布局是在启动时应用的。

如果需要碰撞形状或接触查询，请加 `--collisions`。默认模型主要用于可视化。

如果手臂或头部看起来有弹性回弹，请确认没有使用 `--dynamic-servo`。默认模式使用无回弹的位置更新，更适合初学者遥操作。

## 验证

推荐检查命令：

```bash
cd /home/lihelin/openflex/openflex_ws
python3 src/openflex_sim_pybullet/check.py
python3 src/openflex_sim_pybullet/viewer.py --check --collisions
python3 src/openflex_sim_pybullet/examples/02_cartesian_control.py --check --lang zh
python3 -m compileall -q src/openflex_sim_pybullet/openflex_sim_pybullet src/openflex_sim_pybullet/examples
```
