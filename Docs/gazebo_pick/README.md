# Gazebo 机械臂夹取最小仿真

本版本验证固定场景下的“张开 → 接近 → 夹紧 → 抬升 → 保持”。机器人底盘和箱子的位置固定，只有机械臂四个关节和两个手指运动。物块受重力、接触和摩擦作用，由夹爪实际夹持。

本文对应本目录随附的源码和配置。尺寸、关节目标、控制参数改变后，需要重新验证，不能仅凭此前的通过结果判断新配置可用。

## 1. 环境与文件入口

已验证环境：ROS 2 Humble、Gazebo Classic 11.10.2、MoveIt 2.5.10、gazebo_ros2_control 0.4.10、controller_manager 2.54.3、gripper_controllers 2.54.1。这里使用 Gazebo Classic，不是新版 Gazebo Sim。

依赖由根目录 `package.xml` 声明；在原有 MoveIt/ros2_control 环境上，物理演示还需要 `gazebo_ros2_control` 和 `gripper_controllers`。构建和启动前使用已安装这些依赖的环境。

| 文件 | 职责 |
|---|---|
| [config/pick_demo.yaml](../../config/pick_demo.yaml) | 箱子、物块、初始关节、三段目标和验收参数 |
| [config/moveit/gazebo_pick_controllers.yaml](../../config/moveit/gazebo_pick_controllers.yaml) | 四个控制器、夹爪 PD 和力上限 |
| [launch/gazebo_pick_demo.launch.py](../../launch/gazebo_pick_demo.launch.py) | 生成运行模型，启动 Gazebo、MoveIt、控制器和任务 |
| [tony_slam_arm/gazebo_pick.py](../../tony_slam_arm/gazebo_pick.py) | 派生 Gazebo 描述、底盘固定、接触传感器和世界参数 |
| [scripts/gazebo_pick_task.py](../../scripts/gazebo_pick_task.py) | 动作顺序、规划场景、执行和物理验收 |
| [tests/test_gazebo_pick_description.py](../../tests/test_gazebo_pick_description.py) | 硬件接口、运动关节、碰撞几何和自由物块检查 |
| [urdf/robot.urdf](../../urdf/robot.urdf) / [robot.srdf](../../urdf/robot.srdf) | 共用机器人几何、关节限位和语义描述 |

没有新增一份手工维护的完整机器人 URDF。启动时从共用描述派生运行模型，保留碰撞几何，将非机械臂关节固定，并在 SDF 中用固定关节将底盘连接到 world。生成文件位于 `/tmp/tony_pick_*`。

## 2. 构建、启动与复位

在仓库根目录的新终端中执行。若已有实例使用当前安装目录，先退出该实例，再构建；安装目录按当前 Git 提交编号生成。

```bash
source /opt/ros/humble/setup.bash
bash scripts/build_workspace.sh
source install/$(git rev-parse --short=12 HEAD)/setup.bash
ros2 launch tony_slam gazebo_pick_demo.launch.py
```

默认打开 Gazebo，并在控制器就绪后自动完成一次夹取。成功后继续保持夹紧，便于观察。此 launch 不启动导航、底盘驱动、Servo 或 RViz；原有 RViz Mock 演示是另一个入口。

| Launch 参数 | 默认值 | 说明 |
|---|---|---|
| `gui` | `true` | `false` 时只运行后台仿真 |
| `auto_pick` | `true` | `false` 时等待 start 服务 |
| `domain_id` | `203` | 只接受 203 或 204；子进程强制 `ROS_LOCALHOST_ONLY=1` |
| `master_uri` | `http://127.0.0.1:11385` | Gazebo Classic master 地址 |
| `report_file` | `/tmp/tony_pick_result.json` | 单次任务结果 JSON；重复使用同一路径会覆盖报告 |

需要手动开始时，启动：

```bash
ros2 launch tony_slam gazebo_pick_demo.launch.py auto_pick:=false
```

另一个已 source ROS 的终端执行：

```bash
ROS_DOMAIN_ID=203 ROS_LOCALHOST_ONLY=1 ros2 service call /pick_demo/start std_srvs/srv/Trigger '{}'
```

域设置应用于 launch 子进程，不会改变调用终端的环境。CLI 客户端必须使用相同域。若使用 204，将上述命令中的 203 相应替换。并行实例还需要不同的 `master_uri`，例如域204配端口11386。

**重新演示：** 在启动终端按 Ctrl+C 结束整套 launch，等进程退出后重新启动。任务每次启动只执行一次，完成或失败后不能用 start 服务重跑。Gazebo 的 Reset 按钮不会同步重置任务状态和控制器，因此不要用它代替完整重启。

此前验收由本机临时用户服务 `tony-pick-check.service` 和 `tony-pick-viewer.service` 运行，使用域204/端口11386。如果这两个服务仍在运行，可用下面的命令关闭该实例；普通终端启动不依赖这些服务：

```bash
systemctl --user stop tony-pick-viewer.service tony-pick-check.service
```

## 3. 场景尺寸与坐标

长度单位为米，角度为弧度，质量为千克。world 的地面高度为 z=0，机器人朝向机械臂的一侧为 +X。以下箱子和物块坐标均为 world 中心坐标。

| 项目 | 当前配置 |
|---|---|
| 机器人底座位置 | `(0, 0, -0.0022)`，固定 |
| 箱体尺寸 XYZ | `(0.15, 0.20, 0.22)`，静态 |
| 箱体中心 | `(0.35, 0, 0.11)` |
| 箱体顶面 / 靠机器人一侧 | z=0.22 / x=0.275 |
| 物块边长 / 质量 | 0.03 / 0.01（30 mm / 10 g） |
| 物块初始中心 | `(0.30, 0, 0.235)`，底面位于箱顶 |
| 摩擦参数 `mu`、`mu2` | 1.2 |
| 重力 | `(0, 0, -9.81)` m/s² |
| 地面尺寸 | 2 × 2 × 0.02，顶面 z=0 |

箱子保持静态；物块为具有惯性、质量和碰撞体的自由刚体，没有连接夹爪的 Gazebo 固定关节或附着插件。任务没有通过设置物块位姿搬运物块。

## 4. 关节目标与 MoveIt 规划

当前演示使用为上述固定几何编排的关节目标，运行时由 MoveIt OMPL 的 RRTConnect 规划路径并检查碰撞；它不根据相机自动生成抓取位姿。

关节顺序为 `waist / shoulder / elbow / wrist_angle`：

| 状态 | 四个关节目标（rad） |
|---|---|
| 初始 | `[0, 0.4, -0.4, 0]` |
| `pregrasp` 接近 | `[0, -0.176262964, 1.22919612, -1.05293316]` |
| `grasp` 夹取 | `[0, 0.112615889, 0.777799656, -0.890415545]` |
| `lift` 抬升 | `[0, -0.18476275, 0.56407268, -0.37930992]` |

目标编排考虑了 `ee_gripper_link` 与实际指尖接触中心约 12.5 mm 的前后偏移。修改箱子、物块位置或指尖模型时，需同时重新确定这三段目标；只改场景尺寸不会自动适配轨迹。

- 规划组：`arm`；每段规划时间 5 s，尝试次数 5，目标关节容差 ±0.002 rad。
- 速度和加速度缩放均为 0.12。
- 加载共用 `config/moveit/` 中的运动学、关节限位、OMPL 和执行配置；KDL 设置为 position-only IK，但本任务实际提交的是关节目标。
- launch 将 MoveIt 的 `trajectory_execution.allowed_start_tolerance` 覆盖为 0.03 rad；共用 YAML 内的 0.001 不是本演示最终生效值。
- 夹爪由任务直接调用两个 `GripperCommand` action。共用 MoveIt 控制器 YAML 中的 `px100/gripper_controller` 是原有配置项，本场景没有启动这个 JTC，也没有验证通过 MoveIt 的 hand 组执行夹爪动作。

任务顺序：等待物理控制器 → 将箱子和物块加入规划场景 → 张开 → 接近 → 允许物块与两指接触 → 到达夹取位置 → 夹紧 → 确认双指实际接触 → 在 MoveIt 规划场景中附着物块 → 抬升 → 检查保持结果。

**MoveIt 的附着仅供规划器检查随动负载的碰撞，不会改变 Gazebo 中物块的自由刚体状态。** 接触豁免仅限物块与两个手指，没有全局关闭物块与机器人或箱子的碰撞检查。

## 5. ros2_control 与夹持力

硬件插件为 `gazebo_ros2_control/GazeboSystem`，组件名 `GazeboPickSystem`，管理器 `/px100/controller_manager`，更新频率 250 Hz。启动四个控制器：

| 控制器 | 类型 / 职责 |
|---|---|
| `joint_state_broadcaster` | 发布六个关节的位置、速度和 effort |
| `arm_controller` | JointTrajectoryController，四臂关节 position 命令 |
| `left_gripper` | effort GripperActionController，左手指 |
| `right_gripper` | effort GripperActionController，右手指 |

手臂采用 GazeboSystem 的 `position_pid`，将目标位置误差转为物理力矩。P/D 分别为 waist=100/1、shoulder=200/2、elbow=100/1、wrist_angle=50/0.5；I=0，积分上下界均显式设置为0。JTC 路径容差0.15 rad、终点容差0.015 rad、目标时间容差3 s。

两个手指独立接受 effort 命令，运行描述移除了右指的 kinematic mimic，避免用强制位置同步代替接触物理。左指张开目标 +0.037 m、夹紧目标 +0.0215 m；右指取相反数。关节坐标的两倍不等于实际指尖净开口，需考虑指尖几何偏移。

| 手指参数 | 当前值 |
|---|---|
| P / I / D | 1000 / 0 / 5 |
| 每侧 `max_effort` | 1 N |
| 位置容差 | 0.0005 m |
| 允许堵转完成 `allow_stalling` | true |
| 堵转速度阈值 | 0.005 m/s |
| 堵转持续时间 | 0.5 s |

当前控制规律为：

```text
F = clip(1000 × (q_target - q) - 5 × q_dot, -F_max, +F_max)
F_max = 1 N / 手指
```

夹紧目标位于物块几何接触开度以内。接触后剩余位置误差维持向内驱动力，动作返回成功后控制器仍继续施力。`stalled=true, reached_goal=false` 可以是正常夹持结果，但堵转本身不证明抓取成功，任务还检查实际接触。

这属于位置反馈生成有界力，不是测力恒力闭环。接触传感器仅用于验收，未用于调节驱动力；1 N 是每指上限，不保证一直输出1 N，也不等于物块受到2 N的向上合力。物块依靠摩擦承受重力。

`pick_demo.yaml` 的 `gripper.max_effort` 作为每次 action 的命令传入；控制器 YAML 同时有默认 `max_effort`。修改夹持力时应核对两处，实际动作使用任务发出的值。

## 6. 接触物理、接口和验收

ODE 步长0.001 s，目标实时更新频率1000 Hz，Quick solver 迭代100次。手指接触设置 `kp=10000`、`kd=20`、`max_vel=0.01`、`min_depth=0.0001`，每侧接触传感器100 Hz。这些设置在 `tony_slam_arm/gazebo_pick.py`，不是 ROS 动态参数。

| ROS 接口 | 类型 / 用途 |
|---|---|
| `/pick_demo/start` | `std_srvs/srv/Trigger`，请求单次任务 |
| `/pick_demo/status` | `std_msgs/msg/String`，任务阶段，transient-local |
| `/pick_demo/left_contacts`、`/pick_demo/right_contacts` | `gazebo_msgs/msg/ContactsState`，两指接触 |
| `/pick_demo/get_entity_state` | `gazebo_msgs/srv/GetEntityState`，读取物块、箱子和底盘实际状态 |
| `/px100/joint_states` | `sensor_msgs/msg/JointState` |
| `/px100/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| `/px100/left_gripper/gripper_cmd`、`/px100/right_gripper/gripper_cmd` | `control_msgs/action/GripperCommand` |

成功要求：

1. 接近、夹取、抬升三段 MoveIt 规划与执行均成功。
2. 抬升前，两侧接触消息均包含实际物块。
3. 保持窗口内物块中心相对初始高度始终至少升高35 mm。
4. 保持窗口为5个仿真秒，采样首末覆盖允许0.3 s容差；墙钟超时60 s。
5. 保持采样中双侧同时接触比例至少80%。
6. 底盘位置相对初始漂移不超过0.1 mm。

2026-10-28 的已通过结果：最小抬升48.73 mm，58个保持采样，双侧接触比例100%，底盘漂移约2.12e-10 m。几分钟后的单独复查中仍抬升48.43 mm，双指接触持续。这是一次已记录运行及其延时复查，不代表完成了多轮成功率统计。

可在仓库根目录执行离线模型检查（不启动仿真）：

```bash
python3 -m unittest discover -s tests -p 'test_gazebo_pick_description.py' -v
```

物理复测示例（先结束已有相同域/端口实例）：

```bash
ros2 launch tony_slam gazebo_pick_demo.launch.py gui:=false report_file:=/tmp/tony_pick_result.json
```

任务结束后检查报告中的 `success`、`error`（失败时）、`minimum_cube_z`、`initial_cube_z`、`bilateral_contact_ratio`、`base_drift` 和 `hold_samples`。保持成功后 launch 仍会运行，需手动结束。

## 7. 已知限制与后续边界

- 当前只支持上述固定几何、单物块、单次夹取悬空；不包含视觉定位、放置、任意位姿抓取或移动底盘协同。
- 本演示未实现 `Present Load`，也没有声称能模拟真实舵机的负载百分比。后续实车需重新核对舵机、驱动接口、开度映射与夹紧强度；不能直接照搬仿真的每指1 N。
- 最小场景不提供 RViz 的抓取操作面板；原有 Mock/Servo 界面与本场景使用不同控制链。
- GUI 渲染慢不等于物理验收失败；判断保持时间使用仿真时钟。若仿真暂停或严重变慢，任务可能因墙钟超时失败。
- 物理夹持对碰撞几何、接触刚度、摩擦、质量及闭合目标敏感；修改后应重新执行完整物理验收。

## 8. Git 保存范围

本文、根 README 入口、源码、配置、launch、测试和依赖声明应随本版一起提交。本文不是运行日志，不放入已忽略的 `Docs/context/`。

原始报告、截图、构建输出和调试日志留在已忽略的 `artifacts/`、`build/`、`install/`、`log/`。本机已有证据位于 `artifacts/gazebo_pick_20261028/`，包含 `headless_result.json`、`extended_hold_audit.json`、`manifest.json` 和运行描述；它们不随 Git 分发，复现时应生成新的报告。
