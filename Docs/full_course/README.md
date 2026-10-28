# SLAM 完整课程仿真

本入口在 main 的在线 SLAM、拓扑绕圈、交通标志停车和 Gazebo 物理夹取基础上，将同一台移动机械臂串成课程任务。原有最小夹取入口保留。

## 当前验证状态

2026-10-28，完整课程实跑 lap13 完成：从原始起点出发、STOP停车恢复、视觉对接取物、带物行驶、红灯停车/绿灯恢复、目的箱放置、驶入停车区、等待、倒车驶出、回到起点。任务返回 `done`，完成列表为 `pick/place/park/return`，最终底盘命令归零。

- 返回验收时地图位置误差约57mm，随后静止SLAM更新后的快照约63mm；起点结构匹配得分1.0。这是本次单轮测量，不是保证精度。
- 目的箱上物块最终world位置 `(4.18162,2.49397,0.254999)` m，箱顶z=0.24m；相机后退复查也确认放置成功。
- 搬运阶段230次物理审计采样均有双指接触。STOP在区段进度0.504出现，红灯在0.501出现；绿灯视觉确认后移除。
- 此轮全程约519仿真秒，约18分钟墙钟时间；包含对接、机械臂、交通等待。箱角处仍发生过局部碰撞预检停车和恢复，之后增加全局圆包络并做专项转弯回归，不把停顿问题写成从未发生。
- 之前的dock12单站测试完成由约1.3m靠近、抓取、抬升、放回同箱和视觉确认；只作为分段回归。

原始证据位于被 Git 忽略的 `artifacts/full_course_20261028/`：`lap_attempt13.log`、`lap13_final_state.json`、`lap13_result.json`、`physics13.jsonl`、`navigation13.jsonl`、`lap13_journal.log`。整圈结果对应build12；build14的`corner14.log`验证新增圆包络下夹持物块绕箱角到达目标，双指保持接触；`voxel14_result.json`验证低于雷达的障碍物出现/移除后，两张代价地图均为 **0→100→0**，原生SLAM地图保持0。随后将全局膨胀半径增大到0.6m，以涵盖静止操作时伸展的机械臂，并整理最终界面。尚未做不同场地尺寸、不同光照或多轮成功率统计。

最终build15打开Gazebo及双RViz，完成开始任务、短距离行驶、取消归零、添加交通道具、整套复位检查；新进程组恢复初始底盘/物块位置、红灯初始色、标志隐藏、空任务记录和idle状态，旧进程组退出。结果为`gui15_reset_result.json`，截图`gui_final15.png`；当前停在初始状态，需手动点击“开始完整课程”。最终有效配置与源码校验清单见同一证据目录的`final_manifest.json`及`effective/`。

## 启动和操作

在仓库根目录新终端中执行；先关闭使用同一安装目录的旧实例再构建。

```bash
source /opt/ros/humble/setup.bash
bash scripts/prepare_course_tf2.sh  # 本机 tf2 0.25.23 的私有兼容依赖
bash scripts/build_workspace.sh
source install/$(git rev-parse --short=12 HEAD)/setup.bash
ros2 launch tony_slam full_course_test.launch.py
```

默认使用本机 ROS 域205、localhost、Gazebo master端口11387，打开 Gazebo 和两个 RViz。左侧展示代价地图、相机识别画面、机器人和动态投影轮廓；右侧展示 SLAM 原始 `/map`。左侧面板的“开始完整课程”启动任务，“取消任务”停止底盘并保留夹持，“复位整个测试”重启这一实例的仿真、控制、SLAM、任务和窗口。载物时取消不会自动张开夹爪。此入口由完整课程任务独占导航，移除点击地图发目标的工具，避免与对接/夹取竞争；普通鼠标目标导航仍使用原来的 `slam_navigation.launch.py`。

底层 `full_course.launch.py` 不含复位管理器，可用于分段诊断；支持域205/206、`gui`、`rviz`、`map_view`、`events`、`autostart`、`scene_scale_x/y`。它默认不自动行驶。`mission:=false` 配合 `robot_x/y/yaw` 只用于测试夹具初始化，不是机器人任务节点的导航输入。

## 任务和数据流

任务顺序：起点 → 左侧STOP → 下边沿取物 → 右侧红绿灯 → 上方放物 → 识别停车区 → 驶入、等待2秒、倒车驶出 → 绕过停车区上侧墙 → 起点。

- `config/topological_route.yaml` 仍只描述四个左转拐角及回到观测起点，任务不读取场地的绝对尺寸或 Gazebo 实体位姿。
- `full_course_mission.py` 继承原拓扑任务，复用 SLAM地图、TF、经过过滤的激光、连续局部目标和 Nav2 行为树。在第2条转角后的边寻找黄色物块；第3个转角后寻找放置箱。实际对接目标来自相机。
- `course_rgbd.py` 使用 OpenCV HSV 找黄色物块和棕色箱面，将同步深度用 CameraInfo 内参反投影，并按采集时刻TF转到机器人/odom坐标。观测通过 `/course/observations` 发布；不会用 `/get_entity_state` 替代视觉定位。
- 深度点云经机器人自身几何和已夹物块屏蔽后，以 `/course/depth/obstacles` 接入 Nav2 官方 VoxelLayer。激光仍走原来的交通标志过滤 → `/scan_slam` → slam_toolbox；深度点云不写进2D SLAM地图。
- `course_manipulation.py` 调用 MoveIt 的 IK、碰撞检查、OMPL规划和 ExecuteTrajectory；通过两个官方 GripperCommand effort控制器夹取。Gazebo仍按摩擦/接触模拟自由物块；MoveIt attached object仅用于规划负载碰撞。
- `course_robot_state.py` 合并轮子与机械臂关节反馈，根据当前碰撞几何和负载实时计算二维凸包，更新局部代价地图的实际投影footprint。Smac 2D只做半径碰撞搜索，因此全局代价地图使用该投影的外接圆包络，确保规划路径为机械臂和负载留足转向空间。空载收拢半径约0.237m，载物约0.249m，另有代价地图0.01m padding。
- `/course/control` 决定底盘由 Nav2、低速对接还是停车状态控制；所有速度仍经过原有 `traffic_velocity_gate`，STOP/红灯和超时停车优先。

取物状态：停止导航并等待底盘静止 → 视觉对接 → 张开、接近、夹紧 → 检查双指接触 → MoveIt附着 → 抬升50mm → 收拢 → 后退 → 恢复导航。丢失持续夹持接触会停下任务。

放置状态：视觉对接 → 将目的箱加入规划场景 → 接近箱顶 → 放下、张开 → 规划场景解除附着 → 收臂 → 底盘后退180mm → 相机确认物块位于箱顶。放置附近允许物块接触支撑箱，机械臂与车身的碰撞检查保持开启。

停车区域从已观测栅格中寻找两条平行侧壁与封闭后壁形成的U形区域。入口/内部目标均需可通行检查；不使用图片像素或场景固定坐标作为停车导航目标。进入后等待2秒，按观测入口方向倒车退出，随后以本次观测到的起点为Nav2目标，绕过停车区北侧墙返回并核对原起点结构；不再折返到放物箱。完整课程前三个外圈拐角用于识别任务顺序，停车后由已建地图规划回起点。

## 配置

任务参数在 `config/full_course.yaml`；Nav2完整参数由基础 `config/nav2_slam.yaml` 和 `full_course.launch.py` 的覆盖项在启动时生成。最终文件保存在 `/tmp/tony_full_course_*/nav2.yaml`，便于审查。

| 项目 | 设置 |
|---|---|
| 箱子 XYZ | 0.15 × 0.20 × 0.22 m |
| 物块 | 黄色，30 mm正方体，10 g，摩擦系数1.2 |
| 仿真夹具位置 | Pick箱world `(3.70,-3.02,0.13)`；Place箱 `(4.19,2.55,0.13)`、yaw=π/2 |
| 物块初始位置 | Pick箱中心前方50mm，world z=0.255 m；课程地面顶面z=0.020 m |
| 导航速度上限 | 线速度0.12 m/s、角速度0.45 rad/s；沿用RPP和OPEN_LOOP smoother |
| 膨胀层 | 全局0.60m、局部0.30m，cost_scaling_factor=5；全局需要覆盖手臂暂时伸展的圆包络，导航仍只在收臂后恢复 |
| 视觉搜索距离 / 对接距离 | 1.6 m / 物块中心前方0.30 m |
| 对接速度 / 角速度 | 最大0.045 m/s / 0.20 rad/s |
| 对接位置容差 | 前后8 mm、左右6 mm，连续3次 |
| 对接后退 | 0.18 m，0.035 m/s |
| 机械臂携带姿态 | waist/shoulder/elbow/wrist_angle = `[0,-0.3,1.5,-1.2]` rad |
| 手指目标 | 张开±0.037m、夹紧目标±0.0215m，最大1 N/指 |
| 机械臂规划 | RRTConnect，5s规划，5次尝试，速度/加速度缩放0.12 |
| VoxelLayer | 高度0–0.8m，16层，每层0.05m；XY分辨率继承代价地图 |
| 深度障碍标记 | 0.04–0.35m高、0.08–3.0m距离，mark_threshold=0 |
| 深度射线清除 | 输入允许-10–10m高、0.05–3.5m距离；包含地面端点用于清除，不将地面标记为障碍 |
| 相机 | 本入口320×240 RGB-D，原80°水平视场；名义15Hz |
| 点云采样 | 代价地图每3个像素采样一次，物体定位使用完整分辨率ROI，最大深度10m；3.5m外的有效端点也保留，清除射线按3.5m截断 |
| 黄色HSV | H20–38、S100–255、V70–255 |
| 激光近界 | 本移动机械臂入口0.20m，隔离车体内的仿真近距回波 |
| 移动机械臂控制周期 | controller_manager 1000Hz，关节状态100Hz；不修改最小固定底盘演示的250Hz |
| 移动机械臂位置PID | P=[100,200,100,50]、I=0、D=[0.1,0.2,0.1,0.05]，顺序为waist/shoulder/elbow/wrist_angle |
| 仿真步长 / 速度 | 0.001s，ODE100迭代，更新上限500Hz，约0.5倍实时，以保证软件渲染下传感器同步 |

箱/物块位置只由 `tony_slam_arm/course_scene.py` 构造仿真夹具，任务代码不导入该模块。场地缩放仅改变夹具位置，物块、箱和机器人保持实际尺寸。缩放能力不等于已验证任意尺寸下成功。

## TF 兼容依赖

当前系统安装 tf2/tf2_ros 0.25.23。完整运行发现 Nav2 私有TF缓存停在旧时间，而其它节点继续收到TF；UDP对照不能解决。切换官方0.25.20私有库后，同一场景通过原先卡住的首个拐角和STOP恢复。症状与 [geometry2 #995](https://github.com/ros2/geometry2/issues/995) 和 [#992](https://github.com/ros2/geometry2/issues/992) 报告的 MessageFilter 锁顺序回归一致；未取得本次进程GDB栈，不把上游分析冒充本机栈证据。

`prepare_course_tf2.sh` 下载官方标签0.25.20并校验SHA256，只构建tf2和tf2_ros到 `~/.cache/tony_slam/geometry2-0.25.20`。不修改 `/opt/ros`、不全局导出环境。完整课程启动检测到受影响版本时，仅给该启动链添加库路径；缺少兼容库则明确报错。可通过 `TONY_TF2_COMPAT_ROOT` 指定缓存目录。源码归档SHA256：`19e2b705e0df2b5a393e6f52e61f39a38c0d2c020c4c1196fa1479ed08f0215a`。私有版本仍是较早上游版本，后续升级系统TF前应重新执行课程回归。

完整课程额外检查局部代价地图发布的机器人轮廓时间：仿真时延和接收间隔均不得超过0.7秒。过期则底盘门控停车，不能只凭进程仍存活判断控制状态正常。

## 接口与限制

- `/mission/start`、`/mission/cancel`：完整任务控制，Trigger。
- `/course/state`、`/course/arm_state`、`/course/observations`：阶段、夹持状态、视觉结果，String承载JSON。
- `/course/arm/pick`、`place`、`stow`、`cancel`、`confirm_place`：机械臂阶段接口，Trigger；通常由任务调用。
- `/course/target`：从视觉冻结的对接站观测，odom坐标。
- `/robot_joint_states`：八个活动关节的统一反馈；轮子不由机械臂ros2_control接管。
- `/cmd_vel`：最终底盘命令；显式绑定Gazebo底盘驱动，避免机械臂`/px100`命名空间改变订阅路径。

目前物块与箱子采用颜色和已知尺寸识别，适用于此课程仿真，不是任意物体抓取。二维SLAM在激光高度看不到箱子/物块，它们由深度体素层供导航避障；这不会把三维地图加入SLAM位姿图。相机视野以外的低障碍没有凭空观测能力。

四自由度机械臂对抓取姿态有限制，先将底盘正对工作站再操作。没有调用Gazebo真值控制搬运、固定物块、或通过删除机器人碰撞体使动作通过。

MoveIt环境碰撞来自观测到的箱子、物块及SLAM墙体栅格的立体化，并保留全车自碰撞模型；当前未接任意场景的OctoMap传感器插件。启动日志中相关“没有3D sensor plugin”提示对应这一配置，不表示Nav2深度体素层未启动。

## 开发中发现的问题

1. 机械臂插件使用 `/px100` 命名空间，令未显式指定底盘输入的驱动订阅错了话题；已给底盘与轮状态指定绝对接口。
2. 最初向后折叠的携带姿态碰到传感器塔；通过MoveIt碰撞检查选取向前收拢姿态，未添加自碰撞豁免。
3. 近距离只看到箱/物块顶面，按正面半尺寸补偿会产生偏移；区分顶面观测，并使用实测箱顶高度。
4. 小物块远处只有几个像素，代价点云降采样不能复用于目标定位：目标ROI使用全分辨率深度。相机数据先于对应TF到达；选择队列中已有采集时刻TF的帧，仍使用该帧时间，不以最新TF代替。
5. 近距离放置完立即看物块，可能落在画面下缘；先收臂后退，再确认放置。
6. 深度点云的同一高度过滤会同时影响marking和clearing，因此拆分两个官方观察源，保留地面清除射线。
7. 软件渲染负担导致RGB-D频率降低、激光同步丢帧；降低本入口相机分辨率，并限制仿真推进速度。
8. 原视觉健康检查将“黑墙填满画面”当作相机故障；本入口仅在同步、有效深度证实近处墙面时接受这种低纹理帧。

9. 固定底盘演示中的较大D增益搬到可移动车体后产生关节/底盘抖动，影响IMU；本入口将控制周期设为1kHz、D减为原来的十分之一，保留P和关节限制。静止对照明显改善，lap13实际搬运中保持双指接触。
10. 上游TF 0.25.23的等待锁回归会让Nav2使用陈旧定位，采用上一节的私有兼容依赖并增加新鲜度门控。

11. Smac 2D的半径搜索不会直接检查突出手臂的多边形转角；RPP会在局部检查时停车重规划。全局改用动态投影的外接圆，局部仍使用原多边形，避免上游路径过分贴近箱角。

## 回归检查

```bash
source /opt/ros/humble/setup.bash
source install/$(git rev-parse --short=12 HEAD)/setup.bash
python3 -m unittest discover -s tests -p 'test_full_course.py' -v
ROS_DOMAIN_ID=208 ROS_LOCALHOST_ONLY=1 python3 -m unittest discover -s tests -p 'test_full_course_control.py' -v
python3 -m unittest discover -s tests -p 'test_gazebo_pick_description.py' -v
```

上述离线测试覆盖黄色不触发交通标志、移动模型关节控制归属、自由物块、实际关节投影和停车区可通行检查。它们不能代替Gazebo完整课程验收。
