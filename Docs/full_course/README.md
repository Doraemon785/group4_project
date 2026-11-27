# SLAM 完整课程仿真

本入口在 main 的在线 SLAM、拓扑绕圈、交通标志停车和 Gazebo 物理夹取基础上，将同一台移动机械臂串成课程任务。原有最小夹取入口保留。

## 三障碍场地

`full_course_test.launch.py` 默认使用三障碍场地。任务从激活时的位姿出发，沿北边取物、在西北和西南转弯、沿南边放物、再经东南和东北返回观测到的起点。四个转角和取放所在路段由 `config/field_topological_route.yaml` 定义。拓扑层利用实测墙体、激光及 TF 选择目的地，Nav2 规划到达路径。 发送导航目标前，语义层检查停车包络覆盖的 SLAM /map 栅格全部为自由（0），并核对车中心在 Nav2 全局图中可通行。沿边前进时，车中心从当前已观测墙段的前端退回至少一个当前包络半径；SLAM 自由空间须同时容纳请求位置及规划栅格中心处的包络。终点失效时取消旧动作，待它结束再沿同一任务路段选点。Nav2 拒收或中止导航时排除该格重选；没有合格目标就等待。

加载工作区后，通过同一个入口打开 Gazebo、RViz 和完整课程。默认停在起点，点击 RViz 的“开始完整课程”即可出发。

```bash
ros2 launch tony_slam full_course_test.launch.py
```

完整课程默认使用 `arm_execution:=sparse_jtc`。取物与放置仍通过 MoveIt 规划和执行。四轴轨迹进入 `/arm_sparse_jtc/follow_joint_trajectory`，保留原轨迹的第 0、3、6… 号点及终点，原时间戳随整条稀疏轨迹一起交给 `/px100/arm_controller/follow_joint_trajectory`。Gazebo 的 JTC 按原配置进行插值，执行器转发 JTC 的反馈、取消和结果。夹爪与云台分别使用各自的控制器。使用 `arm_execution:=direct_jtc` 可对照原始完整轨迹执行，RViz 复位会沿用启动时的选项。

本节启动入口是本地仿真。共享执行器也可接到现有的真机 JTC 调试入口。四轴位置 PID 保存和恢复在真机 SDK 侧进行。[真机调试入口](../arm_real/README.md)

首次启动和面板复位都先让 Gazebo 暂停。启动程序配置所有关节控制器，用单个物理步完成整组激活，回读机械臂的目标与实际关节角，再由 MoveIt 检查实际起姿。全部通过后才恢复连续仿真并启动 SLAM、Nav2、视觉和课程任务。启动失败时 launch 记录具体错误并结束本轮。启动阶段的控制器客户端使用本机回环 UDP；正常行驶和机械臂动作沿用各自的 ROS 通信配置。

使用 Gazebo Classic 11.10.2 时，首次构建从 Gazebo 官方仓库获取该版本源码并核对 SHA-256，为课程的 `gzserver` 构建带连接注销修复的 `libgazebo.so.11`。离线构建可通过 `--cmake-args -DFETCHCONTENT_SOURCE_DIR_COURSE_GAZEBO_CLASSIC=/path/to/gazebo-classic` 指向同版本源码根目录。运行时若仿真服务器异常退出，RViz 的课程面板显示退出状态，可通过复位按钮重开本轮。

拓扑层从当前 SLAM 地图识别下一处转角。转角尚未入图时，选该路段已观测边界末端附近的空闲目标。每次提交一个固定的 `NavigateToPose`；收到 Nav2 成功结果后才确认转角。行驶途中由 `config/field/station_navigation.xml` 每秒向同一个 GridBased 规划器重新请求路径。全局规划失败时该导航动作结束。交通解锁后继续同一目标。识别到工位时，任务移交给视觉精对接；最后一个转角完成后直接将已记录起点交给 Nav2。

三障碍课程使用一张车中心禁行图。SLAM、激光和原生全局膨胀层的已知正代价格先按整车外接圆半径向外扩展。随后叠加碗的全局 keepout 掩码。该掩码的半径为观测碗半径（最小 7.75 cm）＋5 cm＋实测整车外接圆半径，随机械臂和载荷轮廓更新。整车半径以 base_link 为圆心，包含 Nav2 的 1 cm footprint_padding。语义层通过 /global_costmap/costmap_raw 检查目的地，课程插件 `tony_slam/StrictSmac2D` 在同一张全局图上使用 Humble Smac2D 做八邻域搜索。每次斜走要求两侧的正交邻格都可通行，平滑后的路点保留在各自搜索到的格内。插件首次构建从 ROS 发布仓库取得 SHA-256 锁定的 1.1.20 源码。离线构建可传 `-DFETCHCONTENT_SOURCE_DIR_COURSE_SMAC_UPSTREAM=/path/to/nav2_smac_planner` 指向该版本的包源码。RViz 的 Global Bowl Keepout 显示碗的全局掩码。局部 keepout 只标碗本体，RPP 使用局部足迹检查前方运动。

云台 RGB-D 用 OpenCV 识别 AprilTag 36h11 ID 2。常规全图解码失败时，在黄色工件顶面查找四边形，将斜视图校正到正面，用 ECC 精配准后重新按完整字典解码。将通过解码的四角逆映射回原图，再与同一时刻的深度和 TF 配准。任务用标签四角、深度和采集时刻的 TF 计算工件在 `odom` 下的位置及朝向。机器人从收臂位出发。行驶中识别到标签后，底盘和云台继续对接，机械臂保持收拢。底盘停稳后，MoveIt 从实测关节角规划预抓取。停车预对齐、原地调平和对齐复核期间，相机继续跟踪标签。夹爪开始前伸后云台保持角度，抬升结束后回正。取物对接沿工件一面法向，中心距设为 344 mm。目标出画后使用最近一次有效的 odom 工位位姿和当前底盘 TF 继续对接，底盘速度由前视点方向及剩余纵向距离决定。每条对接指令继续通过局部代价地图检查。左侧 RViz 的 `Pickup Camera` 显示云台画面。[OpenCV PnP](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)

正常通行时，`/scan` 每帧原样送到 `/scan_slam`。交通状态中的 STOP 锁定或红灯等待生效时，只剔除投影落在相应类别掩膜内且深度一致的回波。同步不成功时保留原始扫描。底盘对接使用最近收到的局部代价地图检查整车轮廓扫过的区域，直到下一张地图替换它；首张图到达前保持停车。

外圈行驶由激光、SLAM 和 Nav2 引导。相机后台识别交通信号和工位；空观测或观测断流都允许继续导航。识别到的碗通过 Keepout 标记，原始深度点云可在 RViz 查看。放物对准深度拟合出的碗顶中心，直径 155 mm、高 56 mm，仿真对接中心距为 325 mm。黑色胶带矩形辅助寻找碗，碗出画后保留最后一次有效观测。参数见 `config/field_task.yaml`。

STOP 和红绿球独立于路段进度，可以由左侧面板反复放置与移除。STOP 在有效相机帧中出现时拦截底盘速度，消失后恢复；红灯停车保持到识别绿灯。下文的旧场地和已验收结果对应 `legacy_scene:=true`。

三障碍课程的 MoveIt 规划模型在底盘圆柱侧面、顶面和底面各留 2 mm 余量，由 `arm.chassis_planning_margin` 配置。Gazebo 使用原始物理尺寸。

对接后底盘保持静止。根据标签估计的板面和工件 CAD，`course_manipulation` 在 MoveIt 中建立距上下板前沿 3 mm 的临时禁入体。以实测关节角为起点，计算四轴逆解并用 RRTConnect 规划预对齐。先在当前场景的私有副本中试算各候选的完整水平前伸，仅在副本移除该禁入体。机器人、碗、工件和墙体继续参与检查。执行预对齐时用关节反馈复查整臂最前点。

在工位，`course_gimbal` 对每一份有效的标签观测，用同步深度确定工件中心和朝向。在同一图像时间戳查询 `base_link` 到左指、右指和末端工具坐标系（TCP）的 TF，将两侧夹指的 CAD 凸包分别变换到 `base_link`。这些 TF 来自关节位置反馈。节点通过 `/course/grasp_observation` 把工件位姿、两指几何、TCP 原点和工具轴作为同一份观测交给机械臂。RGB-D 指缘匹配只用于可选的调试叠图。即使夹指被挡住，只要工件标签和对应时刻的 TF 可用，仍可计算对齐。

每次预对齐或视觉修正结束后，先从实际姿态检查双指直插净空。`course_manipulation` 读取动作结束后的新观测，检查沿水平前伸方向的横向偏差、夹指高度、中柱两侧和上下板净空，以及夹指与前沿的距离。横向容差为当前双指内侧净距的一半减 5 mm（工件中柱半宽），沿底盘预计直插方向检查从起点到终点的两侧净空。上下板净空各至少 1.5 mm；高度偏差用于计算修正量。净空满足时，底盘直行，机械臂保持当前姿态。需要修正时，机械臂在前沿外移动，再用标签和 TF 复核。底盘插入后，向左右夹指分别发送 +0.009 m、−0.009 m 的位置命令。控制器接收后立即进入抬升流程，接触反馈仅供取物和运输观察。云台回正后，机械臂把工件收至底盘圆周内的运输姿态，再退出工位。参数见 `config/field_task.yaml`。[MoveIt 2 笛卡尔路径服务](https://moveit.picknik.ai/humble/api/html/cartesian__path__service__capability_8cpp_source.html)

当前三障碍课程按执行结果交接。底盘第一次进入工位的纵向和横向目标范围就下发零速，收到静止反馈及目标接收确认后立即开始取放。取物按物块选定侧面的法线对接。底盘完成前插后，在闭爪前记录车心到取物台中心的实测水平距离和四个关节角，抬升后再记录抬升关节角。到圆形置物台时从当前接近方向对准圆心，目标半径沿用所持工件的取物记录，径向误差按 docking_tolerance（8 mm）判断。航向误差参与连续转向控制。课程阶段、工件观测和机械臂动作均可以等待实际结果，期间操作员可以取消。放物接近期间，固定 RGB-D 提供目标碗顶中心，云台深度图对同一碗重新拟合并修正画面偏差。看不到碗时按 odom 中最近的碗顶中心继续瞄准。置物对接完成时保存最后的碗观测，云台结束跟踪。机械臂将本次取物实际下发并完成的两段关节轨迹逐点倒放：先从运输姿态回到抬升姿态，再沿抬升路径降回抓取位置。放置过程沿用原分段时长，不再用碗的视觉坐标修正夹爪目标。张爪后底盘直退 150 mm，停车后空爪回撤、收起，课程继续返航；不检查工件落点或手指接触。这段后退取代原有收臂后的退站动作。缺少反馈时面板显示当前阶段，传感器掉线时底盘保持停车。

外圈 Nav2 使用 Humble 的 PositionGoalChecker，工位采用实测平移误差判断停车位置。三障碍课程的进度检查器允许停车等待交通信号。机械臂和云台的 JTC 以动作结果交接，夹爪闭合时可在控制器仍维持夹持力的情况下收到接触结果。轨迹保留速度和加速度约束；MoveIt 的 IK 与路径搜索保留各自的求解预算。[Nav2 PositionGoalChecker](https://api.nav2.org/nav2-humble/html/classnav2__controller_1_1PositionGoalChecker.html) · [Humble JTC 容差处理](https://github.com/ros-controls/ros2_controllers/blob/humble/joint_trajectory_controller/include/joint_trajectory_controller/tolerances.hpp)

较早的工位试验从原收臂位开始预对齐时，夹爪横梁与下俯的相机碰撞体重叠约 4.55 mm。当前准备姿态的仿真关节目标和云台回正参数见 `config/field_task.yaml`。

历史上的双指图像匹配版 Gazebo 工位复测从约 0.66 m 起步。底盘到站、预对齐和原地调平均已完成。调平后抽查的 24 帧全部只匹配到右指，任务在等同帧双指证据。取物执行阶段已超过 129 仿真秒，错误字段为空。本轮未前伸、未闭合夹爪。记录见 `artifacts/field_event_sequence/station_result.json`。

旧版从距取物工位约 0.66 m 处启动的行驶准备试验中，肘关节转动 18.2°，同期底盘净前进约 2.6 mm。任务随后在视觉对接阶段超时，最后一次视觉中心距约 348.2 mm，目标 344 mm。该轮未进入夹取。停稳取物的轮廓切换另在隔离 ROS 节点上验证，局部轮廓由伸臂时的 329.2 mm 切换为保险杠前端 177.7 mm，恢复导航后又回到 329.2 mm。

上一版仅用标签复核工件位姿。从距取物工位 0.66 m 处自主接近，两次视觉停车交接时估计水平中心距约 346 mm，两次前伸预检均返回 94.7%。详情见项目日志 `artifacts/field_gimbal/final_result.json`。

早期版本的 Gazebo 验证中，机器人曾由视觉完成取物对接、夹取、退出工位和西北转角。另一个定点试验用同尺寸碗测得取物收臂后工件升高 89 mm，放下并收臂后工件中心距碗中心约 7.4 mm，高度符合静置在碗顶。定点试验用 Gazebo 位姿测量结果，并向工位接口提供已知目标用于隔离测试。

自动测试在西侧行驶阶段多次遇到全局代价地图将规划起点判为占用。更新后的拓扑行为树已通过专项验证，规划恢复会调用全局和局部代价地图的清理服务，两张代价地图再从传感器和 SLAM 重新更新。该专项验证覆盖恢复接口。

从默认起点的整圈验收确认，初版取物后沿外墙进入西侧会与取物碗发生实体接触。新版在后退出站后按照拓扑左转，从已观测可通行的碗内侧进入西侧通道，再恢复外圈导航。

新场地的两张代价地图均接入 Nav2 Keepout Filter。深度拟合给出碗中心和半径，任务保存两个工位各自最新的有效观测。新观测替换此前的禁行圆，缺少观测时保留现有圆，整套重置时清空记录。局部使用碗实体范围，全局额外给机器人中心留出 0.25 m，供行驶路径规划。低速对接仍按局部代价图检查实际投影。左侧 RViz 可打开 `Bowl Keepout`，观察实体范围。 [Nav2 Humble Keepout Filter](https://api.nav2.org/nav2-humble/html/classnav2__costmap__2d_1_1KeepoutFilter.html)

新场地的工位对接、操作和近距离退站使用底盘保险杠的外接 64 边形作为局部 Nav2 轮廓；外圈行驶时切换到整车投影。全局 Nav2 始终使用包含机械臂和载荷的实测整车投影。/mission/state 的 navigation_clearance 表示当前任务阶段使用的诊断半径，单位为米。放置碗始终保留在 Keepout 掩码中。MoveIt 对机械臂、工件和碗做三维碰撞检查。起步、载物运输和放物退站后共用 `config/field_task.yaml` 中的 `arm.travel`。取物抬升后先收臂，再离开工位。

Keepout 完整复测 `keepout1` 在取物对接报 `Course stage timed out: dock`。取物碗出画后保留在掩码中。末段采样距离目标约 7.5 mm，预测前进 4 mm 时机器人投影占用与局部禁行格相交，底盘保持停车。本轮没有进入夹取、放置或返回阶段。

```mermaid
flowchart LR
    Laser["过滤后的激光"] --> Slam["slam_toolbox"]
    Slam -->|"实时栅格与 map→odom"| Task["拓扑任务节点"]
    Odom["EKF 与 TF"] --> Task
    Camera["固定前视 RGB-D"] -->|"深度拟合碗中心"| Task
    Camera --> Traffic["STOP 与红绿识别"]
    Gimbal["云台 RGB-D"] --> Tag["AprilTag 识别与居中控制"]
    Tag -->|"限速角度指令"| Gimbal
    Odom --> Tag
    Tag -->|"带采集时间的 odom 工件位姿"| Task
    Task -->|"跟踪或回正"| Tag
    Tag -->|"云台回正动作结果"| Task
    Task -->|"两处碗最新有效轮廓"| Keepout["Nav2 全局与局部 Keepout Filter"]
    Keepout --> Nav
    Task -->|"工件、碗与对接姿态"| Rviz["RViz 语义标记"]
    Task -->|"转角、工位接近点或起点"| Nav["Nav2"]
    Nav --> Base["底盘速度仲裁"]
    Task -->|"低速对接或停车"| Base
    Traffic --> Base
    Task -->|"行驶中首次识别取物标签，异步准备"| Arm
    Task -->|"停稳后启动取物"| Arm["course_manipulation"]
    Tag -->|"时间戳、工件中心和朝向"| Obs["course_gimbal 工位观测"]
    Joint["Gazebo 关节位置反馈 → robot_state_publisher"] -->|"图像时刻的两指和 TCP 的 TF"| Obs
    CAD["夹指 CAD 凸包"] --> Obs
    Obs -->|"/course/grasp_observation"| Arm
    Gimbal -->|"指缘匹配供调试查看"| Overlay["/course/grasp/image"]
    Arm -->|"前沿外预对齐、调平、水平前伸"| Motion["MoveIt 2 → Gazebo 控制器"]
    Arm -->|"左右指开环闭合后进入抬升"| Motion
    Arm -->|"取放阶段反馈"| Task
```

## 旧场地验证状态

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
ros2 launch tony_slam full_course_test.launch.py legacy_scene:=true
```

默认使用本机 ROS 域205、localhost、Gazebo master端口11387，打开 Gazebo 和两个 RViz。左侧展示代价地图、相机识别画面、机器人和动态投影轮廓；右侧展示 SLAM 原始 `/map`。左侧面板的“开始完整课程”启动任务，“取消任务”停止底盘并保留夹持，“复位整个测试”重启这一实例的仿真、控制、SLAM、任务和窗口。载物时取消不会自动张开夹爪。此入口由完整课程任务独占导航，移除点击地图发目标的工具，避免与对接/夹取竞争；普通鼠标目标导航仍使用原来的 `slam_navigation.launch.py`。

底层 `full_course.launch.py` 不含复位管理器，可用于分段诊断；支持域205/206、`gui`、`rviz`、`map_view`、`events`、`autostart`、`scene_scale_x/y`。它默认不自动行驶。`mission:=false` 配合 `robot_x/y/yaw` 只用于测试夹具初始化，不是机器人任务节点的导航输入。

## 任务和数据流

任务顺序：起点 → 左侧STOP → 下边沿取物 → 右侧红绿灯 → 上方放物 → 识别停车区 → 驶入、等待2秒、倒车驶出 → 绕过停车区上侧墙 → 起点。

- `config/topological_route.yaml` 仍只描述四个左转拐角及回到观测起点，任务不读取场地的绝对尺寸或 Gazebo 实体位姿。
- `full_course_mission.py` 继承原拓扑任务，复用 SLAM地图、TF、经过过滤的激光、语义目标和 Nav2 行为树。在第2条转角后的边寻找黄色物块；第3个转角后寻找放置箱。实际对接目标来自相机。
- `course_rgbd.py` 使用 OpenCV HSV 找黄色物块和棕色箱面，将同步深度用 CameraInfo 内参反投影，并按采集时刻TF转到机器人/odom坐标。观测通过 `/course/observations` 发布；不会用 `/get_entity_state` 替代视觉定位。
- 深度点云经机器人自身几何和已夹物块屏蔽后，以 `/course/depth/obstacles` 接入 Nav2 官方 VoxelLayer。激光仍走原来的交通标志过滤 → `/scan_slam` → slam_toolbox；深度点云不写进2D SLAM地图。
- `course_manipulation.py` 调用 MoveIt 的 IK、碰撞检查、OMPL规划和 ExecuteTrajectory；通过两个官方 GripperCommand effort控制器夹取。Gazebo仍按摩擦/接触模拟自由物块；MoveIt attached object仅用于规划负载碰撞。
- `course_robot_state.py` 合并轮子与机械臂关节反馈，把底盘、关节和工件投影到二维，更新全局和局部足迹。Nav2 依据代价地图和足迹评估行驶路径。取放工位使用底盘轮廓。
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
| 膨胀层 | 全局 0.15 m、局部 0.075 m，cost_scaling_factor=5。运输时使用实测轮廓。 |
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

11. Smac 2D的半径搜索不会直接检查突出手臂的多边形转角；RPP会在局部检查时停车重规划。拓扑选点与局部碰撞检查使用随姿态旋转的实际投影凸包。

## 回归检查

```bash
source /opt/ros/humble/setup.bash
source install/$(git rev-parse --short=12 HEAD)/setup.bash
python3 -m unittest discover -s tests -p 'test_full_course.py' -v
ROS_DOMAIN_ID=208 ROS_LOCALHOST_ONLY=1 python3 -m unittest discover -s tests -p 'test_full_course_control.py' -v
python3 -m unittest discover -s tests -p 'test_gazebo_pick_description.py' -v
```

上述离线测试覆盖黄色不触发交通标志、移动模型关节控制归属、自由物块、实际关节投影和停车区可通行检查。它们不能代替Gazebo完整课程验收。
