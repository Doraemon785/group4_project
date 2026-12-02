# 129 号机器人接口

## 真实场地定位

真机手动选点和完整课程共用 `maps/real_field.yaml` 及同目录的 PGM。两种入口分别配合各自的底盘速度链和雷达驱动，同一时间启动其中一套。

| 入口 | ROS 域 | 定位扫描 | 地图使用方式 |
|---|---|---|---|
| 真机手动 RViz 选点 | 29 | `/scan` | 静态层和膨胀层供全局规划，局部激光层负责实时避障 |
| 完整课程 | 129 | `/scan_slam` | 全局固定底图叠加 `/scan` 实时障碍、课程车身净空和工位禁行区，角点映射保存在 `maps/real_field_landmarks.yaml` |

机器人进入场地并静止后，在工作站项目根目录执行 `bash scripts/localize_real_field.sh 29`（手动）或 `bash scripts/localize_real_field.sh 129`（课程）。命令调用 AMCL 的全局定位服务，再用一次静止激光扫描更新粒子。RViz 中检查粒子是否聚集、激光是否与墙面重合，并用已知的车头方向核对结果。仅在已知大概位置时可用 **2D Pose Estimate** 提供额外线索。全局定位命令会重置此前的位姿估计。

手动模式在机器人保留原部署的 `tony_slam_robot` 和底盘服务。部署固定地图入口时，将本目录的 `manual_fixed_field.launch.py` 和 `run_manual_fixed_field.sh`，以及 `maps/real_field.{yaml,pgm}` 和 `config/field/real_localization.yaml`，按仓库相对路径放在机器人 `~/tony_course_real/fixed_field/` 下。`tony-robot129-stack` 用户服务的 ExecStart 使用 `/bin/bash /home/tony/tony_course_real/fixed_field/hardware/tony_course_robot/run_manual_fixed_field.sh`。工作站的 `tony-robot129-viewer` 用户服务沿用桌面环境变量，将启动脚本设为本目录的 `run_manual_fixed_view.sh`。手动面板的重启按钮通过同一服务重新加载固定地图。

## 课程硬件接口

在机器人主机加载 ROS Humble、厂商工作区和已部署的机械臂控制包。Create 3 使用 domain 29，课程栈及机械臂、云台、雷达和相机驱动使用 domain 129。主机的桥需能发现两个域。使用 `ros2 run domain_bridge domain_bridge create3_bridge.yaml`，默认 DDS 配置负责发现底盘。桥的配置会转发原生传感器，并将课程选定的速度输出连接到 Create 3。不要在同域重复启动旧导航控制栈。

只看导航或传感器时使用 `create3_observation_bridge.yaml` 代替上面的双向配置。它只从 domain 29 向 domain 129 传感，不向底盘发送任何话题。工作站使用 `ros2 launch tony_slam full_course.launch.py real:=true domain_id:=129 enable_motion:=false mission:=false`。不要同时运行两份桥配置。

- RPLIDAR 使用 `/dev/rplidar`，串口波特率 256000，帧为 `laser_link`。
- 云台使用厂商 `PanTiltDriverNode` 的 `/dev/pan_tilt`（ID 1）。关节反馈从 `/joint_states` 重映射到 `/camera_debug/gimbal_joint_states`。
- RealSense 使用 `realsense2_camera rs_launch.py camera_namespace:=/ camera_name:=dock_camera enable_sync:=true enable_depth:=true align_depth.enable:=true publish_tf:=false rgb_camera.color_profile:=640,480,15 depth_module.depth_profile:=640,480,15`。彩色由 `image_transport republish raw compressed` 转发到 `/camera_debug/rgb/compressed`，对齐的 16 位深度由 `image_transport republish raw compressedDepth` 转发到 `/course/hardware/depth/compressedDepth`。
- 四轴复用已运行的 `/px100/arm_controller/follow_joint_trajectory` 和厂商 SDK。确认真机关节组模式为 position 后才能实机执行。夹爪使用 SDK 的实际位置反馈与设备角度转换。

真机课程 RViz 的四轴调试面板使用机器人已有的 `tony-arm-mode-refresh`、`tony-arm-voltage` 和 `tony-arm-position-pid` 用户服务。将本目录的 `tony-arm-moveit-direct-backend.service.d/course-panel.conf` 按相同相对路径安装到机器人用户的 `~/.config/systemd/user/`，运行 `systemctl --user daemon-reload`。下次启动机械臂轨迹后端时将同时请求这三个服务。它们独立运行，因此在关闭整套真机程序时应一并停止。

## 真机底盘与取物转向

在机器人上将 `scripts/course_native_drive.py` 和 `scripts/measure_base_turn.py` 安装到 `~/tony_course_real/`，同步本目录的双向桥配置。将 `tony-course-native-drive.service` 安装到 `~/.config/systemd/user/`，执行 `systemctl --user daemon-reload` 和 `systemctl --user enable tony-course-native-drive.service`。随后启动双向桥时会同时启动原生域速度输出。独立调试窗口排他运行时应先停止双向桥，关联服务也会停止。

普通速度经桥进入 `/course/native_drive_cmd`。课程的取物对接使用前视方向，停稳后将本次有符号轴差经 /course/native_turn_request 送入原生域。原生驱动独占 /cmd_vel，调用与独立测试相同的 measure_turn，回传 /course/native_turn_result。课程核对本次请求编号和停稳结果，再直行或开始预抓取。

## 一键启动使用的部署文件

从工作站运行 `bash scripts/start_real_course.sh --supported`。默认复用已经部署到 129 号车的资源：

- `~/tony_arm_releases/15c1f43/arm-env.sh`、`tony-arm-slider-sdk` 和 `tony-arm-moveit-direct-backend` 用户服务。
- `~/tony_course_real/create3_bridge.yaml`、`~/tony_course_real/opt/ros/humble/lib/` 中的 domain_bridge 及 `tony-course-native-drive` 用户服务。启动桥时显式加入私有库路径。
- `~/tony_course_real/releases/20261201/runtime/camera_relay.py`。复用已部署的 RGB-D 转发器，不启动依赖此车未安装的 image_transport 压缩插件的转发命令。

工作站把当前 checkout 中的机械臂初始化程序通过 SSH 发给机器人执行，不替换厂商程序，不安装软件。SDK 的关节组运行模式和舵机寄存器是两回事：冷启动即便读到扭矩为 1、寄存器为位置模式，仍需要初始化 SDK 的 `arm` 组，否则 SDK 会拒收 JTC 下发的位置指令。冷启动确认托稳后使用 `--supported`，已有健康的持位不会重复配置或卸力。
