# 129 号机器人接口

## 真实场地定位

真机手动选点和完整课程共用 `maps/real_field.yaml` 及同目录的 PGM。两种入口分别配合各自的底盘速度链和雷达驱动，同一时间启动其中一套。

| 入口 | ROS 域 | 定位扫描 | 地图使用方式 |
|---|---|---|---|
| 真机手动 RViz 选点 | 29 | `/scan` | 静态层和膨胀层供全局规划，局部激光层负责实时避障 |
| 完整课程 | 129 | `/scan_slam` | 全局固定底图叠加 `/scan_nav2` 实时障碍、课程车身净空和工位禁行区，角点映射保存在 `maps/real_field_landmarks.yaml` |

机器人进入场地并静止后，在工作站项目根目录执行 `bash scripts/localize_real_field.sh 29`（手动）或 `bash scripts/localize_real_field.sh 129`（课程）。命令调用 AMCL 的全局定位服务，再用一次静止激光扫描更新粒子。RViz 中检查粒子是否聚集、激光是否与墙面重合，并用已知的车头方向核对结果。仅在已知大概位置时可用 **2D Pose Estimate** 提供额外线索。全局定位命令会重置此前的位姿估计。

手动模式在机器人保留原部署的 `tony_slam_robot` 和底盘服务。部署固定地图入口时，将本目录的 `manual_fixed_field.launch.py` 和 `run_manual_fixed_field.sh`，以及 `maps/real_field.{yaml,pgm}`、`config/field/real_localization.yaml`、`config/field/real_inflation.yaml` 和 `tony_slam_traffic/field_inflation.py`（需要 python3-opencv、python3-numpy 和 python3-yaml），按仓库相对路径放在机器人 `~/tony_course_real/fixed_field/` 下。`tony-robot129-stack` 用户服务的 ExecStart 使用 `/bin/bash /home/tony/tony_course_real/fixed_field/hardware/tony_course_robot/run_manual_fixed_field.sh`。工作站的 `tony-robot129-viewer` 用户服务沿用桌面环境变量，将启动脚本设为本目录的 `run_manual_fixed_view.sh`。手动面板的重启按钮通过同一服务重新加载固定地图。

## 课程硬件接口

在机器人主机加载 ROS Humble、厂商工作区和已部署的机械臂控制包。Create 3 使用 domain 29，课程栈及机械臂、云台、雷达和相机驱动使用 domain 129。主机的桥需能发现两个域。使用 `ros2 run domain_bridge domain_bridge create3_bridge.yaml`，默认 DDS 配置负责发现底盘。桥的配置会转发原生传感器，并将课程选定的速度输出连接到 Create 3。不要在同域重复启动旧导航控制栈。

只看导航或传感器时使用 `create3_observation_bridge.yaml` 代替上面的双向配置。它只从 domain 29 向 domain 129 传感，不向底盘发送任何话题。工作站使用 `ros2 launch tony_slam full_course.launch.py real:=true domain_id:=129 enable_motion:=false mission:=false`。不要同时运行两份桥配置。

- RPLIDAR 使用 `/dev/rplidar`，串口波特率 256000，帧为 `laser_link`。
- 云台使用厂商 `PanTiltDriverNode` 的 `/dev/pan_tilt`（ID 1）。关节反馈从 `/joint_states` 重映射到 `/camera_debug/gimbal_joint_states`。
- RealSense 使用 `realsense2_camera rs_launch.py camera_namespace:=/ camera_name:=dock_camera enable_sync:=true enable_depth:=true align_depth.enable:=true publish_tf:=false rgb_camera.color_profile:=640,480,15 depth_module.depth_profile:=640,480,15`。彩色由 `camera_relay.py` 编码为 JPEG 并转发到 `/camera_debug/rgb/compressed`，对齐的 16 位深度由同一程序无损编码为 PNG 并转发到 `/course/hardware/depth/compressedDepth`。
- 工作站 Front Camera 直接显示相机 JPEG，Pickup Camera 显示抓取画面。需要查看识别框时在 RViz Displays 勾选 Marker Detection 或 Bowl Detection。叠加图按需编码，JPEG 质量为 70，视觉算法仍使用原始输入。
- 四轴复用已运行的 `/px100/arm_controller/follow_joint_trajectory` 和厂商 SDK。确认真机关节组模式为 position 后才能实机执行。夹爪使用 SDK 的实际位置反馈与设备角度转换。

真机课程 RViz 的四轴调试面板使用机器人已有的 `tony-arm-mode-refresh`、`tony-arm-voltage` 和 `tony-arm-position-pid` 用户服务。安装器自动写入用户服务和课程面板依赖。下次启动机械臂轨迹后端时将同时请求这三个服务。它们独立运行，因此在关闭整套真机程序时应一并停止。

## 真机底盘与取物转向

一键脚本安装并启动双向桥和原生域速度输出，停止双向桥时原生域速度输出也停止。

普通速度经桥进入 `/course/native_drive_cmd`。课程的取物对接使用前视方向，停稳后将本次有符号轴差经 /course/native_turn_request 送入原生域。原生驱动独占 /cmd_vel，调用与独立测试相同的 measure_turn，回传 /course/native_turn_result。课程核对本次请求编号和停稳结果，再直行或开始预抓取。

## 一键启动使用的部署文件

工作站和机器人使用 Ubuntu 22.04、ROS 2 Humble 软件源及系统 Python。机器人需保留厂商 `~/ros2_ws/install/setup.bash`，包含 Interbotix SDK、PX100 电机配置、云台驱动及其接口。需具备用户 systemd 会话、串口权限、`/dev/ttyDXL`、`/dev/rplidar`、`/dev/pan_tilt`、RealSense USB 和 Create 3 域 29 通信。首次补装软件需要联网和 sudo 权限。SSH 使用密钥或终端密码提示。

从工作站桌面终端进入项目根目录。冷启动前让底盘静止、托稳机械臂并清空云台活动范围，SDK 初始化可能短暂卸力。执行

```bash
bash scripts/start_real_course.sh --supported
```

1. 工作站补齐系统包，编译 [仓库内的消息和规划依赖](../../third_party/README.md) 与课程，生成 DDS、URDF、JTC 配置。可先用 `--prepare-only` 单独完成这一步。
2. 通过 SSH 校验并解压 `build/real-course.tar.gz` 到机器人 `~/tony_course_real/releases/<摘要>/`。补齐 domain_bridge 等依赖，编译机械臂插件并安装用户服务，`current` 指向当前版本。`--deploy-only` 执行到这里为止。首次迁移旧部署或切换不同硬件驱动包时，若旧驱动仍在运行，脚本会停止部署，避免卸力。请在安全停机后重试。
3. SDK 初始化 arm 组 position/time、核实持位，启动 JTC、底盘、相机、云台和雷达。已正常持位且驱动运行时可省略 `--supported`。机器人自己检查传感器、机械臂与课程就绪状态，保持待命。工作站显示两个 RViz 窗口。

课程包 `build/real-compute.tar.gz` 单独部署到机器人 `~/tony_course_real/compute/<摘要>/`，由车端用 `TONY_ONBOARD=ON` 编译。机器人和工作站都用 Jammy amd64，打包时从工作站的 ROS apt 源校验并取出激光滤波等依赖，车端解包到独立目录。驱动文件一致时沿用当前驱动。同版课程服务可复用，替换运行中的课程前需确认车端任务空闲。

车端运行 `journalctl --user -u tony-course-compute` 查看常驻管理器，每轮课程日志在车端 `/tmp/tony_traffic_sessions/*/generation-*.log`。RViz 的复位请求由车端管理器执行。工作站用 `bash scripts/start_real_course.sh --view-only` 单独重启 `tony-course-view`。关闭界面或 SSH 连接不会取消车端任务，停止任务请使用「取消任务」。

默认连接 `tony@192.168.1.129`，用 `TONY_ROBOT_SSH` 指定用户名和 IPv4 地址。多网卡或离线打包可设置 `TONY_LOCAL_IP`。自定义 `TONY_DDS_PROFILE` 会随部署包复制到机器人，勿包含凭据。`TONY_JOBS` 控制编译并行度。`TONY_NO_APT=1` 只检查缺包，不安装。
