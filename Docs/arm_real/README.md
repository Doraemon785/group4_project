# 真机机械臂调试：滑条与稀疏轨迹

本说明对应 `arm_real_moveit_direct.launch.py` 和稀疏执行后端。项目还保留独立的监督式控制入口 `arm_real_view.launch.py` 与 `arm_backend.launch.py`，其配置和行为不同，不参与本调试链。

## 控制方式

RViz 的“机械臂调试”面板提供两种模式：

- **直接滑条**：滑条按 `/px100/joint_states` 初始化，拖动即向厂商 SDK 的 `/px100/commands/joint_single` 发布单关节位置目标。只改变所选关节的指令，不经过 MoveIt 或碰撞检查。界面的滑条值与右侧实时反馈各自显示，滑条并非舵机目标寄存器的读回。夹爪未接入。
- **MoveIt 规划执行**：在 MotionPlanning 的 `Joints` 中选择目标，回到 `Planning` 点击 `Plan & Execute`。MoveIt 使用四关节模型与碰撞场景规划；适配器从规划轨迹选择下标 0、3、6……的点，并始终保留终点，对每个选中点按 waist、shoulder、elbow、wrist_angle 顺序发送 SDK 单关节位置目标。目标与当前反馈换算为同一设备 tick 时跳过。

执行器在发送后检查设备 `Goal_Position` 已写入、`Moving` 为 0，并等一条新关节状态后继续。设备可能在实际运动开始前或到达前报告 `Moving=0`，因此**这不保证前一关节已经到达目标或实际停止**。没有新增角度误差门限、稳定窗口和运动超时；取消时使用当前有效反馈向当前关节发送停止位置。若反馈不可用，取消无法保证物理停止。

MoveIt 检查的是原始同步规划轨迹。稀疏采样、逐关节下发以及不按原轨迹时间执行会改变运动路径与时间，MoveIt 原规划的碰撞检查、速度及加速度缩放不能保证真实执行路径同样满足这些结果。本链未启动项目旧执行监督器，保留 ROS 通信、新鲜反馈、模型关节范围、控制模式切换等基础检查；这些不等于独立硬件急停。也可在启动 RViz 时指定 `sequential:=false`，使用未经该稀疏适配的 JTC 轨迹执行。

用户报告三分之一采样的一次实机测试运动良好、无掉电；不同轨迹、姿态、负载和供电下的表现尚需分别验证，现有电压记录不足以确定以往硬件错误的根因。

## 构建与部署输入

需要 ROS 2 Humble、MoveIt 2、ros2_control、joint_trajectory_controller、Interbotix X-Series SDK 及 `interbotix_xs_msgs`。先 source 厂商消息包的工作区再构建本项目，这样才会编译真机滑条插件。在两端分别构建并 source 本项目及硬件包；配置双方能互相发现的 DDS，当前机器人使用 ROS domain 129。机器人端必须能找到厂商 `interbotix_xsarm_control` 的 PX100 配置。

在已 source 本项目环境的计算机上，生成部署输入（将 IP 换成实际地址）：

```bash
ros2 run tony_slam prepare_real_arm_session.py \
  --local-ip <本机IP> --robot-ip 192.168.1.129 \
  --controller-mode sparse --output /tmp/tony_arm_runtime
```

生成的 `real_robot.urdf`、`controllers.yaml` 和 `dds.xml` 需要复制到机器人端；生成命令不连接机器人。`--controller-mode sparse` 选择此入口使用的 `direct_real_controllers.yaml`；省略时保留旧监督式配置。

机器人端 source 环境、设置 `ROS_DOMAIN_ID=129` 及双方对应的 DDS 配置后，保持厂商 SDK 独立进程运行，并另行启动后端：

```bash
ros2 launch tony_arm_control arm_sdk_only.launch.py description_file:=/机器人路径/real_robot.urdf
ros2 launch tony_arm_control arm_moveit_backend.launch.py \
  description_file:=/机器人路径/real_robot.urdf \
  controllers_file:=/机器人路径/controllers.yaml
ros2 run tony_arm_control arm_mode_refresh.py
ros2 run tony_arm_control arm_voltage_logger.py
ros2 run tony_arm_control arm_position_pid.py
```

SDK 退出可能使舵机失去保持扭矩；仅重启控制后端不等于重启 SDK。启动前必须核对现场支撑、供电、设备状态，避免另一套控制程序同时发送命令。上述命令不负责自动恢复舵机硬件故障。

本机 source 环境并配置相同的 ROS domain 和 DDS 后启动：

```bash
ros2 launch tony_slam arm_real_moveit_direct.launch.py
```

面板中的模式服务需要机器人端 `arm_mode_refresh.py`；`Ctrl+R` 刷新使用该节点配置的 systemd 用户服务名，默认 `tony-arm-moveit-direct-backend.service` 和 `tony-arm-slider-sdk.service`，需要与现场部署一致。刷新仅供机械臂已经托住时使用；它不会重启 SDK 或清除硬件报警，读取异常或不满足恢复条件时会返回失败。也可用 `arm_real_slider.launch.py` 只启动滑条界面；不要让多个界面或控制器同时控制 SDK。

## 与课程共用的稀疏 JTC 执行

真机调试入口的默认 `arm_execution:=legacy` 保持原来的逐轴 SDK 调试方式。可显式选择 `ros2 launch tony_slam arm_real_moveit_direct.launch.py arm_execution:=sparse_jtc`，使用完整课程用的同一个定时稀疏执行器。机器人端启动后端时传 `legacy_sparse_adapter:=false`，只运行官方 JTC 和硬件接口。该模式使用 SDK 的 arm 组位置模式，须先完成这一 SDK 组的配置。在 `controllers.yaml` 的 `/px100/arm_controller` 参数中设置 `interpolation_method: none`，可让 JTC 仅按稀疏路点切换目标。此次课程集成未部署到真机，真实夹爪、云台和底盘接口的整课验证待做。

## 四轴共用位置 PID

在 RViz 的「机械臂调试」面板修改 P、I、D，再点击「保存并应用」。腰、肩、肘、腕共享这组整数，夹爪单独保存在机器人配置中。首次创建配置的默认值为 P=640、I=800、D=1000。

机器人端先把设置原子保存到 `~/.config/tony_arm_control/position_pid.json`（设置了 `XDG_CONFIG_HOME` 时使用该目录），再通过 SDK 更新位置环增益。界面显示「四轴已读回」时，四台舵机的三个寄存器均已核对。服务每 3 秒检查一次，读数一致时跳过写入，舵机重新上线后按磁盘记录恢复。部署在 129 号机器人上的用户服务为 `tony-arm-position-pid.service`，已设置为开机启动。更换调试模式或关闭 RViz 后服务仍可运行。

## 电压记录

`arm_voltage_logger.py` 以约 0.2 秒为目标周期读取四关节电压，按 0.1 V 换算，发布给 RViz 并写入机器人 `~/.local/share/tony_arm_control/voltage_log/voltage_YYYYMMDD.csv`。无效或部分读数保留为缺失；SDK 和总线负载会影响采样，不能保证捕捉瞬态掉压。绘图：

```bash
ros2 run tony_slam plot_arm_voltage.py /path/to/voltage.csv --output /tmp/arm_voltage.png
```

## 隔离验证

以下测试使用本地假设备与独立 ROS domain，不连接真机。先 source ROS、Interbotix 消息包和编译后的本项目环境，并取消现场 DDS 配置：

```bash
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
ROS_DOMAIN_ID=203 ROS_LOCALHOST_ONLY=1 python3 tests/arm_sequential_executor_check.py
```

该测试覆盖采样点和终点、控制器切换、取消以及不额外添加运动超时；其他测试位于 `tests/arm_*_check.py`。
