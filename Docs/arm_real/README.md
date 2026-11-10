# 真实 PX100 关节控制：执行与停止

> 最新（2026-11-03）：肩向下四段约5°测试完成，当前实测约−107.58°、上电保持，硬件错误0；普通动作关闭。项目没有显式重力补偿，真机保持依靠舵机位置PID。见[向下测试与补偿检查](../context/arm_shoulder_down_2026-11-03.md)。

> 最新状态（2026-11-03，用户重启后）：肩受限复测在新增目标约1.055°但反馈不动时提前中止，已恢复原设备Goal1074；硬件错误0、四臂仍上电保持、夹爪未使能。SDK与一次性诊断运行，普通动作关闭。见[本次复测](../context/arm_shoulder_retest_2026-11-03.md)。下方卸力/停服务记录是此前过载阶段的历史状态。

> 最新状态（2026-11-03）：肩关节5°诊断触发0x20过载保护。底层确认5个舵机扭矩均关闭，原SDK和控制/诊断服务已停，未清故障或重新使能；不要按下方历史启动状态直接恢复运动。见[过载诊断记录](../context/arm_incremental_5deg_audit_2026-11-03.md)。

> 2026-11-03最新：真机目前处于独立持位诊断，普通控制后端已停止。按用户要求偏置已清零，肩Goal一次设为采样Present946，随后实际降到922（误差2.109°）。正常轨迹执行仍禁用。详见[最新记录](../context/arm_fixed_bias_audit_2026-11-03.md)。下文的部署初始状态保留作历史说明。

当前分支 `arm-joint-slider-control`。2026-11-03 新增目标语义检查和官方腕单关节控制器，已部署到192.168.1.129并打开本机新版RViz。当前两个控制器均inactive、执行许可关闭；舵机保留原上电目标，未进行实物运动验收。肩Goal988、Present957，相差31ticks约2.72°，需先验证真实持位能力，不能直接开启动作。

当前远端后端服务为 `tony-arm-target-control.service`，安装于 `/home/tony/.cache/tony_arm_control/target_semantics_20261103/install`；原 `tony-arm-real.service` 仅保留SDK进程，旧 `tony-arm-real-control.service` 已停止。本机 `tony-arm-real-view.service` 使用 `artifacts/arm_target_control_20261103/view_install`。服务为本次会话启动，未配置开机自动执行。部署证据在 `artifacts/arm_target_deploy_20261103/`，90秒观察未收到任何SDK关节命令，部署前后目标寄存器和Torque_Enable一致。

## 执行链

```text
RViz MotionPlanning / MoveIt
  -> /arm_real/follow_joint_trajectory         机器人端授权代理
  -> /px100/arm_controller/follow_joint_trajectory  官方 JTC
  -> ros2_control InterbotixArmSystem          薄硬件接口
  -> /px100/commands/joint_group              官方 xs_sdk
  -> 舵机位置控制
```

腕单关节模式使用 `wrist_test` 规划组 → `/arm_real_wrist/follow_joint_trajectory` → 官方 `/px100/wrist_controller/follow_joint_trajectory` → 薄接口 `/px100/commands/joint_single`。只写 `wrist_angle`，其他舵机保留设备原目标。模型中其他部件仍参与碰撞检查，并使用真实反馈。

操作：取消执行许可、等待静止与持位合格，勾选“腕单关节模式”，在 MotionPlanning 中选择 `wrist_test`，重新 Plan，再开启执行许可并 Execute。切回整臂需取消许可、取消勾选模式、选 `arm` 并重新规划。模式切换不会自动开启执行许可；MoveIt 不自动切换真实控制器。

MoveIt 负责规划与模型碰撞；JTC 负责时间插值、轨迹/终点误差、取消和保持。代理只转发原始轨迹与执行结果，维护执行许可和失联取消，不修改轨迹，不计算新目标。硬件插件只读取状态并转发 JTC 命令，不含 GUI 心跳、轨迹跟随判断、SDK 直接 hold 或扭矩开关。

保留薄插件而没有直接替换成原厂插件的依据：已审查的厂商 Humble `xs_hardware_interface.cpp` 在初始化时下发 `joint_sleep_positions`，并将夹爪接入同一实现；本阶段只允许四臂关节且禁止启动姿态命令。继续复用官方 SDK、消息接口、JTC 和 MoveIt，没有重写串口驱动、PID 或插值器。

## 停止语义

- 正常成功：JTC 继续保持最后的目标点。关闭许可或反复点击停止，不对已完成的轨迹重新取保持点。
- 执行中停止：机器人端代理禁止新目标，取消自己拥有的 JTC 动作，同时通知 MoveIt 停止执行。取消在 JTC 接受目标前到达时，等待接受后立即取消；等待期间拒绝新动作。
- JTC 2.54.1 的取消/容差故障保持会将当时的 `state_current.positions` 复制为固定保持点。这不是保证限加速度的刹停轨迹，也不能解决负载静差；禁止适配层反复取反馈重设目标。
- 同一次停止最多发出一次下游取消；已停止时不发取消、不发 SDK 位置。重新勾选许可不切换/重激活控制器，不修改保持点。
- 动作已取消与实物静止是不同条件。取消、下游结束、新保持命令或设备目标变化均清空停止观察窗口；其后至少 0.5 秒新鲜反馈、位置跨度 <0.003 rad、保持误差合格及停止后的控制器/设备读回，才结束 STOPPING。仅“已观测到静止”不代表持位合格。静差/目标不匹配单独显示，停止超时锁故障。
- 停止确认超时或硬件接口报告错误：锁定 FAULT，不能仅勾选许可清除；先审查日志与现场状态，再显式重启受影响服务。禁止自动重启、自动归零和自动关闭扭矩。
- 反馈过期或非法命令：硬件接口返回 ERROR，发布硬件故障，不使用旧反馈生成保持目标。返回 ERROR 本身不等于物理停止。

RViz 按钮属于软件停止，未实现/验证独立硬件急停。进程、ROS 或串口全部失效时，本软件无法保证停止。停止发送位置不等于舵机停止；Torque Off 会失去保持力矩。XL430 Bus Watchdog 的配置和实际效果尚未验证，而且 SDK 持续读取可能维持总线通信，不能替代上游命令租约。

## 主要参数

| 配置 | 值 | 作用 |
|---|---:|---|
| controller_manager update_rate | 10 Hz | 原真实控制频率 |
| JTC command/state | position / position | 位置接口，反馈来自真实 SDK |
| JTC open_loop_control | false | 使用实测位置计算误差 |
| JTC trajectory tolerance | 0.10 rad/关节 | 路径误差；由官方控制器处理 |
| JTC goal tolerance | 0.052359878 rad/关节 (3°) | 终点误差；3°内可能以残差结束 |
| JTC goal_time | 3 s | 允许终点到达时间余量 |
| 硬件 feedback_timeout | 0.5 s | 接收年龄和ROS源时间戳；拒绝重复/过时样本，未来容许0.1s |
| 监督 feedback_timeout | 0.5 s | SDK 和 JTC 状态接收超时 |
| 监督 heartbeat_timeout | 0.8 s | RViz 授权心跳；到期取消一次 |
| 监督 stop_timeout | 2 s | 目标接受/停止确认超时后锁定故障 |
| start_state_tolerance | 0.052359878 rad (3°) | 零时刻轨迹点与实测起点检查 |
| command_jump_tolerance | 0.052359878 rad (3°) | 轨迹开始/交接时命令与实测差异检查 |
| hold_error_tolerance | 0.052359878 rad (3°) | 持位检查，与动作goal容差分别配置 |
| require_register_feedback | true | 授权与持位检查需要独立设备读回 |
| register_timeout | 1 s | 原始设备目标/位置数据有效期 |
| MoveIt真机margin / scaling | 4 s / 1.5 | 保留超时监控，覆盖JTC额外3s等待 |

上述误差阈值已放宽至3°，用于允许当前静差继续测试；这会降低终点验收精度，并不保证关节能跟踪目标。本次没有改PID、设备profile或URDF限位。设备目标匹配采用本机PX100/XL430的4096counts/rev、中心2048换算，允许2tick量化差，不能不经校核复用于其他舵机。ROS时间需同步；时间戳新鲜不证明SDK底层串口读取成功，后者仍需设备日志/故障测试。

已移除适配层的 `0.12 rad` 跟随误差和 `0.15*dt+0.003 rad` 步进门控。角度起点/持位/JTC终点容差现为3°；URDF限位、硬件故障、反馈时效、静止检测和停止锁存仍保留。模型碰撞场景与实机标定仍由 MoveIt 配置和实物校验负责。

## 服务与状态

- `/arm_real/set_enabled` (`std_srvs/SetBool`)：默认 false。true 要求新鲜反馈/心跳、模型限位内、硬件就绪、JTC active、无未结束动作/故障并已观测静止。false 为幂等的停止请求；服务返回成功仅表示请求已接收。
- `/arm_real/heartbeat` (`std_msgs/Empty`)：RViz 每 100 ms 发布。
- `/arm_real/enabled` (`std_msgs/Bool`, transient local)：执行许可。
- `/arm_real/status` (`std_msgs/String`, JSON)：DISABLED/READY/EXECUTING/STOPPING/FAULT、原因、反馈年龄、实际位置、JTC reference/output、静止观测结果。
- `/arm_real/hardware_ready` (`std_msgs/Bool`, transient local)：硬件插件的反馈可用/故障状态，不代表扭矩已经开启，也不代表硬件急停已解除。
- `/arm_real/set_wrist_mode` (`std_srvs/SetBool`)：true选腕，false选整臂；仅在许可关闭、静止、持位合格时STRICT切换，切换后等待新状态。腕模式检测非腕Goal寄存器改变即锁故障。
- `/arm_real/commanded_joint_states` (`sensor_msgs/JointState`, transient local)：最近ROS下发值，绝不是编码器反馈，不供RSP/MoveIt实测输入。
- `/arm_real/initialize_supported_pose` (`std_srvs/Trigger`)：仅显式手动复位准备脚本使用；要求所有控制器释放接口、反馈有效，仅初始化命令内存，不直接写舵机。正常重连禁止调用。
- `/arm_real/status`另含mode、last_plan（起点/终点/动作UUID）、last_change（来源/原因）、last_published_command、device_goal_ticks、device_present_ticks、register_age及hold_error。界面“已接收目标”是最近接收的动作目标，并非当前滑块预览。

底层 JTC action 和 SDK 命令话题是内部接口；当前 ROS 网络没有访问控制，外部直接使用这些接口可以绕过代理。执行授权是应用层流程，不是网络安全边界。

## 启动与一次性支持姿态准备

`arm_backend.launch.py` 启动只读 SDK、controller_manager、inactive 的 arm_controller/wrist_controller 和机器人端代理，不打开 torque，不发送启动姿态。插件允许无人占用、腕单关节占用或四关节占用；腕模式不重发其他三个关节的命令。

`prepare_position_mode.py` 仅在现场支撑、四臂全部 torque off、位置和设备模式检查通过时显式执行：关闭许可、停用两种控制器、检查MoveIt状态、预置设备位置、使能四臂，在全部控制器inactive时显式刷新硬件命令内存，再激活整臂JTC。现场准备使用新启动、arm模式、未锁故障的监督会话；旧故障不会被脚本清除。夹爪不使能。脚本不能作为停止或普通重新连接处理器。

本机 `arm_real_view.launch.py` 仅改变 MoveIt 控制器路由到代理；Mock/Servo 的入口不变。真实入口仍不启用 Servo。

## 隔离回归

需要 ROS Humble、官方 interbotix_xs_msgs 和本项目 tony_arm_control。可先在独立构建输出中构建依赖与后端，再 source 对应 install/setup.bash。

```bash
# 项目根目录，加载 ROS 与测试后端后执行；不启动实机 SDK。
ROS_DOMAIN_ID=206 ROS_LOCALHOST_ONLY=1 PYTHONPATH="$PWD:$PYTHONPATH" \
  python3 tests/arm_real_stop_check.py --output artifacts/arm_stop_check
ROS_DOMAIN_ID=207 ROS_LOCALHOST_ONLY=1 \
  python3 tests/arm_real_authorization_check.py --output artifacts/arm_authorization_check
ROS_DOMAIN_ID=208 ROS_LOCALHOST_ONLY=1 \
  python3 tests/arm_real_semantics_check.py
```

第一组运行官方MoveIt/JTC和硬件插件，假设备存在持续静差，并提供独立寄存器读回；验证无动作启动、显式缓存初始化、命令跳变拒绝、单关节控制器切换、MoveIt腕规划/执行、非腕目标不变、停止新窗口、重复停止、超差与高频旧时间戳重放。第二组验证动作/授权竞争；第三组验证角度/关节名/数据年龄和设备确认的语义。测试不连接真机、不调用扭矩服务。需同时source本项目模型资源及后端安装；测试前unset FASTRTPS_DEFAULT_PROFILES_FILE和FASTDDS_DEFAULT_PROFILES_FILE，避免继承真机DDS配置。

本轮产物与记录：`artifacts/arm_target_control_20261103/`，不进入Git。真实肩在固定Goal下是否具备足够持位能力，以及官方取消时负载下的位移仍需现场测试；此版不宣称消除了设备本身的静差。

## 跨主机发现与界面状态（2026-11-03）

会话生成器的 UDP transport 显式设置 `maxInitialPeersRange=32`，覆盖重启及诊断进程增加后的参与者编号。保持 ROS_DOMAIN_ID=129、双方 IP 与原 UDP 传输不变；该设置不改变舵机/PID/JTC 参数。未设置时曾出现 SDK反馈可见、监督服务不可见的部分发现问题，扩展搜索的只读探针已验证能持续接收监督状态并发现服务。

手动复位后，RViz 的 Start State/Goal State 可能仍保留旧的显式状态，即使 move_group 的实时 PlanningScene 已更新。检查两者与真实反馈一致后再规划；必要时只重启本机显示/规划服务，不能通过放宽模型限位修复缓存问题。
