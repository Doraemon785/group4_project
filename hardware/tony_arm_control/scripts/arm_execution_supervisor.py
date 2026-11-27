#!/usr/bin/env python3
"""Robot-side authorization proxy. No interpolation, SDK commands or hold targets.

MoveIt -> this FollowJointTrajectory action -> official JTC -> SDK interface.
Run with a SingleThreadedExecutor: state changes are serialized, awaits yield to
heartbeat/stop callbacks. A reserved goal stays reserved until JTC is terminal.
"""
import json
import math
import signal
import time
import xml.etree.ElementTree as ET
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from interbotix_xs_msgs.srv import RegisterValues, RobotInfo
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool


class ArmExecutionSupervisor(Node):
    def __init__(self):
        super().__init__('arm_execution_supervisor')
        self.names = ('waist', 'shoulder', 'elbow', 'wrist_angle')
        description = self.declare_parameter('robot_description', '').value
        model = ET.fromstring(description)
        self.limits = {name: tuple(float(model.find(f"joint[@name='{name}']/limit").get(k))
                                  for k in ('lower', 'upper')) for name in self.names}
        self.feedback_timeout = self.declare_parameter('feedback_timeout', 0.5).value
        self.heartbeat_timeout = self.declare_parameter('heartbeat_timeout', 0.8).value
        self.stop_timeout = self.declare_parameter('stop_timeout', 2.0).value
        self.start_tolerance = self.declare_parameter('start_state_tolerance', 0.052359878).value
        self.jump_tolerance = self.declare_parameter('command_jump_tolerance', 0.052359878).value
        self.hold_tolerance = self.declare_parameter('hold_error_tolerance', 0.052359878).value
        self.require_registers = self.declare_parameter('require_register_feedback', True).value
        self.register_timeout = self.declare_parameter('register_timeout', 1.0).value
        if not all(math.isfinite(v) and v > 0 for v in (
                self.feedback_timeout, self.heartbeat_timeout, self.stop_timeout,
                self.start_tolerance, self.jump_tolerance, self.hold_tolerance, self.register_timeout)):
            raise ValueError('Supervisor timeouts must be finite and positive')
        self.enabled = False
        self.busy = False
        self.stopping = False
        self.stop_requested = False
        self.cancel_sent = False
        self.fault_latched = False
        self.epoch = 0
        self.hardware_ready = False
        self.feedback = {}
        self.feedback_at = self.heartbeat_at = self.controller_at = -math.inf
        self.history = deque()
        self.reference = {}
        self.output = {}
        self.mode = 'arm'
        self.switching = False
        self.last_commands = {}
        self.command_at = -math.inf
        self.command_changed_at = -math.inf
        self.present_at = -math.inf
        self.feedback_stamp = -1
        self.goal_ticks = {}
        self.present_ticks = {}
        self.register_at = -math.inf
        self.register_request = None
        self.register_started = 0.0
        self.register_kind = 'Goal_Position'
        self.register_names = []
        self.passive_goals = {}
        self.last_plan = {}
        self.last_change = {}
        self.stop_observe_after = -math.inf
        self.downstream = None
        self.upstream = None
        self.pending_since = None
        self.stop_since = None
        self.reason = 'Execution disabled at startup'
        self.group = ReentrantCallbackGroup()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.enabled_pub = self.create_publisher(Bool, '/arm_real/enabled', qos)
        self.status_pub = self.create_publisher(String, '/arm_real/status', qos)
        self.moveit_stop = self.create_publisher(String, '/trajectory_execution_event', 1)
        self.create_subscription(JointState, '/px100/joint_states', self.on_feedback, 1)
        self.create_subscription(JointState, '/arm_real/commanded_joint_states', self.on_command, qos)
        self.create_subscription(Empty, '/arm_real/heartbeat', self.on_heartbeat, 1)
        self.create_subscription(Bool, '/arm_real/hardware_ready', self.on_hardware, qos)
        self.create_subscription(JointTrajectoryControllerState,
            '/px100/arm_controller/controller_state', lambda m: self.on_controller(m, 'arm'), 1)
        self.create_subscription(JointTrajectoryControllerState,
            '/px100/wrist_controller/controller_state', lambda m: self.on_controller(m, 'wrist'), 1)
        self.create_service(SetBool, '/arm_real/set_enabled', self.set_enabled,
                            callback_group=self.group)
        self.create_service(SetBool, '/arm_real/set_wrist_mode', self.set_wrist_mode,
                            callback_group=self.group)
        self.list_client = self.create_client(ListControllers,
            '/px100/controller_manager/list_controllers', callback_group=self.group)
        self.client = ActionClient(self, FollowJointTrajectory,
            '/px100/arm_controller/follow_joint_trajectory', callback_group=self.group)
        self.arm_client = self.client
        self.wrist_client = ActionClient(self, FollowJointTrajectory,
            '/px100/wrist_controller/follow_joint_trajectory', callback_group=self.group)
        self.switch_client = self.create_client(SwitchController,
            '/px100/controller_manager/switch_controller', callback_group=self.group)
        self.register_client = self.create_client(RegisterValues, '/px100/get_motor_registers')
        self.info_client = self.create_client(RobotInfo, '/px100/get_robot_info')
        self.server = ActionServer(self, FollowJointTrajectory,
            '/arm_real/follow_joint_trajectory', execute_callback=self.execute,
            goal_callback=lambda g: self.accept_goal(g, 'arm'), cancel_callback=self.cancel_goal,
            callback_group=self.group)
        self.wrist_server = ActionServer(self, FollowJointTrajectory,
            '/arm_real_wrist/follow_joint_trajectory', execute_callback=self.execute,
            goal_callback=lambda g: self.accept_goal(g, 'wrist'), cancel_callback=self.cancel_goal,
            callback_group=self.group)
        self.create_timer(0.1, self.watchdog)
        self.create_timer(0.1, self.poll_registers)
        self.publish_status()

    def on_heartbeat(self, _):
        self.heartbeat_at = time.monotonic()

    def on_hardware(self, msg):
        failed = self.hardware_ready and not msg.data
        self.hardware_ready = msg.data
        if failed:
            self.latch_fault('Hardware interface reported a fault; physical stop unconfirmed')
            self.request_stop(self.reason)

    def on_feedback(self, msg):
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= self.feedback_stamp or not -0.1 <= age < self.feedback_timeout:
            return
        q = dict(zip(msg.name, msg.position))
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name) or not all(name in q and math.isfinite(q[name]) for name in self.names):
            return
        self.feedback_stamp = stamp
        now = time.monotonic()
        self.feedback = {name: q[name] for name in self.names}
        self.feedback_at = now
        self.history.append((now, tuple(q[name] for name in self.names)))
        while self.history and now - self.history[0][0] > 0.7:
            self.history.popleft()

    def on_command(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            return
        values = dict(zip(msg.name, msg.position))
        if any(n not in self.names or not math.isfinite(v) for n, v in values.items()):
            return
        changed = {n: v for n, v in values.items() if self.last_commands.get(n) != v}
        self.last_commands.update(values)
        self.command_at = time.monotonic()
        if changed:
            self.command_changed_at = time.monotonic()
            self.last_change = dict(source='SDK topic published (not device acknowledgment)',
                                    values=changed, reason=self.reason,
                                    ros_time_ns=self.get_clock().now().nanoseconds)
            if self.stopping:
                self.reset_stop_window()

    def on_controller(self, msg, mode='arm'):
        if mode != self.mode:
            return
        expected = self.active_names()
        if len(msg.joint_names) != len(expected) or set(msg.joint_names) != set(expected):
            return
        if len(msg.reference.positions) != len(expected) or len(msg.output.positions) != len(expected):
            return
        self.controller_at = time.monotonic()
        # Humble control_msgs uses reference/feedback/output; actual SDK state
        # remains separately visible and is never replaced by reference.
        ref = dict(zip(msg.joint_names, msg.reference.positions))
        out = dict(zip(msg.joint_names, msg.output.positions))
        self.reference = {n: ref[n] if math.isfinite(ref[n]) else None for n in expected}
        self.output = {n: out[n] if math.isfinite(out[n]) else None for n in expected}

    def active_names(self):
        return ('wrist_angle',) if self.mode == 'wrist' else self.names

    def reset_stop_window(self):
        self.history.clear()
        self.stop_observe_after = time.monotonic()

    def hold_error(self):
        if any(n not in self.last_commands for n in self.names):
            return 'Last published command is incomplete; explicit initialization required'
        for n in self.names:
            if n not in self.feedback or abs(self.last_commands[n] - self.feedback[n]) > self.hold_tolerance:
                return f'{n} holding error exceeds {self.hold_tolerance:.4f} rad'
        if self.require_registers:
            now = time.monotonic()
            if now - self.register_at > self.register_timeout or now - self.present_at > self.register_timeout:
                return 'Fresh device goal and position readback required for hold verification'
            if now - self.command_changed_at < 0.5:
                return 'Waiting for device readback after command change'
            for n in self.names:
                # PX100 XL430 SDK conversion: radians centered at raw 2048,
                # 4096 counts/revolution. Allow two counts for rounding.
                expected = round(2048 + self.last_commands[n] * 4096 / (2 * math.pi))
                if abs(self.goal_ticks[n] - expected) > 2:
                    return f'{n}: device Goal_Position does not match last ROS command'
                if abs(self.goal_ticks[n] - self.present_ticks[n]) * 2 * math.pi / 4096 > self.hold_tolerance:
                    return f'{n}: device holding error exceeds tolerance'
        return ''

    def poll_registers(self):
        # Read-only SDK services; never open the serial port or write a register.
        now = time.monotonic()
        if self.register_request is not None:
            if not self.register_request.done():
                if now - self.register_started > self.register_timeout:
                    self.register_request.cancel()
                    self.register_request = None
                return
            try:
                reply = self.register_request.result()
                if self.register_kind == 'info':
                    if list(reply.joint_names) != list(self.names):
                        self.latch_fault('SDK arm order differs from hardware command order')
                        return
                    self.register_names = list(reply.joint_names)
                    self.register_kind = 'Goal_Position'
                else:
                    if len(reply.values) != len(self.names):
                        return
                    values = dict(zip(self.register_names, reply.values))
                    if self.register_kind == 'Goal_Position':
                        if self.stopping and self.goal_ticks and values != self.goal_ticks:
                            self.reset_stop_window()
                        self.goal_ticks = values
                        self.register_at = now
                        if self.mode == 'wrist' and self.passive_goals and any(
                                values[n] != v for n, v in self.passive_goals.items()):
                            self.latch_fault('Unselected joint Goal_Position changed in wrist mode')
                            self.request_stop(self.reason)
                        self.register_kind = 'Present_Position'
                    else:
                        self.present_ticks = values
                        self.present_at = now
                        self.register_kind = 'Goal_Position'
            except Exception as exc:
                self.get_logger().warning(f'Register observation failed: {exc}')
            finally:
                self.register_request = None
            return
        if not self.register_names:
            if not self.info_client.service_is_ready():
                return
            self.register_kind = 'info'
            self.register_request = self.info_client.call_async(RobotInfo.Request(cmd_type='group', name='arm'))
        elif self.register_client.service_is_ready():
            self.register_request = self.register_client.call_async(RegisterValues.Request(
                cmd_type='group', name='arm', reg=self.register_kind))
        else:
            return
        self.register_started = now

    def readiness_error(self):
        now = time.monotonic()
        if not self.hardware_ready:
            return 'Hardware interface not ready'
        if self.switching:
            return 'Controller mode switch in progress'
        if now - self.command_at >= self.feedback_timeout:
            return 'Last published command observation expired'
        if self.require_registers and now - self.register_at >= self.register_timeout:
            return 'Device Goal_Position readback expired / SDK joint mapping unavailable'
        if now - self.feedback_at >= self.feedback_timeout:
            return 'SDK feedback expired; physical stop unconfirmed'
        if now - self.controller_at >= self.feedback_timeout:
            return 'JTC state expired; controller stop unconfirmed'
        if now - self.heartbeat_at >= self.heartbeat_timeout:
            return 'RViz authorization heartbeat expired'
        for name, (lower, upper) in self.limits.items():
            if not lower <= self.feedback[name] <= upper:
                return f'Measured {name} outside model limits'
        if not self.client.server_is_ready():
            return 'JTC action unavailable'
        return ''

    async def bounded(self, future, seconds):
        """Bound service waits, without blocking heartbeat and cancellation."""
        completed = Future()
        def done(source):
            if not completed.done():
                if source.exception():
                    completed.set_exception(source.exception())
                else:
                    completed.set_result(source.result())
        future.add_done_callback(done)
        def timeout():
            if not completed.done():
                completed.set_result(None)
        timer = self.create_timer(seconds, timeout, callback_group=self.group)
        try:
            return await completed
        finally:
            self.destroy_timer(timer)

    async def set_enabled(self, request, response):
        if not request.data:
            self.request_stop('Operator stop / execution disabled')
            response.success = True
            response.message = ('Stop requested; waiting for controller result and feedback'
                                if self.busy else 'Execution disabled; existing hold unchanged')
            return response
        revision = self.epoch
        error = self.readiness_error()
        error = error or self.hold_error()
        if self.busy or self.stopping or self.fault_latched:
            error = 'Previous action/fault unresolved; execution remains disabled'
        if not error and not self.stationary():
            error = 'Waiting for fresh stationary feedback before authorization'
        if not error:
            try:
                if not self.list_client.service_is_ready():
                    error = 'Controller manager unavailable'
                else:
                    reply = await self.bounded(
                        self.list_client.call_async(ListControllers.Request()), self.stop_timeout)
                    if reply is None or not any(c.name == self.mode + '_controller' and c.state == 'active'
                                                for c in reply.controller):
                        error = 'Selected controller is not active'
            except Exception as exc:
                error = f'Controller state check failed: {exc}'
        error = error or self.readiness_error()
        if revision != self.epoch or self.busy or self.stopping or self.fault_latched:
            error = 'Authorization interrupted by stop, action or fault'
        response.success = not bool(error)
        if response.success:
            self.enabled = True
            self.stop_requested = False
            self.reason = 'Execution authorized; waiting for a new trajectory'
        response.message = error or self.reason
        self.publish_status()
        return response

    async def set_wrist_mode(self, request, response):
        wanted = 'wrist' if request.data else 'arm'
        if wanted == self.mode:
            response.success = True
            response.message = 'Mode unchanged; no controller or motor write'
            return response
        error = self.readiness_error() or self.hold_error()
        if self.enabled or self.busy or self.stopping or self.fault_latched or self.switching:
            error = 'Disable execution and resolve the previous action/fault before switching'
        if not error and not self.stationary():
            error = 'Fresh stationary observations required before switching'
        target_names = ('wrist_angle',) if wanted == 'wrist' else self.names
        if not error and any(abs(self.last_commands[n] - self.feedback[n]) > self.jump_tolerance
                             for n in target_names):
            error = 'Command/measurement gap too large for controller handover'
        if error or not self.switch_client.service_is_ready():
            response.message = error or 'Controller manager unavailable'
            return response
        self.epoch += 1
        revision = self.epoch
        self.switching = True
        self.reason = f'Switching {self.mode} to {wanted}; execution disabled'
        try:
            req = SwitchController.Request(activate_controllers=[wanted + '_controller'],
                deactivate_controllers=[self.mode + '_controller'], strictness=SwitchController.Request.STRICT)
            req.timeout.sec = 3
            reply = await self.bounded(self.switch_client.call_async(req), 4.0)
            if reply is None or not reply.ok:
                self.latch_fault('Controller switch failed/unknown; explicit recovery required')
                response.message = self.reason
                return response
            self.mode = wanted
            self.client = self.wrist_client if wanted == 'wrist' else self.arm_client
            self.reference = self.output = {}
            self.controller_at = -math.inf
            self.history.clear()
            self.passive_goals = ({n: self.goal_ticks[n] for n in self.names[:-1]}
                                  if wanted == 'wrist' and self.goal_ticks else {})
            self.reason = f'{wanted} selected; awaiting fresh controller state, execution remains disabled'
            response.success = revision == self.epoch
            response.message = self.reason if response.success else 'Switch completed but interrupted; still disabled'
        finally:
            self.switching = False
            self.publish_status()
        return response

    def trajectory_error(self, goal):
        trajectory = goal.trajectory
        expected = self.active_names()
        if len(trajectory.joint_names) != len(expected) or set(trajectory.joint_names) != set(expected):
            return 'Trajectory joints must match the explicitly selected controller'
        if not trajectory.points:
            return 'Empty trajectory'
        if any(n not in self.last_commands for n in expected):
            return 'Missing last command; no implicit initialization'
        # JTC starts interpolation at measured state even when the first point is
        # in the future. Reject the command-to-measurement gap before forwarding.
        for n in expected:
            if abs(self.last_commands[n] - self.feedback[n]) > self.jump_tolerance:
                return f'{n}: measured start would rebase the previous command'
        previous = -1
        for point in trajectory.points:
            t = point.time_from_start.sec * 1000000000 + point.time_from_start.nanosec
            if t <= previous or len(point.positions) != len(expected):
                return 'Invalid trajectory time/position dimensions'
            previous = t
            for field in ('velocities', 'accelerations', 'effort'):
                values = getattr(point, field)
                if values and (len(values) != len(expected) or not all(math.isfinite(v) for v in values)):
                    return f'Invalid {field} in trajectory'
            for name, value in zip(trajectory.joint_names, point.positions):
                low, high = self.limits[name]
                if not math.isfinite(value) or not low <= value <= high:
                    return f'{name}: invalid/out-of-limit trajectory'
        first = trajectory.points[0]
        if first.time_from_start.sec == 0 and first.time_from_start.nanosec == 0:
            for name, value in zip(trajectory.joint_names, first.positions):
                if abs(value - self.feedback[name]) > self.start_tolerance:
                    return f'{name}: planned start differs from measured state'
                if abs(value - self.last_commands[name]) > self.jump_tolerance:
                    return f'{name}: planned start differs from previous command'
        return ''

    def accept_goal(self, goal, mode='arm'):
        error = self.readiness_error()
        error = error or self.hold_error()
        if mode != self.mode:
            error = 'Select the matching controller mode before planning/executing'
        if not error:
            error = self.trajectory_error(goal)
        if not self.enabled or self.busy or self.fault_latched or error:
            self.get_logger().warning(f'Trajectory rejected: {error or "not authorized / busy"}')
            if not self.busy and not self.fault_latched:
                self.reason = f'Trajectory rejected: {error or "not authorized"}'
                self.publish_status()
            return GoalResponse.REJECT
        # Reserve immediately, before any asynchronous forwarding can race a stop.
        self.busy = True
        self.epoch += 1
        self.pending_since = time.monotonic()
        self.stop_requested = False
        self.cancel_sent = False
        self.stopping = False
        self.reason = 'Trajectory reserved; forwarding unchanged to JTC'
        self.last_plan = dict(joints=list(goal.trajectory.joint_names),
            first=list(goal.trajectory.points[0].positions),
            target=list(goal.trajectory.points[-1].positions))
        return GoalResponse.ACCEPT

    def cancel_goal(self, goal_handle):
        if self.upstream is not None and goal_handle.goal_id != self.upstream.goal_id:
            return CancelResponse.REJECT
        self.request_stop('Upstream action canceled')
        return CancelResponse.ACCEPT

    def request_stop(self, reason):
        self.epoch += 1
        self.enabled = False
        # Idempotent: no active action -> no cancel, no SDK command, no hold reset.
        if self.busy and not self.stop_requested:
            self.stop_requested = True
            self.stopping = True
            self.stop_since = time.monotonic()
            self.reset_stop_window()
            self.reason = reason
            self.get_logger().warning(f'{reason}; feedback={self.feedback}, JTC={self.reference}')
            self.moveit_stop.publish(String(data='stop'))
        elif not self.busy and not self.fault_latched:
            self.reason = reason + '; existing hold unchanged'
        self.cancel_downstream()
        self.publish_status()

    def cancel_downstream(self):
        if self.stop_requested and self.downstream is not None and not self.cancel_sent:
            self.cancel_sent = True
            future = self.downstream.cancel_goal_async()
            def acknowledged(reply):
                try:
                    result = reply.result()
                    if not result.goals_canceling:
                        self.get_logger().warning('JTC cancel not acknowledged; awaiting terminal result')
                except Exception as exc:
                    self.latch_fault(f'JTC cancel RPC failed: {exc}')
            future.add_done_callback(acknowledged)

    def latch_fault(self, reason):
        if not self.fault_latched:
            self.get_logger().error(reason)
        self.fault_latched = True
        self.enabled = False
        self.reason = reason

    async def execute(self, goal_handle):
        self.upstream = goal_handle
        self.last_plan['action_uuid'] = bytes(goal_handle.goal_id.uuid).hex()
        result = FollowJointTrajectory.Result()
        result.error_code = result.INVALID_GOAL
        try:
            if self.stop_requested or not self.enabled or self.readiness_error() or self.trajectory_error(goal_handle.request):
                result.error_string = 'Stopped before forwarding; no JTC goal was sent'
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                else:
                    goal_handle.abort()
                return result
            def feedback(message):
                if goal_handle.is_active:
                    goal_handle.publish_feedback(message.feedback)
            # Forward original positions, times and tolerances without interpolation.
            self.downstream = await self.client.send_goal_async(
                goal_handle.request, feedback_callback=feedback)
            self.pending_since = None
            if not self.downstream.accepted:
                result.error_string = 'JTC rejected trajectory'
                goal_handle.abort()
                return result
            # A stop while send_goal was awaiting acceptance must cancel it now.
            self.cancel_downstream()
            reply = await self.downstream.get_result_async()
            result = reply.result
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif self.stop_requested or reply.status != GoalStatus.STATUS_SUCCEEDED:
                self.enabled = False
                if not self.stopping:
                    self.stopping = True
                    self.stop_since = time.monotonic()
                    self.reset_stop_window()
                self.reason = f'JTC terminated: status={reply.status}, code={result.error_code}, {result.error_string}'
                self.get_logger().warning(self.reason)
                goal_handle.abort()
            else:
                self.reason = 'Trajectory succeeded; JTC retains final commanded point'
                goal_handle.succeed()
            return result
        except Exception as exc:
            self.latch_fault(f'Action transport failed; physical stop unconfirmed: {exc}')
            self.request_stop(self.reason)
            result.error_string = self.reason
            if goal_handle.is_active:
                goal_handle.abort()
            return result
        finally:
            # Keep a fault latched if transport could not establish terminal state.
            self.downstream = self.upstream = None
            self.pending_since = None
            self.busy = False
            if self.stopping:
                self.reset_stop_window()
            self.publish_status()

    def watchdog(self):
        if self.enabled or self.busy:
            error = self.readiness_error()
            if error:
                self.request_stop(error)
        if not self.busy and not self.switching and not self.stopping and self.hardware_ready and (
                time.monotonic() - self.command_at < self.feedback_timeout and
                time.monotonic() - self.feedback_at < self.feedback_timeout and
                time.monotonic() - self.command_changed_at >= 0.6 and
                all(n in self.last_commands for n in self.names) and
                (not self.require_registers or (
                    time.monotonic() - self.register_at < self.register_timeout and
                    time.monotonic() - self.present_at < self.register_timeout))) and self.hold_error():
            self.latch_fault(self.hold_error())
            self.request_stop(self.reason)
        now = time.monotonic()
        if self.pending_since is not None and now - self.pending_since > self.stop_timeout:
            self.latch_fault('JTC acceptance timeout; reserved action unresolved')
            self.request_stop(self.reason)
        if self.stopping and now - self.stop_since > self.stop_timeout:
            self.latch_fault('JTC stop timeout; physical stop unconfirmed; execution locked')
        if self.stopping and not self.busy and self.stationary() and not self.hold_error() and (
                self.controller_at > self.stop_observe_after and
                (not self.require_registers or self.register_at > self.stop_observe_after)):
            self.stopping = False
        self.publish_status()

    def stationary(self):
        now = time.monotonic()
        return bool(self.history and now - self.feedback_at < self.feedback_timeout and
                    self.history[-1][0] - self.history[0][0] >= 0.5 and
                    all(max(row[1][j] for row in self.history) -
                        min(row[1][j] for row in self.history) < 0.003 for j in range(4)))

    def publish_status(self):
        now = time.monotonic()
        state = ('FAULT' if self.fault_latched else 'STOPPING' if self.stopping else
                 'EXECUTING' if self.busy else 'READY' if self.enabled else 'DISABLED')
        self.enabled_pub.publish(Bool(data=self.enabled))
        self.status_pub.publish(String(data=json.dumps(dict(
            state=state, reason=self.reason, stationary_observed=self.stationary(),
            mode=self.mode, switching=self.switching, hold_error=self.hold_error(),
            last_plan=self.last_plan, last_change=self.last_change,
            last_published_command=self.last_commands,
            device_goal_ticks=self.goal_ticks, device_present_ticks=self.present_ticks,
            register_age=now-self.register_at if self.goal_ticks else None,
            hardware_ready=self.hardware_ready,
            feedback_age=now-self.feedback_at if self.feedback else None,
            feedback=self.feedback, reference=self.reference, output=self.output), allow_nan=False)))


def main():
    # Keep transport alive long enough for a normal SIGTERM/SIGINT cancel.
    # SIGKILL/power failure still requires device-side measures.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ArmExecutionSupervisor()
    exiting = False
    def shutdown_requested(_signum, _frame):
        nonlocal exiting
        exiting = True
    signal.signal(signal.SIGINT, shutdown_requested)
    signal.signal(signal.SIGTERM, shutdown_requested)
    try:
        while rclpy.ok() and not exiting:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        # Normal shutdown asks JTC to cancel while ROS transport is still usable.
        # It cannot replace device-side protection against process/power loss.
        node.request_stop('Supervisor shutting down')
        until = time.monotonic() + node.stop_timeout
        while (node.busy or node.stopping) and time.monotonic() < until and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
