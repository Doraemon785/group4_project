"""Own and replace the complete test stack without resetting the manager itself."""
import json
import fcntl
import hashlib
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
import uuid
from datetime import datetime
from urllib.parse import urlparse

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from .common import latched, publish_json, stamp_seconds

STARTUP_TIMEOUT = 'Startup timed out; inspect generation log, then retry full reset.'


class TrafficSessionManager(Node):
    def __init__(self):
        super().__init__('traffic_session_manager')
        self.real = self.declare_parameter('real', False).value
        self.fixed_field = self.real
        self.arguments = {}
        for name, default in [('gui', True), ('rviz', True), ('initial_stop', False),
                              ('gazebo_master_uri', 'http://127.0.0.1:11370')]:
            value = self.declare_parameter(name, default).value
            self.arguments[name] = str(value).lower() if isinstance(value, bool) else str(value)
        self.stack_launch = 'traffic_test_stack.launch.py'
        self.topology = self.declare_parameter('topology', False).value
        if self.topology:
            self.stack_launch = 'topological_test_stack.launch.py'
            for name, default in [('scene_scale_x', 1.), ('scene_scale_y', 1.),
                                  ('scenario_enabled', True), ('autostart_mission', False)]:
                value = self.declare_parameter(name, default).value
                self.arguments[name] = str(value).lower() if isinstance(value, bool) else str(value)
        if self.declare_parameter('full_course', False).value:
            if not self.topology:
                raise ValueError('Full course requires topology supervision')
            self.stack_launch = 'full_course.launch.py'
            self.arguments.pop('initial_stop', None)
            self.arguments['events'] = self.arguments.pop('scenario_enabled')
            self.arguments['autostart'] = self.arguments.pop('autostart_mission')
            self.arguments['domain_id'] = os.environ.get('ROS_DOMAIN_ID', '205')
            self.arguments['arm_execution'] = self.declare_parameter('arm_execution', 'sparse_jtc').value
            self.arguments['legacy_scene'] = str(self.declare_parameter('legacy_scene', False).value).lower()
            surveyed = self.declare_parameter('use_surveyed_field', True).value
            self.arguments['use_surveyed_field'] = str(surveyed).lower()
            self.fixed_field = self.real or (surveyed and self.arguments['legacy_scene'] == 'false')
        elif self.topology:
            self.arguments['legacy_scene'] = str(self.declare_parameter('legacy_scene', False).value).lower()
        if self.real:
            if self.stack_launch != 'full_course.launch.py':
                raise ValueError('Physical session requires the full course')
            self.arguments.pop('gazebo_master_uri')
            self.arguments.update(real='true', managed_child='true', autostart='false',
                                  enable_motion=str(self.declare_parameter('enable_motion', False).value).lower(),
                                  map_view=str(self.declare_parameter('map_view', True).value).lower())
        self.required_topics = ['clock', 'map', 'traffic']
        if self.real:
            self.required_topics.remove('clock')
        if self.topology:
            self.required_topics.append('mission')
            if self.arguments['legacy_scene'] == 'true':
                self.required_topics.append('scenario')
        key = (os.environ.get('ROS_DOMAIN_ID', '0') + self.arguments.get('gazebo_master_uri', ':real')).encode()
        self.owner_lock = open('/tmp/tony_traffic_owner_' + hashlib.sha256(key).hexdigest()[:16] + '.lock', 'a')
        try:
            fcntl.flock(self.owner_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError('A test manager already owns this ROS domain and Gazebo master.') from error
        self.lock = threading.RLock()
        self.quit = threading.Event()
        self.restart = threading.Event()
        self.phase = 'starting'
        self.generation = 0
        self.process = None
        self.log_path = ''
        self.server_exit_file = None
        self.error = ''
        self.clock_value = None
        self.map_stamp = None
        self.traffic = None
        self.observed = {}
        self.lifecycle_ready = False
        self.lifecycle_future = None
        self.next_lifecycle = 0.
        self.localization_steps = ()
        self.localization_future = None
        self.calibration_token = None
        if self.real and self.arguments['enable_motion'] == 'true':
            self.calibration_request = self.create_publisher(String, '/course/native_turn_request', 1)
            self.create_subscription(String, '/course/native_turn_result', self.on_calibration, 5)
        else:
            self.calibration_request = None
        self.start_time = time.monotonic()
        self.root = Path('/tmp/tony_traffic_sessions') / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        self.root.mkdir(parents=True)
        self.publisher = self.create_publisher(String, '/traffic/test/session', latched())
        self.create_service(Trigger, '/traffic/test/reset', self.reset)
        self.prepare_reset = self.create_client(Trigger, '/mission/prepare_reset') if self.real else None
        if self.real:
            # The physical JTC outlives the workstation course, including RViz
            # trajectories which the mission node may not own.
            self.cancel_arm = self.create_client(
                CancelGoal, '/px100/arm_controller/follow_joint_trajectory/_action/cancel_goal')
        if self.fixed_field:
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_localized,
                                     qos_profile_sensor_data)
            self.amcl_state = self.create_client(GetState, '/amcl/get_state')
            self.amcl_initialize = self.create_client(Empty, '/reinitialize_global_localization')
            self.amcl_update = self.create_client(Empty, '/request_nomotion_update')
        if not self.real:
            self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched())
        self.create_subscription(String, '/traffic/state', self.on_traffic, latched())
        if self.topology:
            self.create_subscription(String, '/mission/state', self.on_mission, latched())
            self.create_subscription(String, '/scenario/state', self.on_scenario, latched())
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')
        self.create_timer(.25, self.tick)
        self.worker = threading.Thread(target=self.run, name='traffic-stack-owner', daemon=True)
        self.worker.start()

    def on_clock(self, message):
        with self.lock:
            self.clock_value = stamp_seconds(message.clock)
            self.observed['clock'] = time.monotonic()

    def on_map(self, message):
        with self.lock:
            if message.info.width and message.info.height:
                self.map_stamp = stamp_seconds(message.header.stamp)
                self.observed['map'] = time.monotonic()

    def on_localized(self, message):
        if message.header.frame_id == 'map':
            with self.lock:
                self.observed['localized'] = time.monotonic()

    def on_traffic(self, message):
        with self.lock:
            self.traffic = json.loads(message.data)
            self.observed['traffic'] = time.monotonic()

    def reset(self, request, response):
        with self.lock:
            response.success = True
            if self.restart.is_set():
                response.message = '正在复位，已合并重复请求。'
                return response
            self.phase = 'stopping'
            self.restart.set()
            if self.real:
                for client, req in ((self.prepare_reset, Trigger.Request()),
                                    (self.cancel_arm, CancelGoal.Request())):
                    if client.service_is_ready():
                        try:
                            # Only the request is needed. A missing response from
                            # a dying node must not leave a pending future.
                            client.remove_pending_request(client.call_async(req))
                        except Exception as error:
                            self.get_logger().warning(f'{client.srv_name}: {error}')
            response.message = '整套课程正在复位，已打开的 RViz 将重新加载。'
            return response

    def on_mission(self, message):
        with self.lock:
            if json.loads(message.data).get('ready'):
                self.observed['mission'] = time.monotonic()
            elif self.fixed_field:
                self.observed.pop('mission', None)

    def report_ready(self):
        self.phase = 'ready'
        self.error = ''
        self.get_logger().info(f'Test generation {self.generation} ready; log: {self.log_path}')

    def on_scenario(self, message):
        with self.lock:
            self.observed['scenario'] = time.monotonic()

    def advance_reset_localization(self):
        if not self.localization_steps or self.map_stamp is None:
            return
        client, request = self.localization_steps[0]
        if self.localization_future is None:
            if client.service_is_ready():
                self.localization_future = client.call_async(request)
            return
        if not self.localization_future.done():
            return
        future, self.localization_future = self.localization_future, None
        try:
            result = future.result()
            if client is self.amcl_state and result.current_state.id != 3:
                return
        except Exception as error:
            self.phase = 'error'
            self.error = f'自动 AMCL 定位失败（{client.srv_name}）：{error}'
            self.localization_steps = ()
            return
        self.localization_steps = self.localization_steps[1:]
        if client is self.amcl_initialize:
            self.get_logger().info(f'Test generation {self.generation}: AMCL particles reinitialized')
        elif client is self.amcl_update:
            self.get_logger().info(f'Test generation {self.generation}: AMCL stationary scan requested')

    def on_calibration(self, message):
        result = json.loads(message.data)
        with self.lock:
            if result.get('kind') == 'calibration' and result.get('token') == self.calibration_token:
                self.calibration_token = None
                self.get_logger().info(f"COURSE_GYRO_BIAS {result['gyro_bias']:+.6f} rad/s")

    def tick(self):
        with self.lock:
            now = time.monotonic()
            if self.fixed_field:
                # The course's readiness already includes AMCL TF, the live footprint,
                # traffic and active Nav2. A duplicate lifecycle query can wait for
                # a service endpoint from the previous generation indefinitely.
                startup_timeout = self.phase == 'error' and self.error == STARTUP_TIMEOUT
                if self.phase in ('starting', 'initial_pose') or startup_timeout:
                    self.advance_reset_localization()
                    if self.phase == 'error' and self.error != STARTUP_TIMEOUT:
                        pass
                    elif self.localization_steps:
                        self.phase = 'initial_pose'
                        self.error = ('等待 AMCL 从固定起点定位。' if self.real else
                                      '课程复位：等待 AMCL 和固定地图就绪，随后自动全局定位。')
                        if now - self.start_time > 90.:
                            self.phase = 'error'
                            self.error = '课程复位：等待自动 AMCL 定位服务超时。'
                    elif self.calibration_token is not None:
                        publish_json(self.calibration_request, dict(
                            kind='calibration', token=self.calibration_token))
                        self.error = '请保持底盘静止，正在校准陀螺仪零偏。'
                        if now - self.start_time > 90.:
                            self.phase = 'error'
                            self.error = '陀螺仪零偏校准超时。'
                    elif now - self.observed.get('mission', -math.inf) < 3.:
                        self.report_ready()
                    elif self.map_stamp is not None and 'localized' not in self.observed:
                        self.phase = 'initial_pose'
                        self.error = ('等待 AMCL 从固定起点取得激光位姿。' if self.real else
                                      '已请求 AMCL 全局定位，等待激光位姿。请在地图上核对粒子分布。'
                                      if self.generation > 1 else
                                      '等待 AMCL 定位。将车放入场内后启动全局定位，并在地图上核对粒子分布。')
                    elif self.phase == 'initial_pose':
                        self.start_time = now
                        self.phase = 'starting'
                        self.error = ''
                    elif not startup_timeout and now - self.start_time > 90.:
                        self.phase = 'error'
                        self.error = STARTUP_TIMEOUT
            elif self.phase in ('starting', 'ready'):
                if self.lifecycle_future is not None and self.lifecycle_future.done():
                    try:
                        self.lifecycle_ready = self.lifecycle_future.result().current_state.id == 3
                    except Exception:
                        self.lifecycle_ready = False
                    self.lifecycle_future = None
                if now >= self.next_lifecycle and self.lifecycle_future is None and self.lifecycle.service_is_ready():
                    self.lifecycle_future = self.lifecycle.call_async(GetState.Request())
                    self.next_lifecycle = now + 1.
                fresh = all(now - self.observed.get(key, 0.) < 3. for key in self.required_topics)
                sensors = bool(self.traffic)
                map_current = self.clock_value is not None and self.map_stamp is not None and self.map_stamp <= self.clock_value + .5
                if self.phase == 'starting' and fresh and sensors and map_current and self.lifecycle_ready:
                    self.report_ready()
                elif self.phase == 'starting' and now - self.start_time > 90.:
                    self.phase = 'error'
                    self.error = STARTUP_TIMEOUT
            publish_json(self.publisher, dict(phase=self.phase, generation=self.generation, real=self.real,
                         stack_pid=self.process.pid if self.process else None,
                         log_path=self.log_path, error=self.error))

    @staticmethod
    def group_alive(pgid):
        # Ignore unreaped zombies; never touch processes outside this owned group.
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            try:
                fields = (entry / 'stat').read_text().rsplit(')', 1)[1].split()
                if int(fields[2]) == pgid and fields[0] != 'Z':
                    return True
            except (OSError, ValueError, IndexError):
                pass
        return False

    def stop_stack(self):
        process = self.process
        if process is None:
            return
        for sig, grace in [(signal.SIGINT, 6.), (signal.SIGTERM, 3.), (signal.SIGKILL, 2.)]:
            if not self.group_alive(process.pid):
                break
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + grace
            while time.monotonic() < deadline and self.group_alive(process.pid):
                process.poll()
                time.sleep(.1)
        process.wait(timeout=2.)
        if self.group_alive(process.pid):
            raise RuntimeError('Old process group did not stop; refusing to launch a duplicate stack.')
        with self.lock:
            self.process = None

    def start_stack(self):
        with self.lock:
            if not self.real:
                master = urlparse(self.arguments['gazebo_master_uri'])
                try:
                    with socket.create_connection((master.hostname, master.port or 11345), timeout=.3):
                        pass
                except OSError:
                    pass
                else:
                    raise RuntimeError('Gazebo master port is already occupied; refusing to attach to another scene.')
            self.generation += 1
            self.phase = 'starting'
            self.error = ''
            self.clock_value = self.map_stamp = self.traffic = None
            self.observed.clear()
            self.lifecycle_ready = False
            if self.lifecycle_future is not None:
                self.lifecycle_future.cancel()
            self.lifecycle_future = None
            if self.localization_future is not None:
                self.localization_future.cancel()
            self.localization_future = None
            self.localization_steps = (
                (self.amcl_state, GetState.Request()),
                *(() if self.real else ((self.amcl_initialize, Empty.Request()),)),
                (self.amcl_update, Empty.Request()),
            ) if self.fixed_field and (self.real or self.generation > 1) else ()
            self.calibration_token = uuid.uuid4().hex if self.calibration_request else None
            self.next_lifecycle = 0.
            self.start_time = time.monotonic()
            self.log_path = str(self.root / f'generation-{self.generation:04d}.log')
            self.server_exit_file = None if self.real else self.root / f'generation-{self.generation:04d}.gzserver-exit'
            command = ['ros2', 'launch', 'tony_slam', self.stack_launch]
            command += [f'{key}:={value}' for key, value in self.arguments.items()]
            env = dict(os.environ)
            if self.server_exit_file is not None:
                env['TONY_GAZEBO_EXIT_FILE'] = str(self.server_exit_file)
            with open(self.log_path, 'w') as log:
                self.process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                                start_new_session=True, env=env)
            (self.root / f'generation-{self.generation:04d}.json').write_text(json.dumps(
                dict(command=command, stack_pid=self.process.pid,
                     ros_domain_id=os.environ.get('ROS_DOMAIN_ID', '0'), log_path=self.log_path), indent=2))
            self.get_logger().info(f'Starting generation {self.generation}: {self.log_path}')

    def run(self):
        try:
            self.restart.set()
            while not self.quit.wait(.1):
                try:
                    if self.restart.is_set():
                        # Let the requesting RViz receive the service acknowledgement first.
                        if self.quit.wait(.5):
                            break
                        self.stop_stack()
                        if self.quit.is_set():
                            break
                        with self.lock:
                            self.restart.clear()
                            self.start_stack()
                    elif self.phase != 'error' and self.server_exit_file and self.server_exit_file.exists():
                        with self.lock:
                            self.error = self.server_exit_file.read_text()
                            self.phase = 'error'
                            self.get_logger().error(self.error)
                    elif self.process is not None and self.process.poll() is not None:
                        with self.lock:
                            self.phase = 'error'
                            self.error = 'Test launch exited; inspect its log and use full reset to retry.'
                except Exception as error:
                    with self.lock:
                        self.phase = 'error'
                        self.error = str(error)
                        self.restart.clear()
        finally:
            if self.quit.is_set():
                self.stop_stack()

    def close(self):
        self.quit.set()
        self.worker.join(timeout=16.)
        # Also clean up when the worker previously exited on an error.
        if not self.worker.is_alive():
            self.stop_stack()
        self.owner_lock.close()


def main():
    rclpy.init()
    node = TrafficSessionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
