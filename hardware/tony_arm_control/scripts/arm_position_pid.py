#!/usr/bin/env python3
"""Persist one position PID for the four arm axes and reconcile SDK RAM registers."""
import json
import os
from pathlib import Path
import tempfile
import threading

import rclpy
from interbotix_xs_msgs.srv import RegisterValues
from rcl_interfaces.msg import SetParametersResult
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

KEYS = ('p', 'i', 'd')
DEFAULT = dict(zip(KEYS, (640, 800, 1000)))
PATH = Path(os.environ.get('XDG_CONFIG_HOME') or Path.home()/'.config') / 'tony_arm_control/position_pid.json'


def validate(gains):
    if set(gains) != set(KEYS) or any(type(v) is not int or not 0 <= v <= 16383 for v in gains.values()):
        raise ValueError('P, I, D must be integers in [0, 16383]')
    return gains


def store(path, settings):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as tmp:
        try:
            json.dump(settings, tmp, indent=2)
            tmp.flush()
            os.fsync(tmp.fileno())
            os.replace(tmp.name, path)
            fd = os.open(path.parent, os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        finally:
            Path(tmp.name).unlink(missing_ok=True)


class PositionPID(Node):
    def __init__(self):
        super().__init__('arm_position_pid')
        if PATH.exists():
            settings = json.loads(PATH.read_text())
            self.arm = validate(settings['arm'])
            self.gripper = validate(settings['gripper'])
        else:
            self.arm, self.gripper = DEFAULT.copy(), DEFAULT.copy()
            store(PATH, {'arm': self.arm, 'gripper': self.gripper})
        for key in KEYS:
            self.declare_parameter(key, self.arm[key], ignore_override=True)
        self.add_on_set_parameters_callback(self.save)
        group = MutuallyExclusiveCallbackGroup()
        self.reader = self.create_client(RegisterValues, '/px100/get_motor_registers', callback_group=group)
        self.writer = self.create_client(RegisterValues, '/px100/set_motor_registers', callback_group=group)
        self.status = self.create_publisher(String, '/arm_debug/position_pid',
                                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer = self.create_timer(3.0, self.reconcile)
        self.trigger = self.create_guard_condition(self.reconcile)
        self.trigger.trigger()

    def save(self, params):
        gains = self.arm.copy()
        for p in params:
            if p.name in KEYS:
                gains[p.name] = p.value
        try:
            validate(gains)
            if gains != self.arm:
                store(PATH, {'arm': gains, 'gripper': self.gripper})
                self.arm = gains
            self.trigger.trigger()
            return SetParametersResult(successful=True)
        except (ValueError, OSError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))

    def register(self, client, **kwargs):
        if not client.service_is_ready():
            raise RuntimeError('等待舵机 SDK')
        done = threading.Event()
        future = client.call_async(RegisterValues.Request(**kwargs))
        future.add_done_callback(lambda _: done.set())
        if not done.wait(2.0):
            client.remove_pending_request(future)
            raise RuntimeError('等待读回舵机寄存器')
        return future.result().values

    def reconcile(self):
        try:
            for kind, name, count, gains in [('group', 'arm', 4, self.arm), ('single', 'gripper', 1, self.gripper)]:
                for key in KEYS:
                    req = dict(cmd_type=kind, name=name, reg=f'Position_{key.upper()}_Gain')
                    values = self.register(self.reader, **req)
                    if len(values) != count or any(not 0 <= v <= 16383 for v in values):
                        raise RuntimeError(f'{name} {key.upper()} 读回无效')
                    expected = [gains[key]] * count
                    if list(values) != expected:
                        self.register(self.writer, **req, value=gains[key])
                        if list(self.register(self.reader, **req)) != expected:
                            raise RuntimeError(f'{name} {key.upper()} 写后读回不一致')
            detail = '四轴已读回'
        except Exception as exc:
            detail = str(exc)
        self.status.publish(String(data=json.dumps({'arm': self.arm, 'status': detail}, ensure_ascii=False)))


def main():
    rclpy.init()
    node = PositionPID()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
