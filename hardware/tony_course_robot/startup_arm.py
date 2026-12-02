#!/usr/bin/env python3
"""Initialize the SDK's position group at the supported pose and reconcile JTC."""
import argparse
from time import monotonic

import rclpy
from controller_manager_msgs.srv import (
    ConfigureController, ListControllers, LoadController, SwitchController)
from interbotix_xs_msgs.srv import OperatingModes, RegisterValues, RobotInfo

ARM = ('waist', 'shoulder', 'elbow', 'wrist_angle')
CONTROLLER = 'arm_controller'
MANAGER = '/px100/controller_manager/'


class Startup:
    def __init__(self, node):
        self.node = node

    def call(self, kind, name, request):
        client = self.node.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=5):
                raise TimeoutError(f'服务不可达 {name}')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
            if not future.done():
                future.cancel()
                raise TimeoutError(f'服务无回复 {name}')
            return future.result()
        finally:
            self.node.destroy_client(client)

    def read(self, kind, name, request):
        for attempt in range(3):
            try:
                return self.call(kind, name, request)
            except TimeoutError:
                if attempt == 2:
                    raise

    def register(self, joint, name, value=None):
        suffix = 'get' if value is None else 'set'
        rpc = self.read if value is None else self.call
        reply = rpc(RegisterValues, f'/px100/{suffix}_motor_registers',
                          RegisterValues.Request(cmd_type='single', name=joint, reg=name,
                                                 value=0 if value is None else value))
        if value is not None:
            return None
        if len(reply.values) != 1:
            raise RuntimeError(f'{joint} 无法读回 {name}')
        return reply.values[0]

    def servo(self, joint):
        read = lambda name: self.register(joint, name)
        present, torque, fault, mode, low, high = (
            read(name) for name in ('Present_Position', 'Torque_Enable', 'Hardware_Error_Status',
                                    'Operating_Mode', 'Min_Position_Limit', 'Max_Position_Limit'))
        if fault or mode != 3 or not low <= present <= high:
            raise RuntimeError(f'{joint} 不适合按当前位置上电，位置={present}，报警={fault}，模式={mode}')
        return present, torque

    def info(self, kind, name):
        return self.read(RobotInfo, '/px100/get_robot_info', RobotInfo.Request(cmd_type=kind, name=name))

    def controller(self):
        states = self.read(ListControllers, MANAGER+'list_controllers', ListControllers.Request())
        return next((row.state for row in states.controller if row.name == CONTROLLER), None)

    def switch(self, active):
        req = SwitchController.Request(strictness=SwitchController.Request.STRICT)
        req.timeout.sec = 3
        if active:
            req.activate_controllers = [CONTROLLER]
        else:
            req.deactivate_controllers = [CONTROLLER]
        return self.call(SwitchController, MANAGER+'switch_controller', req)

    def reconcile_controller(self):
        # A missing DDS reply does not mean a state change failed. Re-read first.
        deadline = monotonic() + 35
        while monotonic() < deadline:
            try:
                state = self.controller()
                if state == 'active':
                    return
                if state is None:
                    self.call(LoadController, MANAGER+'load_controller', LoadController.Request(name=CONTROLLER))
                elif state == 'unconfigured':
                    self.call(ConfigureController, MANAGER+'configure_controller',
                              ConfigureController.Request(name=CONTROLLER))
                elif state == 'inactive':
                    self.switch(True)
                else:
                    raise RuntimeError(f'未知的 JTC 状态 {state}')
                rclpy.spin_once(self.node, timeout_sec=.2)
            except TimeoutError as error:
                print(error, flush=True)
        raise RuntimeError('JTC 未进入 active')

    def prepare(self, supported, controller_running=True):
        sdk = self.info('group', 'arm')
        if tuple(sdk.joint_names) != ARM:
            raise RuntimeError(f'意外的 arm 组关节 {sdk.joint_names}')
        hand = self.info('single', 'gripper')
        if hand.mode not in ('position', 'linear_position'):
            raise RuntimeError(f'夹爪 SDK 模式异常 {hand.mode!r}')
        servos = {joint: self.servo(joint) for joint in (*ARM, 'gripper')}
        change_mode = (sdk.mode, sdk.profile_type) != ('position', 'time')
        needs_hold = [joint for joint, (_, torque) in servos.items() if not torque]
        if not change_mode and not needs_hold:
            print('SDK position/time，四轴和夹爪已持位。', flush=True)
            return
        if not supported:
            raise RuntimeError('SDK 初始化或上电需要托稳机械臂；请确认后用 --supported 重试')
        if controller_running and self.controller() == 'active':
            try:
                self.switch(False)
            except TimeoutError:
                pass
            if self.controller() != 'inactive':
                raise RuntimeError('JTC 未停用，不切换舵机模式')

        # For powered axes keep the existing goal, avoiding a fresh holding
        # offset on every startup. For unpowered axes preload measured ticks.
        for joint in needs_hold:
            present, torque = self.servo(joint)
            if torque:
                continue
            self.register(joint, 'Goal_Position', present)
            if self.register(joint, 'Goal_Position') != present or abs(
                    self.register(joint, 'Present_Position') - present) > 2:
                raise RuntimeError(f'{joint} 未能以当前位置建立目标')
        if change_mode:
            self.call(OperatingModes, '/px100/set_operating_modes',
                      OperatingModes.Request(cmd_type='group', name='arm', mode='position',
                                             profile_type='time', profile_velocity=200,
                                             profile_acceleration=50))
            sdk = self.info('group', 'arm')
            if (sdk.mode, sdk.profile_type) != ('position', 'time'):
                raise RuntimeError('SDK 未接受 arm 组的 position/time 模式')
        for joint in needs_hold:
            if not self.register(joint, 'Torque_Enable'):
                self.register(joint, 'Torque_Enable', 1)
        for joint in servos:
            _, torque = self.servo(joint)
            if torque != 1:
                raise RuntimeError(f'{joint} 扭矩未恢复')
        print('SDK position/time 已确认，四轴及夹爪已上电，报警均为 0。', flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--supported', action='store_true')
    parser.add_argument('--controller', action='store_true',
                        help='Only reconcile the JTC after the SDK is ready')
    parser.add_argument('--without-controller', action='store_true',
                        help='Backend is not running yet')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('real_course_arm_startup')
    try:
        startup = Startup(node)
        if args.controller:
            startup.reconcile_controller()
            print('arm_controller active。', flush=True)
        else:
            startup.prepare(args.supported, not args.without_controller)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
