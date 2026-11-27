#!/usr/bin/env python3
"""Read-only SDK register sampler for isolated real-arm diagnosis.

Uses the running vendor SDK service; never opens the motor serial port and
never writes a register. Native rosbag2 records the corresponding ROS topics.
"""
import argparse
import json
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from interbotix_xs_msgs.srv import RegisterValues, RobotInfo


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=900.)
    args = parser.parse_args()
    rclpy.init()
    node = Node('arm_readonly_register_recorder')
    client = node.create_client(RegisterValues, '/px100/get_motor_registers')
    info = node.create_client(RobotInfo, '/px100/get_robot_info')
    assert client.wait_for_service(timeout_sec=5) and info.wait_for_service(timeout_sec=5)
    request = info.call_async(RobotInfo.Request(cmd_type='group', name='arm'))
    rclpy.spin_until_future_complete(node, request, timeout_sec=5)
    assert request.done()
    names = list(request.result().joint_names)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    stream = args.output.open('x', buffering=1)
    stream.write(json.dumps(dict(kind='metadata', names=names, read_only=True,
                                registers=['Goal_Position', 'Position_Trajectory']))+'\n')
    pending = None
    counter = 0
    def sample():
        nonlocal pending, counter
        if pending is not None and not pending.done():
            return
        reg = ['Goal_Position', 'Position_Trajectory'][counter % 2]
        counter += 1
        start = time.time()
        pending = client.call_async(RegisterValues.Request(cmd_type='group', name='arm', reg=reg))
        def response(future):
            try:
                item = dict(kind='register', reg=reg, requested_at=start, received_at=time.time(),
                            values=list(future.result().values))
            except Exception as exc:
                item = dict(kind='error', reg=reg, received_at=time.time(), error=str(exc))
            stream.write(json.dumps(item)+'\n')
        pending.add_done_callback(response)
    node.create_timer(.1, sample)
    end = time.monotonic() + args.seconds
    try:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        stream.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
