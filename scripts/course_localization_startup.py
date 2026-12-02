#!/usr/bin/env python3
"""Bring up the real course's local map and AMCL despite missing DDS replies."""
import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState


def activate(read_state, change_state, *, timeout=55., now=time.monotonic, pause=time.sleep):
    """A transition response is advisory. Reconcile the observed state each time."""
    end = now() + timeout
    last = None
    while now() < end:
        last = read_state()
        if last == State.PRIMARY_STATE_ACTIVE:
            return
        if last == State.PRIMARY_STATE_UNCONFIGURED:
            change_state(Transition.TRANSITION_CONFIGURE)
        elif last == State.PRIMARY_STATE_INACTIVE:
            change_state(Transition.TRANSITION_ACTIVATE)
        elif last == State.PRIMARY_STATE_FINALIZED:
            break
        pause(.2)
    raise RuntimeError(f'未能自动激活定位节点，最后状态={last}')


def rpc(node, client, request):
    if not client.wait_for_service(timeout_sec=.5):
        return None
    future = client.call_async(request)
    try:
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.)
        return future.result() if future.done() else None
    finally:
        if not future.done():
            client.remove_pending_request(future)


def main():
    rclpy.init()
    node = rclpy.create_node('course_localization_startup')
    try:
        for name in ('map_server', 'amcl'):
            reader = node.create_client(GetState, f'/{name}/get_state')
            writer = node.create_client(ChangeState, f'/{name}/change_state')

            def read_state():
                reply = rpc(node, reader, GetState.Request())
                return reply.current_state.id if reply else None

            def change_state(transition):
                rpc(node, writer, ChangeState.Request(transition=Transition(id=transition)))

            activate(read_state, change_state)
            node.get_logger().info(f'LOCALIZATION_ACTIVE {name}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
