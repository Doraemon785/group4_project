import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import rclpy
from rclpy.executors import SingleThreadedExecutor
from lifecycle_msgs.srv import GetState
from std_srvs.srv import Empty, Trigger

from tony_slam_traffic.session import STARTUP_TIMEOUT, TrafficSessionManager


def test_reset_localization_waits_for_active_amcl_then_requests_one_stationary_update():
    def client(result):
        return Mock(**{'call_async.return_value.done.return_value': True,
                       'call_async.return_value.result.return_value': result})

    node = SimpleNamespace(map_stamp=None, localization_future=None, generation=2, get_logger=Mock(),
                           amcl_state=client(SimpleNamespace(current_state=SimpleNamespace(id=2))),
                           amcl_initialize=client(Empty.Response()), amcl_update=client(Empty.Response()))
    node.localization_steps = ((node.amcl_state, GetState.Request()),
                               (node.amcl_initialize, Empty.Request()), (node.amcl_update, Empty.Request()))
    advance = lambda: TrafficSessionManager.advance_reset_localization(node)
    advance()
    node.amcl_state.call_async.assert_not_called()
    node.map_stamp = 1.
    advance()
    advance()
    node.amcl_initialize.call_async.assert_not_called()
    node.amcl_state.call_async.return_value.result.return_value.current_state.id = 3
    for _ in range(7):
        advance()
    node.amcl_initialize.call_async.assert_called_once()
    node.amcl_update.call_async.assert_called_once()
    assert not node.localization_steps


def test_real_session_reset_replaces_stack_even_without_mission_acknowledgement():
    rclpy.init(args=['--ros-args', '-p', 'real:=true', '-p', 'topology:=true', '-p', 'full_course:=true'])
    with patch.object(TrafficSessionManager, 'run'):
        manager = TrafficSessionManager()
    peer = rclpy.create_node('isolated_reset_peer')
    executor = SingleThreadedExecutor()
    executor.add_node(manager)
    executor.add_node(peer)
    manager.process = Mock()
    manager.process.pid = 12345
    manager.process.poll.return_value = None
    manager.phase = 'error'
    manager.error = STARTUP_TIMEOUT
    manager.observed['mission'] = time.monotonic()
    manager.tick()
    assert manager.phase == 'ready' and not manager.error
    assert manager.arguments['managed_child'] == 'true'
    assert manager.arguments['autostart'] == 'false'
    assert 'clock' not in manager.required_topics
    requests = []

    def preflight(_, response):
        requests.append(True)
        response.success = False
        response.message = 'checked'
        return response

    client = peer.create_client(Trigger, '/traffic/test/reset')

    def run_reset():
        until = time.monotonic() + 3.
        while not client.service_is_ready():
            assert time.monotonic() < until
            executor.spin_once(timeout_sec=.02)
        reply = client.call_async(Trigger.Request())
        executor.spin_until_future_complete(reply, timeout_sec=4.)
        return reply.result()

    try:
        # Missing mission service, including during a failed startup.
        manager.phase = 'starting'
        assert run_reset().success
        assert manager.restart.is_set() and manager.phase == 'stopping'
        assert run_reset().success
        manager.restart.clear()
        manager.phase = 'ready'
        peer.create_service(Trigger, '/mission/prepare_reset', preflight)
        assert manager.prepare_reset.wait_for_service(timeout_sec=3.)
        assert run_reset().success
        until = time.monotonic() + 2.
        while not requests and time.monotonic() < until:
            executor.spin_once(timeout_sec=.02)
        assert requests == [True]
        assert manager.restart.is_set() and manager.phase == 'stopping'
    finally:
        manager.process = None
        manager.close()
        executor.shutdown()
        peer.destroy_node()
        manager.destroy_node()
        rclpy.shutdown()



def test_real_generations_keep_configured_start_and_request_stationary_scan():
    rclpy.init(args=['--ros-args', '-p', 'real:=true', '-p', 'topology:=true', '-p', 'full_course:=true'])
    with patch.object(TrafficSessionManager, 'run'):
        manager = TrafficSessionManager()
    try:
        with patch('tony_slam_traffic.session.subprocess.Popen', return_value=Mock(pid=12345)):
            for _ in range(2):
                manager.start_stack()
                assert [client for client, _ in manager.localization_steps] == [
                    manager.amcl_state, manager.amcl_update]
                assert manager.arguments['autostart'] == 'false'
    finally:
        manager.process = None
        manager.close()
        manager.destroy_node()
        rclpy.shutdown()
