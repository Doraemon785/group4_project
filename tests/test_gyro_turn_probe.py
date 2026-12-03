import math
from pathlib import Path
from runpy import run_path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


def run_probe(settle_seconds=None, interrupt=False, *, hold=False, target=1., gains=(),
              timeout_seconds=None, tolerance=None, final_offset=0.):
    api = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/measure_base_turn.py'))
    turn = api['measure_turn']
    node, executor, publisher = Mock(), Mock(), Mock()
    callbacks = {}
    clock = 0
    commands = []
    readbacks = []
    first_zero = None
    node.create_subscription.side_effect = lambda kind, topic, cb, qos: callbacks.update({topic: cb})
    node.count_publishers.return_value = publisher.get_subscription_count.return_value = 1

    def now():
        return clock / 10

    def publish(msg):
        nonlocal first_zero
        value = msg.angular.z
        if commands and first_zero is None and value == 0.:
            first_zero = clock
        commands.append((clock, value))

    def spin_once(timeout_sec):
        nonlocal clock
        clock += 1
        odom, imu = Odometry(), Imu()
        imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(clock * 100_000_000, 10**9)
        if hold and target != 0.:
            # First reaches 1° at tick 6, drifts back to 0.5° at tick 7,
            # and re-enters tolerance at tick 9. Odometry reports stationary.
            imu.angular_velocity.z = math.radians({5:20., 7:-10., 8:10. + 10.*final_offset}.get(clock, 0.))
        elif not hold and first_zero is None:
            imu.angular_velocity.z = math.radians(10.)
        if interrupt and first_zero is not None and first_zero + 20 <= clock <= first_zero + 22:
            odom.twist.twist.angular.z = .03
        callbacks['/odometry/filtered'](odom)
        callbacks['/imu/data'](imu)

    publisher.publish.side_effect = publish
    executor.spin_once.side_effect = spin_once
    module = turn.__globals__
    options = {} if settle_seconds is None else {'gyro_settle_seconds': settle_seconds}
    if tolerance is not None:
        options['angle_tolerance_rad'] = tolerance
    with patch.object(module['rclpy'], 'create_node', return_value=node), \
         patch.dict(module, SingleThreadedExecutor=lambda: executor), \
         patch.object(module['time'], 'sleep'):
        try:
            result = turn(target, *gains, use_gyro=True, gyro_bias=0., publisher=publisher, simulation_clock=now,
                          angle_report=lambda angle: readbacks.append((clock, angle)), gyro_pid_hold=hold,
                          timeout_seconds=timeout_seconds, **options)
        except api['TurnTimeout'] as exc:
            assert timeout_seconds is not None
            assert math.isclose(exc.final_deg, readbacks[-1][1])
            Path(exc.path).unlink()
            return first_zero, commands, readbacks
    assert timeout_seconds is None
    Path(result[2]).unlink()
    return first_zero, commands, readbacks


def test_probe_requires_five_seconds_after_the_last_motion():
    first_zero, commands, readbacks = run_probe(5., interrupt=True)
    last_moving = first_zero + 22
    assert readbacks[-1][0] - last_moving in (51, 52)
    assert all(value == 0. for tick, value in commands if tick >= first_zero)


def test_default_used_by_course_still_waits_point_four_seconds():
    first_zero, _, readbacks = run_probe()
    assert readbacks[-1][0] - first_zero in (4, 5)


def test_probe_keeps_pid_on_after_arrival_and_recovers_from_angle_drift():
    first_zero, commands, readbacks = run_probe(5., hold=True)
    cmd = dict(commands)
    angle = dict(readbacks)
    assert first_zero == 6
    assert math.isclose(angle[6], 1.) and math.isclose(angle[7], .5)
    assert cmd[7] > 0.  # No zero-speed latch, so the drift produces a correction.
    assert cmd[30] > 0.  # The integral still participates during the five-second window.
    assert readbacks[-1][0] - 9 in (50, 51)  # Resets when angle is outside the original tolerance.
    assert commands[-1][1] == 0.


def test_course_uses_selected_gains_and_holds_for_three_seconds():
    scripts = Path(__file__).resolve().parents[1] / 'scripts'
    with patch.object(sys, 'path', [str(scripts), *sys.path]):
        native = run_path(str(scripts / 'course_native_drive.py'))
    verify = Mock(return_value=(.98, 1., 'turn.csv'))
    node = SimpleNamespace(simulated=False, gyro_bias=.01, velocity=Mock(), get_logger=Mock())
    turn = native['NativeDrive'].turn
    with patch.dict(turn.__globals__, measure_turn=verify):
        turn(node, dict(token='test', kind='handoff_align', turn_deg=-7.8))
    assert verify.call_args.args == (-7.8, 1., .03, .051)
    assert verify.call_args.kwargs['gyro_pid_hold'] is True
    assert verify.call_args.kwargs['gyro_bias'] == .01
    assert verify.call_args.kwargs['use_gyro'] is True
    assert verify.call_args.kwargs['gyro_settle_seconds'] == 3.
    assert verify.call_args.kwargs['timeout_seconds'] == 8.
    assert math.isclose(verify.call_args.kwargs['angle_tolerance_rad'], math.radians(.2))
    assert node.result['token'] == 'test'

    for target in (0., 1.):
        _, commands, samples = run_probe(3., hold=True, target=target, gains=verify.call_args.args[1:])
        assert samples[-1][0] - (samples[0][0] if target == 0. else 9) in (30, 31)
        assert commands[-1][1] == 0.


def test_absolute_deadline_includes_settle_and_sends_zero_velocity():
    first_zero, commands, samples = run_probe(10., hold=True, timeout_seconds=8.)
    assert first_zero == 6
    assert commands[-1] == (84, 0.)
    assert samples[-1][0] == 83


def test_handoff_accepts_point_fifteen_degrees_after_three_seconds():
    _, commands, samples = run_probe(3., hold=True, tolerance=math.radians(.2), final_offset=-.15)
    assert math.isclose(samples[-1][1], .85)
    assert samples[-1][0] - 9 in (30, 31)
    assert commands[-1][1] == 0.


def test_native_reports_handoff_timeout_separately_from_hazards():
    scripts = Path(__file__).resolve().parents[1] / 'scripts'
    with patch.object(sys, 'path', [str(scripts), *sys.path]):
        native = run_path(str(scripts / 'course_native_drive.py'))
    turn = native['NativeDrive'].turn
    node = SimpleNamespace(simulated=False, gyro_bias=.01, velocity=Mock(), get_logger=Mock())
    req = dict(token='test', kind='handoff_align', turn_deg=5.567)
    with patch.dict(turn.__globals__, measure_turn=Mock(side_effect=native['TurnTimeout'](5.746, 'turn.csv'))):
        turn(node, req)
    assert node.result == dict(token='test', timed_out=True, timeout_seconds=8.,
                               target_deg=5.567, final_deg=5.746, csv='turn.csv')
    with patch.dict(turn.__globals__, measure_turn=Mock(side_effect=RuntimeError('Active hazard'))):
        turn(node, req)
    assert node.result == dict(token='test', error='Active hazard')


def test_calibration_query_replays_cached_bias_without_another_measurement():
    cls = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_native_drive.py'))['NativeDrive']
    node = SimpleNamespace(calibration=None, last_calibration='current', gyro_bias=0.,
                           publish_calibration=Mock())
    cls.query_calibration(node, None)
    node.publish_calibration.assert_called_once_with('current')
    node.calibration = ('next', [])
    cls.query_calibration(node, None)
    node.publish_calibration.assert_called_once_with('current')
