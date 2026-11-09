#!/usr/bin/env python3
"""One-shot PX100 commissioning experiment, NOT a trajectory controller.

Read-only by default. --execute requires the ordinary control backend stopped,
an explicit start service call, live RViz stop/heartbeat, and collision checks.
Uses the original SDK only. Never changes torque, PID, feedback, or joint limits.
On stop/failure retain the last bounded command; never rebase from feedback.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET
from collections import deque

NAMES = ('waist', 'shoulder', 'elbow', 'wrist_angle')
RAD_PER_TICK = 2 * math.pi / 4096


class IncrementProgressError(RuntimeError):
    """A new command increment is not being followed; initial static gap is excluded."""


def can_restore_unmoved_baseline(start_positions, current_positions):
    return all(abs(current_positions[n] - start_positions[n]) <= math.radians(.3)
               for n in NAMES)


def angle(ticks):
    return (ticks - 2048) * RAD_PER_TICK


def targets(baseline, bias_ticks, restore=False):
    if len(baseline) != 4 or not 0 < bias_ticks <= 23:
        raise ValueError('Requires four baseline goals and positive bias <= 2.03 deg')
    # Absolute baseline + increment, never previous command + full bias.
    forward = [baseline[1] + min(step, bias_ticks)
               for step in range(2, bias_ticks + 2, 2)]
    return list(reversed([baseline[1]] + forward[:-1])) if restore else forward


def incremental_targets(baseline, joint, direction=1):
    """One signed 57-tick (~5.01 deg) move referenced to the old device goal."""
    if len(baseline) != 4 or joint not in NAMES or direction not in (-1, 1):
        raise ValueError('Four device goals and a supported joint are required')
    start = baseline[NAMES.index(joint)]
    return [start + direction * step for step in range(3, 58, 3)]


def incremental_envelope(device_goal, present, direction):
    points = (device_goal, present, device_goal + direction*57, present + direction*57)
    return min(points)-12, max(points)+12


def main():
    import rclpy
    from interbotix_xs_msgs.msg import JointSingleCommand
    from interbotix_xs_msgs.srv import RegisterValues, RobotInfo
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene, GetStateValidity
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Empty, String
    from std_srvs.srv import SetBool, Trigger
    from rclpy.qos import QoSProfile, DurabilityPolicy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--description', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--baseline', type=int, nargs=4, required=True)
    parser.add_argument('--bias-ticks', type=int, default=22)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--restore-baseline', action='store_true',
                        help='Explicit separate trial to remove this exact bias; no feedback rebase')
    parser.add_argument('--capture-current-shoulder', action='store_true',
                        help='Operator-requested one-shot Present_Position -> Goal_Position; zero bias')
    parser.add_argument('--increment-joint', choices=NAMES,
                        help='One signed 5 deg diagnostic; stable initial error <=3 deg, actual delta within1 deg')
    parser.add_argument('--direction', type=int, choices=(-1, 1), default=1)
    args = parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID') == '129'
    assert sum(bool(x) for x in (args.capture_current_shoulder, args.restore_baseline, args.increment_joint)) <= 1
    selected = args.increment_joint or 'shoulder'
    selected_index = NAMES.index(selected)
    if args.increment_joint:
        args.bias_ticks = 0
        steps = incremental_targets(args.baseline, selected, args.direction)
    elif args.capture_current_shoulder:
        args.bias_ticks = 0
        steps = []
    else:
        steps = targets(args.baseline, args.bias_ticks, args.restore_baseline)
    limits = {}
    root = ET.parse(args.description).getroot()
    for name in NAMES:
        limit = root.find(f"joint[@name='{name}']/limit")
        limits[name] = tuple(float(limit.get(k)) for k in ('lower', 'upper'))
    rclpy.init()
    node = rclpy.create_node('arm_fixed_bias_trial')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    stream = args.output.open('x', buffering=1)
    data = dict(phase='PREFLIGHT', reason='', ready=False, start=False, stop=False,
                positions={}, stamp=-1, received=-math.inf, heartbeat=-math.inf,
                goals=args.baseline[:], observed_goals=[], present=[], register_at=-math.inf,
                written=False, samples=[], last_position=None, motion_started=False)
    recent_feedback = deque()
    if args.restore_baseline:
        data['goals'][1] += args.bias_ticks

    def log(kind, **values):
        stream.write(json.dumps(dict(kind=kind, time=time.time(), **values)) + '\n')

    def feedback(msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = (node.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= data['stamp'] or not -.1 <= age < .5:
            return
        if len(msg.name) != len(msg.position) or any(msg.name.count(n) != 1 for n in NAMES):
            return
        q = dict(zip(msg.name, msg.position))
        if not all(math.isfinite(q[n]) for n in NAMES):
            return
        data.update(positions=q, stamp=stamp, received=time.monotonic())
        recent_feedback.append((time.monotonic(), q[selected]))
        while recent_feedback and time.monotonic()-recent_feedback[0][0] > .2:
            recent_feedback.popleft()

    def heartbeat(_):
        data['heartbeat'] = time.monotonic()

    node.create_subscription(JointState, '/px100/joint_states', feedback, 10)
    node.create_subscription(Empty, '/arm_real/heartbeat', heartbeat, 1)
    clients = {}

    def call(kind, topic, request):
        if topic not in clients:
            clients[topic] = node.create_client(kind, topic)
        client = clients[topic]
        if not client.wait_for_service(timeout_sec=2):
            raise RuntimeError(topic + ' unavailable')
        future = client.call_async(request)
        # Collision queries cross Wi-Fi to the desktop; they are read-only and
        # run before any command. Device/register checks retain a short timeout.
        timeout = 8 if topic in ('/check_state_validity', '/get_planning_scene') else 2
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(topic + ' timeout')
        return future.result()

    def registers(key):
        result = call(RegisterValues, '/px100/get_motor_registers',
                      RegisterValues.Request(cmd_type='group', name='arm', reg=key))
        if len(result.values) != 4:
            raise RuntimeError('Invalid register response ' + key)
        return list(result.values)

    def live():
        now = time.monotonic()
        if now - data['received'] >= .5 or now - data['heartbeat'] >= .8:
            raise RuntimeError('Feedback or RViz heartbeat expired')
        if data['stop']:
            raise RuntimeError('Operator canceled calibration')
        for n in NAMES:
            if not limits[n][0] <= data['positions'][n] <= limits[n][1]:
                raise RuntimeError(n + ' feedback out of model limits')
        if args.increment_joint and data['motion_started'] and recent_feedback:
            if max(q for _,q in recent_feedback)-min(q for _,q in recent_feedback) > math.radians(1.5):
                raise RuntimeError('Unexpected rapid joint movement (>1.5 deg in 0.2 s)')

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.02)
            live()

    def snapshot():
        result = {k: registers(k) for k in (
            'Goal_Position', 'Present_Position', 'Torque_Enable',
            'Operating_Mode', 'Hardware_Error_Status', 'Present_Temperature',
            'Position_Trajectory', 'Present_PWM', 'Present_Load')}
        data['present'] = result['Present_Position']
        data['observed_goals'] = result['Goal_Position']
        data['register_at'] = time.monotonic()
        log('registers', **result, feedback=data['positions'])
        live()
        if result['Torque_Enable'] != [1]*4 or result['Operating_Mode'] != [3]*4:
            raise RuntimeError('Unexpected torque or operating mode')
        if result['Hardware_Error_Status'] != [0]*4 or max(result['Present_Temperature']) >= 65:
            raise RuntimeError('Hardware error or temperature limit')
        if any(abs(a-b) > 1 for a, b in zip(result['Goal_Position'], data['goals'])):
            raise RuntimeError('Device goals changed unexpectedly')
        return result

    def exclusive():
        # The ordinary hardware and supervisor must not run alongside this test.
        if not args.execute:
            return
        if node.count_publishers('/px100/commands/joint_group') != 0:
            raise RuntimeError('Another group command writer is present')
        if node.count_publishers('/px100/commands/joint_single') != 1:
            raise RuntimeError('Expected only this single-joint command publisher')
        if node.count_subscribers('/px100/commands/joint_single') < 1:
            raise RuntimeError('Original SDK command subscriber unavailable')
        if server_exists('/px100/controller_manager/list_controllers'):
            raise RuntimeError('Ordinary controller manager must be stopped')

    def server_exists(topic):
        # The aggregate service graph can include remaining client endpoints.
        # Query server ownership per node so RViz's stop client is not a writer.
        return any(topic in dict(node.get_service_names_and_types_by_node(name, ns))
                   for name, ns in node.get_node_names_and_namespaces())

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    if args.execute:
        # Wait for graph discovery before claiming the stop/status endpoints.
        end = time.monotonic() + 2
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        assert not server_exists('/arm_real/set_enabled'), 'Supervisor still running'
        command = node.create_publisher(JointSingleCommand, '/px100/commands/joint_single', 1)
        status_pub = node.create_publisher(String, '/arm_real/status', qos)
        enabled_pub = node.create_publisher(Bool, '/arm_real/enabled', qos)

        def stop(request, response):
            response.success = not request.data
            response.message = 'Calibration canceled; last bounded target retained' if not request.data else 'Normal trajectory execution disabled during calibration'
            if not request.data:
                data['stop'] = True
            return response

        def start(_, response):
            response.success = data['ready'] and not data['start'] and not data['stop']
            response.message = 'Starting bounded shoulder bias test' if response.success else 'Not ready or already used'
            if response.success:
                data['start'] = True
            return response

        def status():
            enabled_pub.publish(Bool(data=False))
            status_pub.publish(String(data=json.dumps(dict(
                state=('JOINT_' if args.increment_joint else 'BIAS_') + data['phase'], reason=data['reason'], mode='arm',
                stationary_observed=False, hold_error='',
                feedback_age=time.monotonic()-data['received'] if data['positions'] else None,
                register_age=time.monotonic()-data['register_at'] if data['present'] else None,
                feedback=data['positions'], reference=dict(zip(NAMES,map(angle,args.baseline))),
                last_published_command=dict(zip(NAMES,map(angle,data['goals']))) if data['written'] else {},
                device_goal_ticks=dict(zip(NAMES,data['observed_goals'])),
                last_change={'reason':'Calibration only; normal trajectory execution unavailable; stop retains last target'},
                last_plan={}, bias_ticks=args.bias_ticks, acceptance_deg=1.0,
                increment_joint=args.increment_joint, direction=args.direction))))

        node.create_service(SetBool, '/arm_real/set_enabled', stop)
        node.create_service(Trigger, '/arm_bias_trial/start', start)
        node.create_timer(.1, status)
    try:
        end = time.monotonic()+5
        while (not data['positions'] or time.monotonic()-data['heartbeat'] > .8) and time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.05)
        live()
        info = call(RobotInfo, '/px100/get_robot_info', RobotInfo.Request(cmd_type='group', name='arm'))
        if tuple(info.joint_names) != NAMES:
            raise RuntimeError('Unexpected joint/register order')
        initial = snapshot()
        log('metadata', baseline=args.baseline, bias_ticks=args.bias_ticks,
            physical_tolerance_deg=1.0, execute=args.execute, increment_joint=args.increment_joint,
            direction=args.direction)
        if args.increment_joint and any(abs(a-b)*RAD_PER_TICK>math.radians(3)
                                       for a,b in zip(args.baseline, initial['Present_Position'])):
            raise RuntimeError('Initial holding gap exceeds bounded diagnostic allowance of 3 deg')
        present_start = data['positions'].copy()
        spin(1)
        if any(abs(data['positions'][n]-present_start[n]) > math.radians(.3) for n in NAMES):
            raise RuntimeError('Baseline not stationary')
        # Check every integer shoulder tick through compensated command plus 1 deg margin.
        # Other joints retain actual positions; a second pass uses original held goals.
        scene = call(GetPlanningScene, '/get_planning_scene', GetPlanningScene.Request(
            components=PlanningSceneComponents(components=PlanningSceneComponents.ROBOT_STATE)))
        low = min(initial['Present_Position'][selected_index], args.baseline[selected_index]) - (35 if args.capture_current_shoulder else 12)
        high = max(initial['Present_Position'][selected_index],
                   args.baseline[selected_index] + (57 if args.increment_joint else args.bias_ticks)) + 12
        if args.increment_joint:
            low, high = incremental_envelope(args.baseline[selected_index],
                                            initial['Present_Position'][selected_index], args.direction)
        for other_goals in (False, True):
            for tick in range(low, high+1):
                state = copy.deepcopy(scene.scene.robot_state)
                q = dict(zip(state.joint_state.name, state.joint_state.position))
                q.update({n: angle(args.baseline[i]) if other_goals else data['positions'][n]
                          for i,n in enumerate(NAMES)})
                q[selected] = angle(tick)
                if any(not limits[n][0] <= q[n] <= limits[n][1] for n in NAMES):
                    raise RuntimeError('Calibration envelope exceeds joint limits')
                state.joint_state.position = [q[n] for n in state.joint_state.name]
                validity = call(GetStateValidity, '/check_state_validity',
                                GetStateValidity.Request(robot_state=state, group_name='arm'))
                if not validity.valid:
                    raise RuntimeError('Calibration envelope is in collision')
        exclusive()
        log('preflight_passed', checked_joint=selected, checked_ticks=[low, high])
        print('PREFLIGHT PASSED', flush=True)
        if args.execute:
            data.update(ready=True, phase='READY', reason=(f'{selected} {args.direction*5:+d}°增量测试待启动；初始静差仅作基线'
                        if args.increment_joint else '肩部试验待启动；正常运动关闭；停止按钮有效'))
            until = time.monotonic()+120
            while not data['start']:
                spin(.05)
                if time.monotonic()>until:
                    raise RuntimeError('Start request timed out')
            start_snapshot = snapshot();exclusive()
            if args.increment_joint and any(abs(a-b)*RAD_PER_TICK>math.radians(3)
                                           for a,b in zip(args.baseline, start_snapshot['Present_Position'])):
                raise RuntimeError('Initial holding gap changed beyond 3 deg before start')
            data.update(phase='APPLYING', reason=(f'{selected}原设备目标{args.direction*5:+d}°；其他目标不变；可点击停止'
                        if args.increment_joint else ('逐步恢复试验前设备目标；不采用实测重设目标'
                        if args.restore_baseline else '肩部偏置逐步增加；其他目标保持；可点击停止'))
                        )
            baseline_present = data['positions'].copy()
            expected_present = start_snapshot['Present_Position'][:]
            if args.increment_joint:
                expected_present[selected_index] += args.direction*57
                log('increment_baseline', device_goals=args.baseline,
                    actual_ticks=start_snapshot['Present_Position'], expected_actual_ticks=expected_present)
                data['motion_started'] = True

            def movement_guard():
                if any(abs(data['positions'][n]-baseline_present[n]) > math.radians(1)
                       for n in NAMES if n != selected):
                    raise RuntimeError('A non-selected joint moved more than 1 deg')
                if not angle(low) <= data['positions'][selected] <= angle(high):
                    raise RuntimeError('Selected joint left checked movement envelope')
                delta = data['positions'][selected] - baseline_present[selected]
                if args.increment_joint and not math.radians(-1) <= args.direction*delta <= math.radians(7):
                    raise RuntimeError('Unexpected direction or overshoot')
                if args.increment_joint:
                    commanded_delta = (data['goals'][selected_index] - args.baseline[selected_index]) * RAD_PER_TICK
                    # A stable initial gap is NOT permission to grow that gap
                    # through the entire move. Check progress before every new
                    # increment, not only the final 15-second settling window.
                    if abs(commanded_delta - delta) > math.radians(1):
                        raise IncrementProgressError('New incremental following error exceeds 1 deg; no further increments')
            if args.capture_current_shoulder:
                # Explicit user-requested initialization exactly ONCE. Not a
                # feedback controller, ordinary stop handler, or recurring loop.
                captured = registers('Present_Position')[1]
                live();exclusive()
                if not low+12 <= captured <= high-12:
                    raise RuntimeError('Captured pose outside prechecked envelope')
                if abs(angle(captured)-data['positions']['shoulder']) > math.radians(.3):
                    raise RuntimeError('Captured register and live feedback disagree')
                previous_goal = data['goals'][1]
                call(RegisterValues, '/px100/set_motor_registers', RegisterValues.Request(
                    cmd_type='single', name='shoulder', reg='Goal_Position', value=captured))
                args.baseline[1] = captured
                data['goals'][1] = captured
                data['written'] = True
                log('capture_command', joint='shoulder', previous_device_tick=previous_goal,
                    captured_present_tick=captured, device_tick=captured, bias_ticks=0)
                spin(.3);snapshot()
            for tick in steps:
                live();exclusive()
                # Detect unexpected motion before issuing any further increment.
                movement_guard()
                command.publish(JointSingleCommand(name=selected, cmd=angle(tick)))
                data['goals'][selected_index] = tick
                data['written'] = True
                log('command', joint=selected, baseline_tick=args.baseline[selected_index], device_tick=tick)
                spin(.3)
                snapshot()
            data.update(phase='OBSERVING', reason=('已按用户要求一次性采用肩实测作为目标；零偏置；观察15秒'
                        if args.capture_current_shoulder else '补偿已加完，观察15秒；验收看原期望角与真实反馈'))
            until = time.monotonic()+15
            while time.monotonic()<until:
                spin(.25)
                result=snapshot();exclusive()
                movement_guard()
                data['samples'].append((time.monotonic(), result['Present_Position']))
            tail=[q for t,q in data['samples'] if t>=data['samples'][-1][0]-3]
            expected = expected_present if args.increment_joint else args.baseline
            errors=[max(abs(angle(q[i])-angle(expected[i])) for q in tail) for i in range(4)]
            spans=[(max(q[i] for q in tail)-min(q[i] for q in tail))*RAD_PER_TICK for i in range(4)]
            passed=all(e<=math.radians(1) for e in errors) and all(s<=math.radians(.3) for s in spans)
            data.update(phase='RESTORED' if args.restore_baseline else ('PASS' if passed else 'FAIL'),
                        reason='试验结束；正常运动仍关闭；保留最后设备目标')
            log('result', passed=passed, max_physical_errors_deg=list(map(math.degrees,errors)),
                spans_deg=list(map(math.degrees,spans)), device_goals=data['goals'],
                baseline_restored=args.restore_baseline, captured_once=args.capture_current_shoulder,
                increment_joint=args.increment_joint, expected_actual_ticks=expected,
                final_actual_ticks=data['samples'][-1][1])
            print(json.dumps(dict(passed=passed, errors_deg=list(map(math.degrees,errors)))),flush=True)
    except Exception as exc:
        data.update(phase='FAULT', reason=str(exc), ready=False)
        log('fault', reason=str(exc), last_device_goals=data['goals'], written=data['written'])
        # If the joint never appreciably moved, remove only the unsuccessful
        # increment instead of indefinitely loading a stalled actuator. Restore
        # the original DEVICE goal, never a newly sampled hold target. Refuse on
        # stale/invalid data, alarm, stop request, a competing writer or movement.
        if args.execute and args.increment_joint and isinstance(exc, IncrementProgressError):
            try:
                snapshot();exclusive();live()
                if not can_restore_unmoved_baseline(baseline_present, data['positions']):
                    raise RuntimeError('Joint moved: automatic baseline restoration refused')
                original = args.baseline[selected_index]
                command.publish(JointSingleCommand(name=selected, cmd=angle(original)))
                data['goals'][selected_index] = original
                log('restore_unmoved_baseline', joint=selected, original_device_tick=original)
                spin(.3);snapshot()
                data['reason'] += '; original device goal restored because arm did not move'
            except Exception as restore_error:
                log('restoration_refused_or_unconfirmed', reason=str(restore_error))
        print('FAULT: '+str(exc),flush=True)
    finally:
        if args.execute:
            # No additional command, automatic rollback, torque-off, or backend restart.
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.1)
        stream.close();node.destroy_node();rclpy.shutdown()


if __name__ == '__main__':
    main()
