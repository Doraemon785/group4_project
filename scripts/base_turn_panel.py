#!/usr/bin/env python3
"""Interactive Create 3 turn measurement. Run on the robot in its base ROS domain."""
import argparse
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

from measure_base_turn import measure_turn


def watch_gyro(stop, sample, heading_sample):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry

    ctx = Context()
    rclpy.init(context=ctx)
    node = rclpy.create_node('base_turn_live_imu', context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)

    def receive(msg):
        rate = msg.angular_velocity.z
        if math.isfinite(rate) and msg.angular_velocity_covariance[0] != -1:
            sample[:] = [time.monotonic(), rate]

    def receive_heading(msg):
        q = msg.pose.pose.orientation
        if all(math.isfinite(value) for value in (q.x, q.y, q.z, q.w)) and any((q.x, q.y, q.z, q.w)):
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            heading_sample[:] = [time.monotonic(), math.degrees(yaw)]

    node.create_subscription(Imu, '/imu', receive, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', receive_heading, qos_profile_sensor_data)
    try:
        while not stop.is_set():
            executor.spin_once(timeout_sec=.1)
    finally:
        executor.shutdown()
        node.destroy_node()
        ctx.try_shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--gyro', action='store_true', help='use Create 3 IMU /imu instead of odometry yaw')
    parser.add_argument('--odom-gyro', action='store_true', help='control from odometry rate and measure with IMU')
    args = parser.parse_args()
    use_gyro = args.gyro or args.odom_gyro
    root = tk.Tk()
    root.title('真机底盘 · PID 转向测试（里程计控制 / 陀螺仪读回）' if args.odom_gyro else
               '真机底盘 · 陀螺仪 PID 转向测试' if use_gyro else '真机底盘 · PID 转向测试')
    panel = ttk.Frame(root, padding=18)
    panel.grid(sticky='nsew')
    entries = []
    defaults = ('8', '1', '0.5', '7.8') if args.gyro and not args.odom_gyro else ('0.8', '0.3', '0.1', '7.2')
    for row, (label, default) in enumerate(zip(('Kp', 'Ki', 'Kd', '旋转角度（°）'),
                                                 defaults)):
        ttk.Label(panel, text=label).grid(row=row, column=0, sticky='w')
        entry = ttk.Entry(panel, width=14)
        entry.insert(0, default)
        entry.grid(row=row, column=1, pady=3)
        entries.append(entry)
    direction = tk.StringVar(value='左转')
    selector = ttk.Combobox(panel, textvariable=direction, values=('左转', '右转'),
                            state='readonly', width=12)
    ttk.Label(panel, text='方向').grid(row=4, column=0, sticky='w')
    selector.grid(row=4, column=1)
    status = tk.StringVar(value='待命')
    messages = queue.Queue()
    cancel = threading.Event()
    running = False
    closing = False
    monitor_stop = threading.Event()
    sample = [None, None]
    heading_sample = [None, None]
    angle_sample = [None]
    live = tk.StringVar(value='等待 /imu 数据…')
    if use_gyro:
        side = ttk.LabelFrame(panel, text='实时朝向与转角', padding=12)
        side.grid(row=0, column=2, rowspan=7, padx=(14, 0), sticky='nsew')
        ttk.Label(side, textvariable=live, width=28, justify='left').pack(anchor='w')
        threading.Thread(target=watch_gyro, args=(monitor_stop, sample, heading_sample), daemon=True).start()

    def execute():
        nonlocal running
        if running:
            return
        try:
            kp, ki, kd, angle = (float(entry.get()) for entry in entries)
            if not all(math.isfinite(v) for v in (kp, ki, kd, angle)) or min(kp, ki, kd) < 0 or angle <= 0:
                raise ValueError
        except ValueError:
            status.set('角度应为正数，PID 应为非负有限数值')
            return
        sign = 1 if direction.get() == '左转' else -1
        running = True
        cancel.clear()
        angle_sample[0] = None
        start.state(['disabled'])
        stop.state(['!disabled'])
        status.set(f'准备{direction.get()} {angle:g}°，正在连接底盘…')

        def run():
            try:
                zero, actual, path = measure_turn(sign * angle, kp, ki, kd, cancel.is_set,
                                                 lambda msg: messages.put((False, msg)), use_gyro=use_gyro,
                                                 odom_rate_control=args.odom_gyro,
                                                 angle_report=lambda angle: angle_sample.__setitem__(0, angle))
                error = sign * actual - angle
                zero_label = '首次零速（里程计）' if args.odom_gyro else '首次零速'
                actual_label = '停稳实测（陀螺仪）' if use_gyro else '停稳实测'
                messages.put((True, f'目标：{"左" if sign == 1 else "右"}转 {angle:g}°\n'
                                    f'{zero_label}：{sign * zero:.3f}°　{actual_label}：{sign * actual:.3f}°\n'
                                    f'误差：{error:+.3f}°（正值多转，负值少转）\n真机记录：{path}'))
            except Exception as exc:
                messages.put((True, str(exc)))

        threading.Thread(target=run, daemon=True).start()

    def close():
        nonlocal closing
        closing = True
        monitor_stop.set()
        if running:
            cancel.set()
        else:
            root.destroy()

    def poll():
        nonlocal running
        if use_gyro:
            stamp, rate = sample
            angle = angle_sample[0]
            reading = ('等待新鲜 /imu 数据' if stamp is None or time.monotonic() - stamp > .5 else
                       f'Z 轴角速度（原始）\n{rate:+.4f} rad/s\n{math.degrees(rate):+.2f} °/s')
            integrated = '—' if angle is None else f'{angle:+.3f}°'
            heading_stamp, heading = heading_sample
            yaw = ('等待新鲜 /odom 数据' if heading_stamp is None or time.monotonic() - heading_stamp > .5
                   else f'{heading:+.2f}°')
            live.set(f'车头朝向（odom 坐标系）\n{yaw}\n\n'
                     f'本轮已转（陀螺仪积分）\n{integrated}\n\n{reading}\n\n累计转角正为左转，负为右转')
        while not messages.empty():
            done, msg = messages.get_nowait()
            status.set(msg)
            if done:
                running = False
                start.state(['!disabled'])
                stop.state(['disabled'])
                if closing:
                    root.destroy()
                    return
        root.after(100, poll)

    start = ttk.Button(panel, text='确认转向', command=execute)
    start.grid(row=5, column=0, pady=10)
    stop = ttk.Button(panel, text='停止', command=cancel.set, state='disabled')
    stop.grid(row=5, column=1)
    ttk.Label(panel, textvariable=status, wraplength=480).grid(row=6, columnspan=2, sticky='w')
    root.protocol('WM_DELETE_WINDOW', close)
    root.after(100, poll)
    root.mainloop()


if __name__ == '__main__':
    main()
