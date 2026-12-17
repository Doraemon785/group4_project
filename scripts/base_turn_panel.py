#!/usr/bin/env python3
"""Interactive Create 3 turn measurement. Run on the robot in its base ROS domain."""
import argparse
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

from measure_base_turn import DEFAULT_GYRO_SETTLE_SECONDS, HANDOFF_TURN_PID, measure_turn


GYRO_PROBE_SETTLE_SECONDS = 5.


class TurnPlot(tk.Canvas):
    """Display the signed IMU turn angle for the current (or last) run."""

    def __init__(self, parent):
        super().__init__(parent, width=464, height=268, background='white', highlightthickness=0)
        self.samples = []
        self.target = None
        self.bind('<Configure>', lambda _: self.draw())

    def reset(self, target):
        self.samples.clear()
        self.target = target
        self.draw()

    def draw(self):
        self.delete('all')
        width, height = self.winfo_width(), self.winfo_height()
        left, right, top, bottom = 68, width-18, 34, height-38
        if right <= left or bottom <= top:
            return
        elapsed = self.samples[-1][0] if self.samples else 0.
        time_span = max(5., math.ceil(elapsed / 5.) * 5.)
        angles = [0., *(angle for _, angle in self.samples)]
        if self.target is not None:
            angles.append(self.target)
        low, high = min(angles), max(angles)
        pad = max(.25, (high-low)*.08)
        low, high = low-pad, high+pad

        def x(time_s):
            return left + (right-left)*time_s/time_span

        def y(deg):
            return bottom - (bottom-top)*(deg-low)/(high-low)

        for i in range(6):
            tick = time_span*i/5
            px = x(tick)
            self.create_line(px, top, px, bottom, fill='#e5e7eb')
            self.create_text(px, bottom+10, text=f'{tick:g}', anchor='n', fill='#374151')
        for i in range(5):
            tick = low + (high-low)*i/4
            py = y(tick)
            self.create_line(left, py, right, py, fill='#e5e7eb')
            self.create_text(left-6, py, text=f'{tick:.1f}', anchor='e', fill='#374151')
        self.create_rectangle(left, top, right, bottom, outline='#9ca3af')
        self.create_text((left+right)/2, height-4, text='时间（秒）', anchor='s')
        self.create_text(left, top-9, text='角度（°）', anchor='sw')
        if self.target is not None:
            self.create_line(left, y(self.target), right, y(self.target), fill='#c2410c', dash=(5, 3))
            self.create_text(right-4, top-9, text=f'虚线为目标 {self.target:+g}°', anchor='se', fill='#9a3412')
        points = [coordinate for t, angle in self.samples for coordinate in (x(t), y(angle))]
        if len(points) >= 4:
            self.create_line(*points, fill='#1463bf', width=2)
        elif points:
            px, py = points
            self.create_oval(px-2, py-2, px+2, py+2, fill='#1463bf', outline='')
        else:
            self.create_text((left+right)/2, (top+bottom)/2, text='等待本轮的陀螺仪转角', fill='#6b7280')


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
    gyro_pid_hold = args.gyro and not args.odom_gyro
    settle_seconds = GYRO_PROBE_SETTLE_SECONDS if gyro_pid_hold else DEFAULT_GYRO_SETTLE_SECONDS
    root = tk.Tk()
    root.title('真机底盘 · PID 转向测试（里程计控制 / 陀螺仪读回）' if args.odom_gyro else
               '真机底盘 · 陀螺仪 PID 转向测试' if use_gyro else '真机底盘 · PID 转向测试')
    panel = ttk.Frame(root, padding=18)
    panel.grid(sticky='nsew')
    root.columnconfigure(0, weight=1)
    root.rowconfigure(0, weight=1)
    panel.columnconfigure(2, weight=1)
    entries = []
    defaults = (*[f'{value:g}' for value in HANDOFF_TURN_PID], '7.8') if gyro_pid_hold else ('0.8', '0.3', '0.1', '7.2')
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
    trace = queue.SimpleQueue()
    plot = None
    live = tk.StringVar(value='等待 /imu 数据…')
    if use_gyro:
        side = ttk.LabelFrame(panel, text='本轮底盘转角（陀螺仪）', padding=12)
        side.grid(row=0, column=2, rowspan=8, padx=(14, 0), sticky='nsew')
        ttk.Label(side, textvariable=live, justify='left').pack(anchor='w')
        plot = TurnPlot(side)
        plot.pack(fill='both', expand=True, pady=(6, 0))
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
        if plot is not None:
            plot.reset(sign * angle)
        start.state(['disabled'])
        stop.state(['!disabled'])
        status.set(f'准备{direction.get()} {angle:g}°，正在连接底盘…')

        def run():
            first_angle = None

            def record_angle(value):
                nonlocal first_angle
                now = time.monotonic()
                if first_angle is None:
                    first_angle = now
                angle_sample[0] = value
                trace.put((now-first_angle, value))

            try:
                entry, actual, path = measure_turn(sign * angle, kp, ki, kd, cancel.is_set,
                                                   lambda msg: messages.put((False, msg)), use_gyro=use_gyro,
                                                   odom_rate_control=args.odom_gyro, angle_report=record_angle,
                                                   gyro_settle_seconds=settle_seconds, gyro_pid_hold=gyro_pid_hold)
                error = sign * actual - angle
                entry_label = ('首次进入目标范围' if gyro_pid_hold else
                               '首次零速（里程计）' if args.odom_gyro else '首次零速')
                actual_label = '停稳实测（陀螺仪）' if use_gyro else '停稳实测'
                messages.put((True, f'目标：{"左" if sign == 1 else "右"}转 {angle:g}°\n'
                                    f'{entry_label}：{sign * entry:.3f}°　{actual_label}：{sign * actual:.3f}°\n'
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
                       f'Z 轴角速度（原始） {rate:+.4f} rad/s  /  {math.degrees(rate):+.2f} °/s')
            integrated = '—' if angle is None else f'{angle:+.3f}°'
            heading_stamp, heading = heading_sample
            yaw = ('等待新鲜 /odom 数据' if heading_stamp is None or time.monotonic() - heading_stamp > .5
                   else f'{heading:+.2f}°')
            live.set(f'车头朝向（odom） {yaw}     本轮转角 {integrated}\n'
                     f'{reading}\n'
                     '左转为正，右转为负')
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
        if plot is not None:
            dirty = False
            while not trace.empty():
                plot.samples.append(trace.get_nowait())
                dirty = True
            if dirty:
                plot.draw()
        root.after(100, poll)

    start = ttk.Button(panel, text='确认转向', command=execute)
    start.grid(row=5, column=0, pady=10)
    stop = ttk.Button(panel, text='停止', command=cancel.set, state='disabled')
    stop.grid(row=5, column=1)
    if use_gyro:
        settle_text = (f'PID 持续闭环，角度达标且停稳 {settle_seconds:g} 秒后结束' if gyro_pid_hold else
                       f'里程计连续停稳 {settle_seconds:g} 秒后出结果')
        ttk.Label(panel, text=settle_text).grid(row=7, columnspan=2, sticky='w')
    ttk.Label(panel, textvariable=status, wraplength=480).grid(row=6, columnspan=2, sticky='w')
    root.protocol('WM_DELETE_WINDOW', close)
    root.after(100, poll)
    root.mainloop()


if __name__ == '__main__':
    main()
