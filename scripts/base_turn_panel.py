#!/usr/bin/env python3
"""Interactive Create 3 turn measurement. Run on the robot in its base ROS domain."""
import math
import queue
import threading
import tkinter as tk
from tkinter import ttk

from measure_base_turn import measure_turn


def main():
    root = tk.Tk()
    root.title('真机底盘 · PID 转向测试')
    panel = ttk.Frame(root, padding=18)
    panel.grid(sticky='nsew')
    entries = []
    for row, (label, default) in enumerate(zip(('Kp', 'Ki', 'Kd', '旋转角度（°）'),
                                                 ('0.8', '0.3', '0.1', '7.2'))):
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
        start.state(['disabled'])
        stop.state(['!disabled'])
        status.set(f'准备{direction.get()} {angle:g}°，正在连接底盘…')

        def run():
            try:
                zero, actual, path = measure_turn(sign * angle, kp, ki, kd, cancel.is_set,
                                                 lambda msg: messages.put((False, msg)))
                error = sign * actual - angle
                messages.put((True, f'目标：{"左" if sign == 1 else "右"}转 {angle:g}°\n'
                                    f'首次零速：{sign * zero:.3f}°　停稳实测：{sign * actual:.3f}°\n'
                                    f'误差：{error:+.3f}°（正值多转，负值少转）\n真机记录：{path}'))
            except Exception as exc:
                messages.put((True, str(exc)))

        threading.Thread(target=run, daemon=True).start()

    def close():
        nonlocal closing
        closing = True
        if running:
            cancel.set()
        else:
            root.destroy()

    def poll():
        nonlocal running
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

    start = ttk.Button(panel, text='旋转', command=execute)
    start.grid(row=5, column=0, pady=10)
    stop = ttk.Button(panel, text='停止', command=cancel.set, state='disabled')
    stop.grid(row=5, column=1)
    ttk.Label(panel, textvariable=status, wraplength=480).grid(row=6, columnspan=2, sticky='w')
    root.protocol('WM_DELETE_WINDOW', close)
    root.after(100, poll)
    root.mainloop()


if __name__ == '__main__':
    main()
