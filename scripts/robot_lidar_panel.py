#!/usr/bin/env python3
"""Workstation-only editor for the real robot's laser and Nav2 range."""
import os
from pathlib import Path
import queue
import re
import subprocess
import tempfile
import threading
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

import rclpy
from rcl_interfaces.srv import GetParameters

CONFIG = Path(os.environ.get('XDG_CONFIG_HOME', Path.home() / '.config')) / 'tony_slam'
HARDWARE = ('scan_frequency', 'scan_mode', 'angle_compensate')
RANGE = 'obstacle_layer.scan.obstacle_max_range'
REMOTE = r"""
set -eu
unit=tony-course-lidar
old=tony-course-runtime-lidar
start() {
    systemd-run --user --collect --unit="$unit" /bin/bash -c '
        source ~/tony_course_real/current/arm-env.sh
        exec ros2 run rplidar_ros rplidar_node --ros-args -p serial_port:=/dev/rplidar -p serial_baudrate:=256000 -p frame_id:=laser_link -p "scan_frequency:=$1" -p "angle_compensate:=$2" "${@:3}"
    ' lidar "$@"
}
run() {
    if [ -n "$3" ]; then start "$1" "$2" -p "scan_mode:=$3"; else start "$1" "$2"; fi
}
systemctl --user stop "$old" "$unit" 2>/dev/null || true
since=$(date "+%Y-%m-%d %H:%M:%S")
if run "$1" "$3" "$2"; then
    sleep 3
    if systemctl --user is-active --quiet "$unit" &&
       journalctl --user -u "$unit" -n 30 --since "$since" --no-pager 2>/dev/null | grep -qi 'current scan mode'; then
        exit 0
    fi
fi
systemctl --user stop "$unit" 2>/dev/null || true
run "$4" "$6" "$5"
echo '新配置未确认，已尝试恢复旧配置' >&2
exit 1
"""


def read_parameters(node, name, keys):
    client = node.create_client(GetParameters, name + '/get_parameters')
    try:
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError(f'{name} 不可达')
        future = client.call_async(GetParameters.Request(names=list(keys)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'{name} 参数读取超时')
        return future.result().values
    finally:
        node.destroy_client(client)


SAVE_RANGE = r"""
set -eu
dir="$HOME/.config/tony_slam"
mkdir -p "$dir"
tmp=$(mktemp "$dir/.range.XXXXXXXX")
echo "$1" > "$tmp"
mv "$tmp" "$dir/lidar_mark_range"
"""


def remote_apply(script, values, password):
    import shlex
    args = [str(v).lower() if isinstance(v, bool) else str(v)
            for v in values]
    with tempfile.TemporaryDirectory(prefix='tony_lidar_') as directory:
        helper = Path(directory) / 'askpass'
        helper.write_text('#!/bin/sh\nprintenv TONY_LIDAR_PASSWORD\n')
        helper.chmod(0o700)
        proc = subprocess.run(
            ['ssh', '-o', 'ConnectTimeout=5', '-o', 'StrictHostKeyChecking=yes',
             '-o', 'NumberOfPasswordPrompts=1', os.getenv('TONY_ROBOT_SSH', 'tony@192.168.1.129'),
             shlex.join(['bash', '-s', '--', *args])],
            input=script, text=True, capture_output=True,
            env=dict(os.environ, SSH_ASKPASS=str(helper), SSH_ASKPASS_REQUIRE='force',
                     TONY_LIDAR_PASSWORD=password), start_new_session=True, timeout=20)
        if proc.returncode:
            raise RuntimeError(proc.stderr.strip() or '写入车端雷达配置失败')


def main():
    os.environ['ROS_DOMAIN_ID'] = '129'
    rclpy.init()
    node = rclpy.create_node('robot_lidar_panel')
    root = tk.Tk()
    root.title('真机激光雷达调参')
    frame = ttk.Frame(root, padding=14)
    frame.pack(fill='both', expand=True)
    frequency, distance = tk.DoubleVar(value=10), tk.DoubleVar(value=2.5)
    mode, compensate = tk.StringVar(), tk.BooleanVar()
    status, live = tk.StringVar(value='读取真机参数…'), tk.StringVar()
    result = queue.Queue()
    current = None

    def slider(label, var, start, end, step):
        ttk.Label(frame, text=label).pack(anchor='w')
        tk.Scale(frame, variable=var, from_=start, to=end, resolution=step,
                 orient='horizontal', length=390).pack(fill='x')

    slider('驱动请求扫描频率 (Hz，实际转速取决于型号)', frequency, 5, 20, .1)
    slider('全局代价地图障碍标记距离 (m)', distance, .5, 10, .1)
    ttk.Label(frame, text='扫描模式（留空自动，也可指定固件支持的名称）').pack(anchor='w')
    ttk.Combobox(frame, textvariable=mode, values=('', 'Sensitivity')).pack(fill='x')
    ttk.Checkbutton(frame, text='角度补偿（补齐角度采样，不提升回波灵敏度）',
                    variable=compensate).pack(anchor='w')
    ttk.Label(frame, textvariable=live, wraplength=450).pack(anchor='w')
    ttk.Label(frame, textvariable=status, wraplength=450).pack(anchor='w')

    def read():
        h = read_parameters(node, '/rplidar_node', HARDWARE)
        d = read_parameters(node, '/global_costmap/global_costmap', (RANGE,))
        if [v.type for v in (*h, *d)] != [3, 4, 1, 3]:
            raise RuntimeError('运行节点返回的参数类型不匹配')
        return h[0].double_value, h[1].string_value, h[2].bool_value, d[0].double_value

    def work(fn):
        apply_button.config(state='disabled')
        refresh_button.config(state='disabled')

        def run():
            try:
                result.put((True, fn()))
            except Exception as exc:
                result.put((False, str(exc)))
        threading.Thread(target=run, daemon=True).start()

    def refresh():
        work(lambda: (read(), '已读取运行值'))

    def apply():
        if current is None:
            return
        hardware = (float(frequency.get()), mode.get().strip(), bool(compensate.get()))
        if hardware[1] and not re.fullmatch(r'[a-zA-Z0-9 _.-]{1,40}', hardware[1]):
            status.set('扫描模式名称无效')
            return
        selected = float(distance.get())
        pending = CONFIG / 'lidar_mark_range'
        try:
            saved = float(pending.read_text())
        except (OSError, ValueError):
            saved = current[3]
        if hardware != current[:3]:
            if not messagebox.askokcancel('重启雷达', '会短暂中断激光，请先结束导航并停车。确定应用？'):
                return
        if hardware != current[:3] or selected != saved:
            password = simpledialog.askstring('连接机器人', 'SSH 密码（已配置密钥时可留空）', show='*')
            if password is None:
                return
        else:
            password = ''
        old = current

        def change():
            if hardware != old[:3]:
                remote_apply(REMOTE, (*hardware, *old[:3]), password)
            actual = read()
            if hardware != old[:3] and actual[:3] != hardware:
                raise RuntimeError('驱动参数读回与请求不一致')
            if selected != saved:
                remote_apply(SAVE_RANGE, (selected,), password)
                CONFIG.mkdir(parents=True, exist_ok=True)
                with tempfile.NamedTemporaryFile(mode='w', dir=CONFIG, delete=False) as stream:
                    stream.write(str(selected) + '\n')
                    pending = Path(stream.name)
                pending.replace(CONFIG / 'lidar_mark_range')
            msg = ('标记距离已保存，点课程「复位整个测试」后生效。'
                   if selected != actual[3] else '已应用并读回驱动参数。')
            return actual, msg
        work(change)

    def poll():
        nonlocal current
        try:
            ok, value = result.get_nowait()
        except queue.Empty:
            pass
        else:
            if ok:
                current, msg = value
                frequency.set(current[0])
                mode.set(current[1])
                compensate.set(current[2])
                pending = CONFIG / 'lidar_mark_range'
                try:
                    distance.set(float(pending.read_text()) if pending.exists() else current[3])
                except (OSError, ValueError):
                    distance.set(current[3])
                live.set(f'运行值：{current[0]:g} Hz（请求值），{current[1] or "自动"}，'
                         f'全局标记 {current[3]:g} m')
                status.set(msg)
            else:
                status.set(value)
            apply_button.config(state='normal' if current is not None else 'disabled')
            refresh_button.config(state='normal')
        root.after(150, poll)

    buttons = ttk.Frame(frame)
    buttons.pack(anchor='e')
    refresh_button = ttk.Button(buttons, text='读取运行值', command=refresh)
    refresh_button.pack(side='left')
    apply_button = ttk.Button(buttons, text='应用', command=apply)
    apply_button.pack(side='left')
    refresh()
    root.after(150, poll)
    root.mainloop()


if __name__ == '__main__':
    main()
