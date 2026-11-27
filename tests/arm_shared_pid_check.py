"""Run in an isolated ROS domain. Exercise saved configuration against simulated RAM."""
import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import rclpy
from rclpy.parameter import Parameter

script = Path(__file__).resolve().parents[1] / 'hardware/tony_arm_control/scripts/arm_position_pid.py'
spec = importlib.util.spec_from_file_location('arm_position_pid', script)
pid = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pid)


def check():
    ram = {}
    writes = []

    def connect():
        node = pid.PositionPID()

        def register(client, *, cmd_type, name, reg, value=None):
            assert (cmd_type, name) in [('group', 'arm'), ('single', 'gripper')]
            assert reg in ('Position_P_Gain', 'Position_I_Gain', 'Position_D_Gain')
            size = 4 if name == 'arm' else 1
            key = (name, reg)
            if client is node.writer:
                writes.append(key)
                ram[key] = [value] * size
            return ram.setdefault(key, [0] * size)

        node.register = register
        return node

    node = connect()
    node.reconcile()
    assert len(writes) == 6
    gains = {'p': 720, 'i': 600, 'd': 900}
    result = node.set_parameters_atomically([Parameter(k, value=v) for k, v in gains.items()])
    assert result.successful, result.reason
    writes.clear()
    node.reconcile()
    assert len(writes) == 3 and all(name == 'arm' for name, _ in writes)
    node.destroy_node()

    node = connect()
    assert node.arm == gains and node.gripper == pid.DEFAULT
    unchanged = pid.PATH.read_bytes()
    assert not node.set_parameters_atomically([Parameter('i', value=-1)]).successful
    assert unchanged == pid.PATH.read_bytes()
    ram['arm', 'Position_I_Gain'][2] = 0
    writes.clear()
    node.reconcile()
    node.reconcile()
    assert writes == [('arm', 'Position_I_Gain')]
    assert ram['arm', 'Position_I_Gain'] == [600] * 4
    assert json.loads(unchanged)['arm'] == gains
    node.destroy_node()


if __name__ == '__main__':
    rclpy.init()
    try:
        with TemporaryDirectory() as temp:
            pid.PATH = Path(temp) / 'position_pid.json'
            check()
    finally:
        rclpy.shutdown()
    print('PASS: shared four-axis gains, independent gripper, persistence, RAM reset and idle reconciliation')
