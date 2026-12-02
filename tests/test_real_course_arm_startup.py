import runpy
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

module = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                            'hardware/tony_course_robot/startup_arm.py'))
Startup = module['Startup']
ARM = module['ARM']


class ArmStartupTests(unittest.TestCase):
    def setUp(self):
        self.startup = Startup(Mock())
        self.startup.info = Mock()
        self.startup.servo = Mock(return_value=(2048, 1))
        self.startup.register = Mock()
        self.startup.call = Mock()
        self.startup.controller = Mock()
        self.startup.switch = Mock()
        self.empty = SimpleNamespace(joint_names=ARM, mode='', profile_type='')
        self.position = SimpleNamespace(joint_names=ARM, mode='position', profile_type='time')
        self.hand = SimpleNamespace(mode='position')

    def test_refuses_mode_change_without_supported_pose(self):
        self.startup.info.side_effect = [self.empty, self.hand]
        with self.assertRaisesRegex(RuntimeError, '--supported'):
            self.startup.prepare(False)
        self.startup.call.assert_not_called()
        self.startup.switch.assert_not_called()
        self.startup.register.assert_not_called()

    def test_existing_position_hold_is_not_rewritten(self):
        self.startup.info.side_effect = [self.position, self.hand]
        self.startup.prepare(False)
        self.startup.call.assert_not_called()
        self.startup.switch.assert_not_called()
        self.startup.register.assert_not_called()

    def test_empty_sdk_mode_is_initialized_even_if_torque_is_already_enabled(self):
        self.startup.info.side_effect = [self.empty, self.hand, self.position]
        self.startup.controller.side_effect = ['active', 'inactive']
        self.startup.prepare(True)
        self.startup.switch.assert_called_once_with(False)
        kind, path, request = self.startup.call.call_args.args
        self.assertEqual(path, '/px100/set_operating_modes')
        self.assertEqual((request.name, request.mode, request.profile_type), ('arm', 'position', 'time'))
        self.startup.register.assert_not_called()

    def test_jtc_rechecks_state_before_retry_after_lost_reply(self):
        self.startup.controller.side_effect = [None, 'unconfigured', 'inactive', 'active']
        self.startup.call.side_effect = [TimeoutError('lost DDS reply'), Mock(ok=True)]
        with patch('rclpy.spin_once'):
            self.startup.reconcile_controller()
        self.assertEqual([row.args[1].rsplit('/', 1)[-1] for row in self.startup.call.call_args_list],
                         ['load_controller', 'configure_controller'])
        self.assertEqual(self.startup.switch.call_args_list, [call(True)])


if __name__ == '__main__':
    unittest.main()
