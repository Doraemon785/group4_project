import unittest
from tony_slam_traffic.desktop import native_gui_environment


class DesktopEnvironmentTests(unittest.TestCase):
    def test_clear_ide_identity_and_snap_modules_without_changing_ros_or_display(self):
        parent={'GIO_LAUNCHED_DESKTOP_FILE':'/snap/code.desktop',
                'GIO_LAUNCHED_DESKTOP_FILE_PID':'123','CHROME_DESKTOP':'code.desktop',
                'GIO_MODULE_DIR':'/snap/code/gio','SNAP_LIBRARY_PATH':'/snap/core20/lib',
                'SNAP':'/snap/code/281',
                'GSETTINGS_SCHEMA_DIR':'/home/user/snap/code/281/.local/share/glib-2.0/schemas',
                'GTK_IM_MODULE_FILE':'/home/user/snap/code/common/.cache/immodules.cache',
                'ROS_DOMAIN_ID':'94','DISPLAY':':1','IGN_PARTITION':'scene_a',
                'XDG_DATA_DIRS':'/snap/code/share',
                'XDG_DATA_DIRS_VSCODE_SNAP_ORIG':'/usr/share',
                'QT_IM_MODULE':'ibus'}
        child=native_gui_environment(parent)
        self.assertNotIn('GIO_LAUNCHED_DESKTOP_FILE',child)
        self.assertNotIn('GIO_LAUNCHED_DESKTOP_FILE_PID',child)
        self.assertNotIn('GIO_MODULE_DIR',child)
        self.assertNotIn('SNAP_LIBRARY_PATH',child)
        self.assertNotIn('GSETTINGS_SCHEMA_DIR',child)
        self.assertNotIn('GTK_IM_MODULE_FILE',child)
        self.assertNotIn('CHROME_DESKTOP',child)
        self.assertEqual(child['XDG_DATA_DIRS'],'/usr/share')
        self.assertEqual(child['ROS_DOMAIN_ID'],'94')
        self.assertEqual(child['DISPLAY'],':1')
        self.assertEqual(child['IGN_PARTITION'],'scene_a')
        self.assertEqual(child['QT_IM_MODULE'],'ibus')
        self.assertEqual(parent['GIO_LAUNCHED_DESKTOP_FILE'],'/snap/code.desktop')
