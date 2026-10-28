"""Scope the upstream Humble TF regression workaround to the course processes."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory


def course_tf_environment():
    version = ET.parse(Path(get_package_share_directory('tf2')) / 'package.xml').getroot().findtext('version')
    if version not in ('0.25.21', '0.25.22', '0.25.23'):
        return {}
    root = Path(os.environ.get('TONY_TF2_COMPAT_ROOT',
        str(Path.home() / '.cache/tony_slam/geometry2-0.25.20')))
    libraries = [root / 'install' / package / 'lib' for package in ('tf2_ros', 'tf2')]
    if not all((directory / ('lib' + package + '.so')).exists()
               for directory, package in zip(libraries, ('tf2_ros', 'tf2'))):
        raise RuntimeError('Installed tf2 ' + version + ' has an upstream MessageFilter deadlock regression. '
            'Run bash scripts/prepare_course_tf2.sh, then relaunch. '
            'See Docs/full_course/README.md and ros2/geometry2#995.')
    return {'LD_LIBRARY_PATH': ':'.join(map(str, libraries)) + ':' + os.environ.get('LD_LIBRARY_PATH', '')}
