from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]


def load(relative):
    spec = spec_from_file_location('course_module', ROOT / relative)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_view_is_only_two_rviz_processes(tmp_path, monkeypatch):
    view = load('launch/real_course_view.launch.py')
    monkeypatch.setattr(view, 'get_package_share_directory', lambda _: str(ROOT))
    # Keep the generated files until both the launch actions and their parameters are checked.
    monkeypatch.setattr(view, 'TemporaryDirectory', lambda **_: SimpleNamespace(name=str(tmp_path)))
    actions = view.setup(LaunchContext())
    processes = [(n.node_package, n.node_executable) for n in actions if isinstance(n, Node)]
    assert processes == [('rviz2', 'rviz2')] * 2
    assert (tmp_path / 'arm_view.yaml').is_file()
    layout = yaml.safe_load((tmp_path / 'full_course.rviz').read_text())
    panels = layout['Panels']
    images = [d['Topic'] for d in layout['Visualization Manager']['Displays']
              if d.get('Class') == 'rviz_default_plugins/Image' and d.get('Enabled', True)]
    assert {t['Value'] for t in images} == {'/camera_debug/rgb/compressed', '/course/grasp/image/compressed'}
    overlays = [d for d in layout['Visualization Manager']['Displays']
                if d.get('Name') in ('Bowl Detection', 'Marker Detection')]
    assert len(overlays) == 2 and not any(d['Enabled'] for d in overlays)
    assert all(t['Depth'] == 1 and t['History Policy'] == 'Keep Last'
               for t in images + [d['Topic'] for d in overlays])
    assert all(t['Value'].endswith('/compressed') and t['Reliability Policy'] == 'Best Effort'
               for t in images)
    assert any(p['Class'] == 'tony_slam/ArmDirectSlider' for p in panels)


def test_no_duplicate_real_manager(monkeypatch):
    module = load('launch/full_course.launch.py')
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(ROOT))
    ctx = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    ctx.launch_configurations.update(real='true', domain_id='129', mission='true')
    with pytest.raises(RuntimeError, match='--view-only'):
        module.setup(ctx)


@pytest.mark.parametrize('ports,expected', [(32, 64), (96, 96)])
def test_course_discovery_preserves_hardware(tmp_path, ports, expected):
    mod = load('scripts/course_dds.py')
    driver = tmp_path / 'dds.xml'
    original = f'''<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
      <transport_descriptor><type>UDPv4</type><maxInitialPeersRange>{ports}</maxInitialPeersRange>
      </transport_descriptor></profiles>'''
    driver.write_text(original)
    for ip in (None, '192.168.1.114'):
        out = tmp_path / 'course.xml'
        mod.write_profile(driver, out, ip)
        doc = ET.parse(out)
        assert int(doc.findtext('.//{*}maxInitialPeersRange')) == expected
        assert doc.findtext('.//{*}interfaceWhiteList/{*}address') == ip
        assert driver.read_text() == original
