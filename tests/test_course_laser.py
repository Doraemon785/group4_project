"""Check the final Nav2 parameters without starting a robot or Gazebo."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml

from tony_slam_traffic.field_inflation import configure_field_inflation


ROOT = Path(__file__).resolve().parents[1]


def generate_course(tmp_path, *, real=False, legacy=False):
    spec = spec_from_file_location('course', ROOT / 'launch/full_course.launch.py')
    course = module_from_spec(spec)
    spec.loader.exec_module(course)
    context = LaunchContext()
    for action in course.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(
        real=str(real).lower(), legacy_scene=str(legacy).lower(), managed_child='true',
        domain_id='129' if real else '205', rviz='false')
    with patch.object(course, 'get_package_share_directory', return_value=str(ROOT)), \
            patch.object(course.tempfile, 'mkdtemp', return_value=str(tmp_path)), \
            patch.object(course, 'course_tf_environment', return_value={}), \
            patch.object(course, 'stack', return_value=[]):
        actions = course.setup(context)
    params = yaml.safe_load((tmp_path / 'nav2.yaml').read_text())
    return params, [a for a in actions if isinstance(a, course.Node)]


@pytest.mark.parametrize('real', [False, True])
def test_course_filtered_scan_and_regulation(tmp_path, real, monkeypatch):
    monkeypatch.setenv('XDG_CONFIG_HOME', str(tmp_path))
    params, nodes = generate_course(tmp_path, real=real)
    if real:
        assert [n.node_executable for n in nodes if n.node_package == 'laser_filters'] == [
            'scan_to_scan_filter_chain']
    local = params['local_costmap']['local_costmap']['ros__parameters']
    grid = params['global_costmap']['global_costmap']['ros__parameters']
    configure_field_inflation(grid, ROOT, tmp_path)
    for costmap in (local, grid):
        scan = costmap['obstacle_layer']['scan']
        assert scan['topic'] == '/scan_nav2'
        assert scan['marking'] and scan['clearing'] and scan['inf_is_valid']
        assert 'bowl_keepout' in costmap['filters']
    assert grid['obstacle_layer']['active_radius'] == .5
    assert grid['inflation_layer']['inflation_radius'] == pytest.approx(.04)
    assert grid['block_inflation']['inflation_radius'] == pytest.approx(.20)
    assert local['plugins'] == ['obstacle_layer', 'denoise_layer', 'inflation_layer']
    assert local['denoise_layer'] == {
        'plugin': 'nav2_costmap_2d::DenoiseLayer',
        'minimal_group_size': 2,
        'group_connectivity_type': 8,
    }
    assert 'denoise_layer' not in grid['plugins']
    scan = local['obstacle_layer']['scan']
    assert scan['obstacle_max_range'] == 1.
    assert scan['raytrace_max_range'] == 10.
    inflation = local['inflation_layer']
    controller = params['controller_server']['ros__parameters']
    for name in ('FollowPath', 'PickupFollowPath'):
        rpp = controller[name]
        assert rpp['use_cost_regulated_linear_velocity_scaling']
        assert rpp['cost_scaling_dist'] == inflation['inflation_radius'] == .25
        assert rpp['inflation_cost_scaling_factor'] == inflation['cost_scaling_factor']
        assert 0 < rpp['regulated_linear_scaling_min_speed'] < rpp['desired_linear_vel']


def test_local_denoise_can_be_disabled(tmp_path, monkeypatch):
    params_file = ROOT / 'config/field_task.yaml'
    task = yaml.safe_load(params_file.read_text())
    task['navigation']['local_denoise'] = False
    read = Path.read_text

    def override(path, *args, **kwargs):
        return yaml.safe_dump(task) if path == params_file else read(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'read_text', override)
    params, _ = generate_course(tmp_path)
    local = params['local_costmap']['local_costmap']['ros__parameters']
    assert local['plugins'] == ['obstacle_layer', 'inflation_layer']
    assert 'denoise_layer' not in local


def test_legacy_course_scan_unchanged(tmp_path):
    params, _ = generate_course(tmp_path, legacy=True)
    for name in ('global_costmap', 'local_costmap'):
        grid = params[name][name]['ros__parameters']
        assert grid['obstacle_layer']['scan']['topic'] == '/scan'
        assert 'depth_layer' in grid['plugins']
