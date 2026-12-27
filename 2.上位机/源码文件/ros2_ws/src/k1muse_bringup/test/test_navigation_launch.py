"""Evaluate both real launch modes and the effective holonomic/clock parameters."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest
import rclpy
from rclpy.context import Context
import yaml


@pytest.mark.parametrize('composition', ['false', 'true'])
@pytest.mark.parametrize('sim_time', ['false', 'true'])
def test_navigation_modes_preserve_parameters_and_routes(monkeypatch, composition, sim_time):
    package = Path(__file__).resolve().parents[1]
    upstream = package.parent / 'navigation2/nav2_bringup'
    spec = importlib.util.spec_from_file_location('navigation_launch',
                                                 package / 'launch/navigation.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory',
                        lambda name: str(upstream if name == 'nav2_bringup' else package))
    nodes, components, containers = [], [], []
    for name, bucket in [('Node', nodes), ('ComposableNode', components),
                         ('ComposableNodeContainer', containers)]:
        factory = getattr(module, name)

        def capture(_factory=factory, _bucket=bucket, **kwargs):
            _bucket.append(kwargs)
            return _factory(**kwargs)

        monkeypatch.setattr(module, name, capture)
    context = LaunchContext()
    context.launch_configurations.update(map='/test/maps/room.yaml',
                                         use_composition=composition, use_sim_time=sim_time,
                                         navigation_autostart='false',
                                         navigation_output='/test/navigation_output')
    description = module.generate_launch_description()
    default_mode = next(a for a in description.entities
                        if isinstance(a, DeclareLaunchArgument) and a.name == 'use_composition')
    assert ''.join(part.perform(context) for part in default_mode.default_value) == 'true'
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    standalone = [n for n in nodes if n['name'] != 'navigation_rviz']
    assert len(standalone) == len(components) == 9
    assert {n['name'] for n in standalone} == {n['name'] for n in components}
    assert sum(n['condition'].evaluate(context) for n in standalone) == (
        0 if composition == 'true' else 9)
    assert containers[0]['condition'].evaluate(context) is (composition == 'true')
    assert containers[0]['executable'] == 'component_container_isolated'

    def evaluated(parameters):
        return evaluate_parameters(context, normalize_parameters(parameters))

    # The full files must reach the process as well as the component: internally
    # created costmaps read global arguments, not parent parameter overrides.
    files = evaluated(containers[0]['parameters'])
    original = yaml.safe_load(Path(files[0]).read_text())
    for name in ['local_costmap', 'global_costmap']:
        assert original[name][name]['ros__parameters']['use_sim_time'] is (sim_time == 'true')
    assert Path(files[1]).samefile(package / 'config/nav2_navigation.yaml')
    # Exercise the real ROS parameter matcher with the container's global node
    # remap and the exact child-name overrides used by Costmap2DROS. No Nav2
    # lifecycle activation, simulated movement or velocity publisher is involved.
    ros_context = Context()
    rclpy.init(context=ros_context, domain_id=183, args=[
        '--ros-args', '--params-file', str(files[0]), '--params-file', str(files[1]),
        '-r', '__node:=nav2_container'])
    children = []
    try:
        for name, frame in [('local_costmap', 'odom'), ('global_costmap', 'map')]:
            child = rclpy.create_node(name, context=ros_context, cli_args=[
                '--ros-args', '-r', '__ns:=/' + name, '-r', name + ':__node:=' + name],
                automatically_declare_parameters_from_overrides=True)
            children.append(child)
            assert child.get_fully_qualified_name() == '/' + name + '/' + name
            assert child.get_parameter('global_frame').value == frame
            assert child.get_parameter('use_sim_time').value is (sim_time == 'true')
            assert child.get_parameter('resolution').value == 0.1
    finally:
        for child in children:
            child.destroy_node()
        rclpy.shutdown(context=ros_context)
    for separate, composed in zip(standalone, components):
        assert evaluated(separate['parameters']) == evaluated(composed['parameters'])
        assert separate['remappings'] == composed['remappings']
        name = separate['name']
        parameters = evaluated(composed['parameters'])
        if name == 'map_server':
            assert parameters[-1]['yaml_filename'] == '/test/maps/room.yaml'
        if name == 'lifecycle_manager_navigation':
            assert parameters[-1]['autostart'] is False
            assert list(parameters[-1]['node_names']) == [
                'controller_server', 'planner_server', 'behavior_server',
                'bt_navigator', 'velocity_smoother']
        if name in ['controller_server', 'behavior_server']:
            assert separate['remappings'] == [('cmd_vel', '/cmd_vel_nav')]
    smoother = next(n for n in components if n['name'] == 'velocity_smoother')
    assert smoother['remappings'][0] == ('cmd_vel', '/cmd_vel_nav')
    assert smoother['remappings'][1][1].perform(context) == '/test/navigation_output'


def test_holonomic_scoring_keeps_obstacles_and_final_orientation():
    package = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((package / 'config/nav2_navigation.yaml').read_text())
    control = config['controller_server']['ros__parameters']
    follow = control['FollowPath']
    assert follow['xy_goal_tolerance'] == control['general_goal_checker']['xy_goal_tolerance']
    assert follow['min_vel_y'] < 0 < follow['max_vel_y']
    assert follow['critics'] == ['RotateToGoal', 'Oscillation', 'BaseObstacle',
                                 'Twirling', 'PathDist', 'GoalDist']
    assert follow['Twirling.scale'] > 0
    assert follow['vx_samples'] == follow['vy_samples'] == follow['vtheta_samples'] == 15
    for flag in ['debug_trajectory_details', 'publish_evaluation', 'publish_trajectories']:
        assert follow[flag] is False
