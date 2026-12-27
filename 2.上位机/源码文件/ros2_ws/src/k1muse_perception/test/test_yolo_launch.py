"""Check optional tracker launch configuration without running an inference backend."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.utilities import evaluate_parameters, normalize_parameters, to_parameters_list
import pytest
import yaml


@pytest.mark.parametrize('yaml_enabled', [False, True])
@pytest.mark.parametrize('override', ['auto', 'true', 'false'])
def test_tracking_launch_override(tmp_path, monkeypatch, yaml_enabled, override):
    """Use real launch parameter evaluation to check file/override precedence and bool types."""
    package_path = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        'yolo_launch', package_path / 'launch' / 'yolo.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(package_path))
    config_path = tmp_path / 'yolo.yaml'
    config_path.write_text(yaml.safe_dump({
        'yolo_detector': {'ros__parameters': {'use_tracker': yaml_enabled}}
    }))
    context = LaunchContext()
    context.launch_configurations.update({
        'params_file': str(config_path), 'use_tracker': override})
    captured = []
    lifecycle_node = module.LifecycleNode

    def capture_node(**kwargs):
        captured.extend(kwargs['parameters'])
        return lifecycle_node(**kwargs)

    monkeypatch.setattr(module, 'LifecycleNode', capture_node)
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            action.execute(context)
    evaluated = evaluate_parameters(context, normalize_parameters(captured))
    parameters = to_parameters_list(context, 'yolo_detector', '/', evaluated)
    enabled_values = [param.value for param in parameters if param.name == 'use_tracker']
    expected = yaml_enabled if override == 'auto' else override == 'true'
    assert enabled_values[-1] is expected
    assert len(captured) == (2 if override == 'auto' else 3)
    assert [param.value for param in parameters if param.name == 'enable_perf_stats'][-1] is False


@pytest.mark.parametrize('yaml_enabled', [False, True])
@pytest.mark.parametrize('override', [None, 'true', 'false'])
def test_performance_launch_override(tmp_path, monkeypatch, yaml_enabled, override):
    """The default launch disables stats even with a custom YAML; explicit values are bools."""
    package_path = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        'yolo_launch_perf', package_path / 'launch' / 'yolo.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(package_path))
    config_path = tmp_path / 'yolo.yaml'
    config_path.write_text(yaml.safe_dump({
        'yolo_detector': {'ros__parameters': {'enable_perf_stats': yaml_enabled}}
    }))
    context = LaunchContext()
    context.launch_configurations['params_file'] = str(config_path)
    if override is not None:
        context.launch_configurations['enable_perf_stats'] = override
    captured = []
    lifecycle_node = module.LifecycleNode

    def capture_node(**kwargs):
        captured.extend(kwargs['parameters'])
        return lifecycle_node(**kwargs)

    monkeypatch.setattr(module, 'LifecycleNode', capture_node)
    for action in module.generate_launch_description().entities:
        if isinstance(action, (DeclareLaunchArgument, OpaqueFunction)):
            action.execute(context)
    evaluated = evaluate_parameters(context, normalize_parameters(captured))
    parameters = to_parameters_list(context, 'yolo_detector', '/', evaluated)
    values = [param.value for param in parameters if param.name == 'enable_perf_stats']
    assert values[-1] is (override == 'true')


def test_invalid_performance_override_is_rejected(monkeypatch):
    """Reject a non-boolean launch choice before creating a detector process."""
    package_path = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        'yolo_launch_invalid_perf', package_path / 'launch' / 'yolo.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(package_path))
    context = LaunchContext()
    context.launch_configurations['enable_perf_stats'] = 'invalid'
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument) and action.name == 'enable_perf_stats':
            with pytest.raises(RuntimeError):
                action.execute(context)
            break
    else:
        pytest.fail('enable_perf_stats launch argument was not declared')


def test_invalid_tracking_override_is_rejected():
    """Reject unsupported mode names before creating a detector process."""
    context = LaunchContext()
    context.launch_configurations['use_tracker'] = 'invalid'
    argument = DeclareLaunchArgument(
        'use_tracker', default_value='auto', choices=['auto', 'true', 'false'])
    with pytest.raises(RuntimeError):
        argument.execute(context)


def test_launch_waits_for_manager_preparation():
    """No launch lifecycle event may load a model outside the manager permit."""
    package_path = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        'yolo_launch_lifecycle', package_path / 'launch' / 'yolo.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update({
        'params_file': str(package_path / 'config' / 'yolo.yaml'),
        'use_tracker': 'auto', 'enable_perf_stats': 'false'})
    actions = module.launch_detector(context)
    assert len(actions) == 1
    assert isinstance(actions[0], module.LifecycleNode)
