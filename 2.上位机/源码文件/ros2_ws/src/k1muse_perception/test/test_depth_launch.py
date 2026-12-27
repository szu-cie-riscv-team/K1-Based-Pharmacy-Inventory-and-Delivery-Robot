"""Check C10 YAML and algorithm overrides using real launch parameter evaluation."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.utilities import evaluate_parameters, normalize_parameters, to_parameters_list
import pytest
import yaml


@pytest.mark.parametrize('input_mode', ['off', 'marker', 'both'])
@pytest.mark.parametrize('yaml_algorithm', ['center_mean', 'yolo_weighted'])
@pytest.mark.parametrize('override', ['auto', 'center_mean', 'yolo_weighted'])
def test_depth_algorithm_override(tmp_path, monkeypatch, yaml_algorithm, override, input_mode):
    """Check that auto preserves YAML and an explicit algorithm overrides it."""
    package_path = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        'depth_launch', package_path / 'launch' / 'depth.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(package_path))
    config_path = tmp_path / 'depth.yaml'
    config_path.write_text(yaml.safe_dump({
        'depth_fusion': {'ros__parameters': {'algorithm': yaml_algorithm}}}))
    context = LaunchContext()
    context.launch_configurations.update({
        'params_file': str(config_path), 'algorithm': override, 'input_mode': input_mode})
    captured = []
    lifecycle_node = module.LifecycleNode

    def capture_node(**kwargs):
        captured.extend(kwargs['parameters'])
        return lifecycle_node(**kwargs)

    monkeypatch.setattr(module, 'LifecycleNode', capture_node)
    for action in module.generate_launch_description().entities:
        if isinstance(action, (DeclareLaunchArgument, OpaqueFunction)):
            action.execute(context)
    parameters = to_parameters_list(context, 'depth_fusion', '/', evaluate_parameters(
        context, normalize_parameters(captured)))
    values = [p.value for p in parameters if p.name == 'algorithm']
    assert values[-1] == (yaml_algorithm if override == 'auto' else override)
    assert len(captured) == (2 if override == 'auto' else 3)
    assert [p.value for p in parameters if p.name == 'input_mode'][-1] == input_mode


def test_invalid_algorithm_override():
    """Reject unsupported selection before creating a process."""
    context = LaunchContext()
    context.launch_configurations['algorithm'] = 'unknown'
    with pytest.raises(RuntimeError):
        DeclareLaunchArgument('algorithm', default_value='auto',
                              choices=['auto', 'center_mean', 'yolo_weighted']).execute(context)
