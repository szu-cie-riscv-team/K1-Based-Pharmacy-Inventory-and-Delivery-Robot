"""Check C11 YAML and mounting-TF ownership overrides using real launch evaluation."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.utilities import evaluate_parameters, normalize_parameters, to_parameters_list
import pytest
import yaml


@pytest.mark.parametrize('yaml_publish', [True, False])
@pytest.mark.parametrize('override', ['auto', 'true', 'false'])
def test_mount_publication_override(tmp_path, monkeypatch, yaml_publish, override):
    """Allow bringup to be the sole authority without changing other parameters."""
    package = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location(
        'target_launch', package / 'launch' / 'target_transform.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(package))
    path = tmp_path / 'target.yaml'
    path.write_text(yaml.safe_dump({'target_transform': {'ros__parameters': {
        'publish_mount_tf': yaml_publish, 'camera_mount_xyz': [0.01, 0.02, 0.03]}}}))
    context = LaunchContext()
    context.launch_configurations.update({'params_file': str(path), 'publish_mount_tf': override})
    captured = []
    node = module.Node

    def capture(**kwargs):
        captured.extend(kwargs['parameters'])
        return node(**kwargs)

    monkeypatch.setattr(module, 'Node', capture)
    for action in module.generate_launch_description().entities:
        if isinstance(action, (DeclareLaunchArgument, OpaqueFunction)):
            action.execute(context)
    parameters = to_parameters_list(context, 'target_transform', '/', evaluate_parameters(
        context, normalize_parameters(captured)))
    values = [p.value for p in parameters if p.name == 'publish_mount_tf']
    assert values[-1] == (yaml_publish if override == 'auto' else override == 'true')
    mounts = [p.value for p in parameters if p.name == 'camera_mount_xyz']
    assert list(mounts[-1]) == [0.01, 0.02, 0.03]


def test_invalid_mount_override():
    """Reject invalid ownership selection before starting the process."""
    context = LaunchContext()
    context.launch_configurations['publish_mount_tf'] = 'invalid'
    with pytest.raises(RuntimeError):
        DeclareLaunchArgument('publish_mount_tf', default_value='auto',
                              choices=['auto', 'true', 'false']).execute(context)
