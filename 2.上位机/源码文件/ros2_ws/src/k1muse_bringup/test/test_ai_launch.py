"""Check selected participants and typed manager startup flags with real launch evaluation."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest


@pytest.mark.parametrize('voice', ['true', 'false'])
@pytest.mark.parametrize('yolo', ['true', 'false'])
@pytest.mark.parametrize('warehouse', ['', '/maps/pharmacy.warehouse.json'])
@pytest.mark.parametrize('mode', ['', 'local', 'cloud'])
def test_ai_combination_uses_one_manager(monkeypatch, voice, yolo, warehouse, mode):
    package = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('ai_launch', package / 'launch/ai.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name: '/share/' + name)
    captured = []
    node_action = module.Node

    def capture_node(**kwargs):
        captured.append(kwargs)
        return node_action(**kwargs)

    monkeypatch.setattr(module, 'Node', capture_node)
    context = LaunchContext()
    context.launch_configurations.update(enable_voice=voice, enable_yolo=yolo,
                                         warehouse_config_file=warehouse, voice_startup_mode=mode,
                                         drug_catalog_file='/field/drug_catalog.yaml')
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert len(captured) == 1
    assert captured[0]['executable'] == 'task_manager_node'
    params = evaluate_parameters(context, normalize_parameters(captured[0]['parameters']))[0]
    assert params['inference_auto_initialize'] is True
    assert params['inference_enable_voice'] is (voice == 'true')
    assert params['inference_enable_yolo'] is (yolo == 'true')
    assert 'task_points_file' not in params
    assert params['warehouse_config_file'] == warehouse
    assert params['drug_catalog_file'] == '/field/drug_catalog.yaml'
    assert len([a for a in description.entities if isinstance(a, OpaqueFunction)]) == 1
    processes = module.launch_inference(context)
    assert len(processes) == int(voice == 'true' or yolo == 'true')
    if processes:
        assert captured[1]['executable'] == 'ai_inference'
        assert 'name' not in captured[1]
        assert captured[1]['additional_env'] == {
            'SPACEMIT_PERFER_CORE_ID': '0,1,2,3',
            'SPACEMIT_DISABLE_TCM': '1',
        }
        arguments = captured[1]['arguments']
        assert '--drug-catalog-file' not in arguments
        assert arguments[:4] == ['--enable-voice', voice, '--enable-yolo', yolo]
        if voice == 'true' and mode:
            assert arguments[-2:] == ['--voice-startup-mode', mode]
        else:
            assert '--voice-startup-mode' not in arguments

@pytest.mark.parametrize('root', ['config', '/field/custom'])
@pytest.mark.parametrize('voice_override', [None, '/field/voice'])
def test_ai_uses_same_persistent_directory_defaults(monkeypatch, root, voice_override):
    package=Path(__file__).resolve().parents[1]
    spec=importlib.util.spec_from_file_location('ai_paths',package/'launch/ai.launch.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module,'get_package_share_directory',lambda name:'/share/'+name)
    captured=[]
    monkeypatch.setattr(module,'Node',lambda **kwargs:captured.append(kwargs))
    context=LaunchContext();context.launch_configurations['config_dir']=root
    if voice_override is not None:
        context.launch_configurations['voice_config_dir']=voice_override
    description=module.generate_launch_description()
    for action in description.entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(context)
    params=evaluate_parameters(context,normalize_parameters(captured[0]['parameters']))[0]
    assert params['drug_catalog_file']==root+'/drug_catalog.yaml'
    module.launch_inference(context)
    args=captured[1]['arguments']
    directory=args[args.index('--voice-config-dir')+1]
    assert directory.perform(context)==(voice_override or root)
