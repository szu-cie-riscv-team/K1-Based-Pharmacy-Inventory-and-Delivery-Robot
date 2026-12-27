"""Evaluate catalog path propagation without launching nodes or hardware."""
import importlib.util
from pathlib import Path
from launch import LaunchContext
import pytest


def module(name):
    path = Path(__file__).resolve().parents[1] / 'launch' / (name + '.launch.py')
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


@pytest.mark.parametrize('catalog', ['', '/field/drug_catalog.yaml'])
def test_web_override_is_optional(monkeypatch, catalog):
    launch = module('web')
    captured = []
    monkeypatch.setattr(launch, 'Node', lambda **kwargs: captured.append(kwargs))
    context = LaunchContext()
    context.launch_configurations.update(config='/field/web.yaml', drug_catalog_file=catalog,
                                         config_dir='/field/config',voice_config_dir='',fetch_config_file='')
    launch.operator(context)
    assert len(captured) == 2
    assert len(captured[0]['parameters']) == (3 if catalog else 2)
    if catalog:
        assert captured[0]['parameters'][-1] == {'drug_catalog_file': catalog}


@pytest.mark.parametrize('catalog', ['', '/field/drug_catalog.yaml'])
@pytest.mark.parametrize('delivery', [False, True])
def test_robot_launch_passes_one_path_to_web_and_manager(monkeypatch, tmp_path, catalog, delivery):
    launch = module('robot')
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda name: '/share/' + name)
    includes = []
    monkeypatch.setattr(launch, 'IncludeLaunchDescription',
                        lambda source, launch_arguments: includes.append(dict(launch_arguments)))
    monkeypatch.setattr(launch, 'Node', lambda **kwargs: None)
    for name in ['fetch', 'warehouse', 'camera', 'web']:
        (tmp_path / (name + '.yaml')).write_text('qr: {no_qr: true}\n')
    (tmp_path / 'fetch.yaml').write_text(
        'qr: {no_qr: true}\ndelivery: {enabled: ' + str(delivery).lower() + '}\n')
    context = LaunchContext()
    context.launch_configurations.update(
        start_at_origin_empty='true', fetch_config_file=str(tmp_path / 'fetch.yaml'),
        warehouse_config_file=str(tmp_path / 'warehouse.yaml'), camera_params_file=str(tmp_path / 'camera.yaml'),
        web_config=str(tmp_path / 'web.yaml'), survey_config_file='', enable_voice='false', voice_backend='config',
        config_dir='/field/config', drug_catalog_file=catalog, voice_input_params='/input.yaml',
        voice_command_params='/command.yaml', voice_config_dir='/voice', yolo_params='/field/yolo.yaml',
        depth_params_file='/field/depth.yaml', target_transform_params_file='/field/target_transform.yaml',
        cv_params_file='/field/cv.yaml')
    launch.start(context)
    assert includes[0]['drug_catalog_file'] == (catalog or '/field/config/drug_catalog.yaml')
    ai = next(args for args in includes if 'enable_yolo' in args)
    assert ai['drug_catalog_file'] == includes[0]['drug_catalog_file']
    assert ai['fetch_config_file'] == includes[0]['fetch_config_file'] == str(tmp_path / 'fetch.yaml')
    assert ai['voice_config_dir'] == includes[0]['voice_config_dir'] == '/voice'
    assert ai['yolo_params'] == '/field/yolo.yaml'
    assert sum(args.get('params_file') == '/field/cv.yaml' for args in includes) == int(delivery)
    assert any(args.get('params_file') == '/field/depth.yaml' for args in includes)
    assert any(args.get('params_file') == '/field/target_transform.yaml' for args in includes)


@pytest.mark.parametrize('root', ['config', '/field/custom'])
@pytest.mark.parametrize('voice_override', ['', '/field/voice-override'])
def test_web_config_paths_are_resolved_without_consumers(monkeypatch, root, voice_override):
    launch=module('web')
    captured=[]
    monkeypatch.setattr(launch,'Node',lambda **kwargs: captured.append(kwargs))
    context=LaunchContext()
    context.launch_configurations.update(config='/field/web.yaml', config_dir=root,
        voice_config_dir=voice_override,drug_catalog_file='',fetch_config_file='')
    launch.operator(context)
    assert captured[0]['parameters'][1] == {'config_dir':root,'voice_config_dir':voice_override or root,'fetch_config_file':root+'/fetch.yaml'}


def test_standalone_web_uses_saved_web_and_fetch_config(monkeypatch, tmp_path):
    launch = module('web')
    captured = []
    monkeypatch.setattr(launch, 'Node', lambda **kwargs: captured.append(kwargs))
    (tmp_path / 'web.yaml').write_text('web_operator: {ros__parameters: {}}')
    context = LaunchContext()
    context.launch_configurations.update(config='', config_dir=str(tmp_path), voice_config_dir='',
                                         drug_catalog_file='', fetch_config_file='/custom/fetch.yaml')
    launch.operator(context)
    assert captured[0]['parameters'][0] == captured[1]['parameters'][0] == str(tmp_path / 'web.yaml')
    assert captured[0]['parameters'][1]['fetch_config_file'] == '/custom/fetch.yaml'
