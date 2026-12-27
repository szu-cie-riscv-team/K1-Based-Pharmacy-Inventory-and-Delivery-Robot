"""Verify the C14 launch keeps all runtime selection in one YAML file."""

import importlib.util
from pathlib import Path

import yaml


def test_default_yaml_and_launch_contract(monkeypatch):
    package = Path(__file__).resolve().parents[1]
    config = package / 'config' / 'voice_input.yaml'
    values = yaml.safe_load(config.read_text())['voice_input']['ros__parameters']
    assert values['capture_device'] == 'plughw:0,0'
    assert values['kws_cpu'] == 1
    assert values['asr_cpu_ids'] == [2, 3]
    assert values['vad_cpu'] == 4
    assert values['wake_command_timeout_ms'] == 5000
    assert values['kws_keywords_file'] == ''
    assert (package / 'config' / 'wake_keywords.txt').read_text().strip() == 'x iǎo s ài @小赛'

    spec = importlib.util.spec_from_file_location(
        'voice_input_launch', package / 'launch' / 'voice_input.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(package))
    description = module.generate_launch_description()
    assert len(description.entities) == 2
