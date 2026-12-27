"""Exercise the real one-shot sequence with inert RPC/actuator peers; no ROS graph or motion."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

spec = importlib.util.spec_from_file_location(
    'shared_prepare', Path(__file__).resolve().parents[1] / 'k1muse_bringup/startup_prepare.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


@pytest.mark.parametrize('fetch_enabled,survey_enabled,fetch_ready,survey_error,succeeds', [
    (True, False, True, '', True),
    (False, True, False, '', True),
    (True, True, True, '', True),
    (True, True, False, '', True),
    (True, True, True, 'no_scannable_layers', True),
    (True, True, False, 'no_scannable_layers', False),
    (False, False, True, '', False),
])
def test_one_shared_preparation_reports_independent_businesses(
        fetch_enabled, survey_enabled, fetch_ready, survey_error, succeeds):
    client = lambda: NS(wait_for_service=Mock(return_value=True))
    reset = client()
    reset.call_async = Mock(return_value=NS(success=True, message='written'))
    logger = NS(info=Mock(), warning=Mock())
    initial = {'busy': False, 'motion_inhibited': False, 'ready': False,
               'wake_feedback': {'enabled': True},
               'warehouse': {'loaded_map_id': 'map', 'load_error': '',
                             'fetch_config_error': 'bad pick profile' if survey_enabled else ''}}
    final = {'manager_instance': 'manager', 'context_id': 'context', 'fetch_ready': fetch_ready, 'fetch_blocked_reason': 'fetch_not_calibrated' if not fetch_ready else '',
             'fetch_admission': {'酒精': {'ready': fetch_ready}},
             'survey': {'enabled': survey_enabled, 'admission_error': survey_error}}
    inspected = iter([initial, final])
    origin = {'x': 1.0, 'y': 2.0, 'yaw': 0.3}
    operations = []

    def rpc(_, operation, arguments=None):
        if operation == 'inspect':
            return None, next(inspected)
        return None, {'token': 'test-session'} if operation == 'claim_control' else {}

    def operation(name, arguments=None):
        operations.append((name, arguments))
        return {'tasks': {'建图起点': origin}} if name == 'get_points' else {}

    fake = NS(web=client(), manager=client(), resources=client(), reset=reset,
              config={'enabled': fetch_enabled}, prepare_survey=survey_enabled,
              enable_voice=True, inference_ready=lambda: True, idle=lambda: True,
              states={'odom': NS(header=NS(stamp=NS(sec=0, nanosec=101)),
                                pose=NS(pose=NS(position=NS(x=0., y=0.), orientation=NS(z=0., w=1.))))},
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=100)),
              intent_state={'mode': 'rules', 'active_startup_mode': 'cloud'},
              rpc=Mock(side_effect=rpc), operation=Mock(side_effect=operation),
              create_timer=Mock(return_value=Mock()), request=Mock(), prepare_standby=Mock(),
              response=lambda value, *_: value, get_logger=lambda: logger)
    fake.wait = lambda condition, *_: condition() or pytest.fail('unexpected preparation wait')
    if succeeds:
        module.Preparation.run(fake)
        reset.call_async.assert_called_once()
        fake.prepare_standby.assert_called_once_with(True)
        assert any(call.args[1] == 'set_navigation_compute' and call.args[2]['state'] == 'parked'
                   for call in fake.rpc.call_args_list)
        assert operations.count(('set_mode', {'mode': 'MANUAL'})) == 1
        assert operations.count(('set_initial_pose', origin)) == 1
        log = logger.info.call_args.args[0]
        assert 'ROBOT READY:' in log and 'mode=rules; requested=cloud' in log
        assert ('fetch=ready' in log) == (fetch_enabled and fetch_ready)
        assert ('survey=ready' in log) == (survey_enabled and not survey_error)
    else:
        with pytest.raises(RuntimeError, match='no business ready|neither fetch nor survey'):
            module.Preparation.run(fake)
        assert reset.call_async.call_count == int(fetch_enabled or survey_enabled)
        logger.info.assert_not_called()


def test_startup_only_closes_gripper_and_keeps_the_default_arm_pose():
    result = NS(status=4, result=NS(result=3, reason=0, fault_source=0))
    handle = NS(accepted=True, get_result_async=Mock(return_value=result))
    arm = NS(wait_for_server=Mock(return_value=True), send_goal_async=Mock(return_value=handle))
    fake = NS(config={'grasp': {'mode': 'front', 'front': {
        'calibration_confirmed': True, 'poses': {'ready': [.24, 0., .18, 0., 0.]}}}},
        prepare_survey=False, arm=arm,
        states={'arm': NS(current_x=.15, current_y=0., current_z=.04, target_gripper_rad=.5,
                          header=NS(stamp=NS(sec=0, nanosec=101)))},
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=100)),
        idle=lambda: True, response=lambda value, *_: value)
    fake.wait = lambda condition, *_: condition() or pytest.fail('unexpected wait')
    module.Preparation.prepare_standby(fake, True)
    arm.send_goal_async.assert_called_once()
    goal = arm.send_goal_async.call_args.args[0]
    assert goal.command == module.ArmCommand.Goal.GRIPPER
    assert goal.target_rad == 0.0


def test_closed_default_gripper_needs_no_startup_arm_command():
    fake = NS(states={'arm': NS(target_gripper_rad=0.0)}, arm=NS(send_goal_async=Mock()))
    module.Preparation.prepare_standby(fake, True)
    fake.arm.send_goal_async.assert_not_called()

def test_placement_start_retries_initial_pose_while_odometry_is_not_stopped_fresh():
    pose = {'x': -0.65, 'y': -1.95, 'yaw': 3.141592653589793}
    info = {'busy': False, 'motion_inhibited': False, 'ready': False,
            'restock_test_pose': pose,
            'warehouse': {'loaded_map_id': 'map', 'load_error': '', 'fetch_config_error': ''}}
    client = lambda: NS(wait_for_service=Mock(return_value=True))
    logger = NS(info=Mock(), warning=Mock())
    operations = []

    def rpc(_, operation, arguments=None):
        if operation == 'inspect':
            return None, info
        if operation == 'claim_control':
            return None, {'token': 'test-session'}
        return None, {}

    def operation(name, arguments=None):
        operations.append((name, arguments))
        if name == 'set_initial_pose' and operations.count(('set_initial_pose', pose)) == 1:
            raise RuntimeError('set_initial_pose: relocalization_requires_fresh_stopped_odometry')
        return {}

    fake = NS(web=client(), manager=client(), config={'enabled': True}, prepare_survey=False,
              enable_voice=False, inference_ready=lambda: True, idle=lambda: True,
              rpc=Mock(side_effect=rpc), operation=Mock(side_effect=operation),
              create_timer=Mock(return_value=Mock()), request=Mock(), get_logger=lambda: logger,
              wait=lambda condition, *_: True)
    module.Preparation.run(fake, placement_test=True)
    assert operations.count(('set_initial_pose', pose)) == 2
    assert 'ROBOT READY: restock placement test at shelf' in logger.info.call_args.args[0]

def test_startup_retries_manager_inspect_until_it_answers():
    calls = []

    def rpc(client, operation, arguments=None):
        calls.append(operation)
        if len(calls) == 1:
            raise RuntimeError('inspect timeout/unresolved; no automatic replay')
        return None, {'busy': False}

    node = NS(manager=object(), rpc=Mock(side_effect=rpc), wait=lambda condition, *_: True)
    assert module.inspect_manager(node) == {'busy': False}
    assert calls == ['inspect', 'inspect']
