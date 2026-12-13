from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.full_protocol import workflow_commands
from robot_mqtt_gateway.mission_preparation import MissionPreparation
from robot_mqtt_gateway.protocol import Rejected, VALIDATOR
from robot_mqtt_gateway.telemetry import TelemetryState


MAP = {'key': 'home', 'sha256': 'a' * 64}
POSE = (1.0, 2.0, 0.1)
ROW = {'id': 3, 'workflow': 7}


@pytest.fixture
def preparation():
    local = SimpleNamespace(record={'image_sha256': MAP['sha256']})
    ros = Mock()
    ros.prepare_mission_scan.return_value = local, [[1, 2]], 10.0
    ros.check_mission_map.return_value = local
    ros.localization.stationary_through.return_value = 12.0
    ros._publish_initial_pose.return_value = SimpleNamespace(sec=10, nanosec=750_000_000)
    ros.mission_pose_sample.return_value = None
    ros.confirm_mission_pose.return_value = True
    worker = Mock()
    worker.submit.return_value = Future()
    return MissionPreparation(7, 3, MAP, ros, worker, 0)


def test_seed_requires_distinct_consistent_post_seed_samples(preparation):
    p = preparation
    assert not p.poll(0)
    assert not p.poll(0.3)
    p.ros._publish_initial_pose.assert_not_called()
    p.work.set_result((*POSE, 1.0, 0.5))
    assert not p.poll(0.6)
    p.ros._publish_initial_pose.assert_called_once_with(*POSE)
    p.ros.mission_pose_sample.return_value = (11.3, POSE)
    assert not p.poll(0.9)
    assert not p.poll(1.2)  # the same AMCL observation cannot count twice
    p.ros.mission_pose_sample.return_value = (11.7, (3.0, 2.0, 0.1))
    assert not p.poll(1.5)  # precise AMCL estimate inconsistent with the scan
    p.ros.mission_pose_sample.return_value = (12.0, POSE)
    assert not p.poll(1.8)
    p.ros.mission_pose_sample.return_value = (12.3, (1.02, 2.01, 0.11))
    assert p.poll(2.1)
    p.ros.mission_pose_sample.assert_called_with(10.75)
    p.ros.confirm_mission_pose.assert_called_once()
    p.close()
    assert p.ros.localization.preparing_mission is None


def test_ambiguous_scan_retries_once_and_never_seeds(preparation):
    p = preparation
    assert not p.poll(0)
    p.work.set_exception(Rejected('AUTO_LOCALIZE_AMBIGUOUS'))
    assert not p.poll(0.3)
    p.worker.submit.return_value = Future()
    assert not p.poll(0.9)
    p.work.set_exception(Rejected('AUTO_LOCALIZE_AMBIGUOUS'))
    with pytest.raises(Rejected, match='LOCALIZATION_AMBIGUOUS'):
        p.poll(1.2)
    p.close()
    assert p.worker.submit.call_count == 2
    p.ros._publish_initial_pose.assert_not_called()
    assert p.ros.localization.reset.call_count == 3


def test_timeout_and_cancel_do_not_apply_a_late_match(preparation):
    p = preparation
    assert not p.poll(0)
    with pytest.raises(Rejected, match='LOCALIZATION_TIMEOUT'):
        p.poll(30)
    work = p.work
    p.close()
    assert work.cancelled()
    p.ros._publish_initial_pose.assert_not_called()
    p.ros.confirm_mission_pose.assert_not_called()


def test_map_change_before_seed_fails_closed(preparation):
    p = preparation
    assert not p.poll(0)
    p.work.set_result((*POSE, 1.0, 0.5))
    p.ros.check_mission_map.return_value = SimpleNamespace(record={'image_sha256': 'b' * 64})
    with pytest.raises(Rejected, match='LOCALIZATION_MAP_MISMATCH'):
        p.poll(0.3)
    p.ros._publish_initial_pose.assert_not_called()


def test_missing_stationary_evidence_does_not_seed_amcl(preparation):
    p = preparation
    assert not p.poll(0)
    p.work.set_result((*POSE, 1.0, 0.5))
    p.ros.localization.stationary_through.return_value = None
    assert not p.poll(0.3)
    assert p.ros.localization.reset.call_count == 2
    p.ros._publish_initial_pose.assert_not_called()


def test_gateway_dispatch_fence_refuses_emergency_then_rechecks_readiness(preparation):
    engine = FullEngine.__new__(FullEngine)
    engine.ros = preparation.ros
    engine.transport = SimpleNamespace(fire_alarm=Mock())
    engine.mission_map = 7, MAP
    engine.prepared_mission = 7
    engine.prepared_command = preparation
    preparation.local = engine.ros.check_mission_map.return_value
    preparation.since = 10.0
    alarm = engine.transport.fire_alarm
    alarm.blocks_mission.return_value = True
    assert engine.before_dispatch(ROW) == 'LOCALIZATION_EMERGENCY_ACTIVE'
    alarm.blocks_mission.return_value = False
    engine.ros.localization.stationary_through.return_value = None
    assert engine.before_dispatch(ROW) == 'LOCALIZATION_UNCERTAIN'
    engine.ros.localization.stationary_through.return_value = 12.0
    engine.ros.ready.return_value = True
    assert engine.before_dispatch(ROW) is None
    assert engine.prepared_command is None


def test_a_row_failed_with_its_mission_cannot_start_preparation_from_a_stale_queue():
    engine = FullEngine.__new__(FullEngine)
    engine.journal = Mock()
    engine.journal.rows.return_value = []
    engine._prepare_mission = Mock()
    assert not engine.dispatchable(ROW)
    engine._prepare_mission.assert_not_called()


def test_software_stop_aborts_only_undispatched_preparation():
    engine = FullEngine.__new__(FullEngine)
    engine.mission_map = 7, MAP
    engine.prepared_mission = None
    engine.prepared_command = None
    engine.journal = Mock()
    engine.journal.rows.return_value = [ROW]
    engine.failure = Mock()
    engine._stop_mission_preparation()
    engine.failure.assert_called_once_with(ROW, 'LOCALIZATION_STOPPED')

    engine.failure.reset_mock()
    engine.prepared_mission = 7
    engine._stop_mission_preparation()
    engine.failure.assert_not_called()


def test_workflow_map_and_mission_phase_are_optional_strict_wire_fields():
    command = dict(schemaVersion=2, type='COMMAND', robotId='hsmibot', commandId=3,
                   missionId=7, missionStepId=12, stepType='CONDITION', action='WAIT',
                   input={'duration_seconds': 1}, expiresAt='2026-12-13T01:00:00Z')
    workflow = dict(schemaVersion=2, type='WORKFLOW', robotId='hsmibot', missionId=7, commands=[command])
    assert workflow_commands(workflow) == [command]
    value = dict(workflow, missionMap=MAP)
    VALIDATOR.validate(value)
    assert workflow_commands(value) == [command]
    with pytest.raises(Rejected, match='INVALID_WORKFLOW'):
        workflow_commands(dict(workflow, missionMap=dict(MAP, sha256='bad')))

    state = TelemetryState(monotonic=lambda: 0, localization_source=True)
    state.on_localization_status('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_UNVERIFIED 7')
    sample = state.snapshot('a' * 32, 1, 1797123600)
    VALIDATOR.validate(sample)
    assert sample['localization']['missionId'] == 7
    state.on_localization_status('START_POSE_CONFIGURED AMCL_ACTIVE LOCALIZATION_READY')
    assert 'missionId' not in state.snapshot('a' * 32, 2, 1797123601)['localization']
