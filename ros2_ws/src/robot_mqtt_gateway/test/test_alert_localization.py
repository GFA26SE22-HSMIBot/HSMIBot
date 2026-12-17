from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.full_ros import FullRos
from robot_mqtt_gateway.localization import LocalizationGuard
from robot_mqtt_gateway.protocol import Rejected, VALIDATOR


def test_alert_and_manual_use_the_existing_operation_schema():
    request = dict(
        schemaVersion=2, type='OPERATION', robotId='hsmibot',
        requestId='3f0c2a8e-6b1d-4c1e-9a55-0d7f1d7f6a01', operation='AUTO_LOCALIZE',
        sentAt='2026-12-12T10:25:32Z', expiresAt='2026-12-12T10:25:42Z',
    )
    now = full_protocol.instant(request['sentAt'])
    for params in ({}, {'purpose': 'MANUAL'}, {'purpose': 'ALERT', 'eventAt': '2026-12-12T10:25:31Z'}):
        value = dict(request, params=params)
        VALIDATOR.validate(value)
        assert full_protocol.validate_operation(value, now) == value
    delayed = dict(request, params={'purpose': 'ALERT', 'eventAt': '2026-12-12T10:25:16Z'})
    assert full_protocol.validate_operation(delayed, now) == delayed
    with pytest.raises(Rejected, match='INVALID_OPERATION'):
        full_protocol.validate_operation(
            dict(request, params={'purpose': 'ALERT', 'eventAt': '2026-12-12T10:25:11Z'}), now)

    result = dict(mapKey='home', mapSha256='a' * 64, x=1.0, y=2.0, yaw=0.0, source='SCAN_MATCHING',
                  localizedAt='2026-12-12T10:25:31.800Z')
    ack = full_protocol.operation_ack(request['requestId'], 'AUTO_LOCALIZE', True,
                                      'ALERT_LOCATION_RESOLVED', request['sentAt'], result)
    VALIDATOR.validate(ack)
    assert not VALIDATOR.is_valid(dict(ack, accepted=False))
    assert not VALIDATOR.is_valid(dict(ack, status='AUTO_LOCALIZE_PUBLISHED'))


def test_alert_pose_is_read_only_and_rejects_motion_or_map_change():
    local = SimpleNamespace(map_path=Path('home.yaml'), record={'image_sha256': 'a' * 64}, point=Mock())
    ros = SimpleNamespace(
        mapping=SimpleNamespace(navigation_allowed=lambda: True),
        configuration=SimpleNamespace(syncing=False),
        localization=Mock(), _map=Mock(return_value=local), initial_pose=Mock(),
    )
    ros.localization.stationary_through.return_value = 100.25
    ros.localization.alert_amcl_pose.return_value = (1, 2, .3)
    ros.localization.scan_stamp = SimpleNamespace(sec=100, nanosec=0)
    ros.localization.scan_in_base.return_value = [(1, 2)]
    snapshot, scan, since = FullRos.prepare_alert_location(ros, 99)
    assert scan == [(1, 2)] and since == 99
    ros.localization.alert_amcl_pose.assert_not_called()
    assert FullRos.finish_alert_location(ros, snapshot, (1, 2, .3), 'SCAN_MATCHING', since) == dict(
        mapKey='home', mapSha256='a' * 64, x=1, y=2, yaw=.3,
        source='SCAN_MATCHING', localizedAt='1970-01-01T00:01:40.250Z')
    ros.localization.reset.assert_not_called()
    ros.initial_pose.publish.assert_not_called()

    ros.localization.stationary_through.return_value = None
    with pytest.raises(Rejected, match='ALERT_POSITION_CHANGED_OR_UNKNOWN'):
        FullRos.finish_alert_location(ros, snapshot, (1, 2, .3), 'SCAN_MATCHING', since)
    ros.localization.stationary_through.return_value = 100.25
    ros._map.return_value = SimpleNamespace(record={'image_sha256': 'b' * 64})
    with pytest.raises(Rejected, match='MAP_MISMATCH'):
        FullRos.finish_alert_location(ros, snapshot, (1, 2, .3), 'SCAN_MATCHING', since)


def test_odometry_checks_positions_between_event_and_result():
    def transform(x, sec=None):
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=0)),
                               transform=SimpleNamespace(translation=SimpleNamespace(x=x, y=0),
                                                         rotation=SimpleNamespace(x=0, y=0, z=0, w=1)))

    lookup = Mock(side_effect=lambda _parent, _child, at: transform(
        .2 if at is not None and 100.3e9 <= at <= 100.7e9 else 0, 101))
    guard = SimpleNamespace(buffer=SimpleNamespace(lookup_transform=lookup),
                            Time=lambda nanoseconds=None: nanoseconds, _stamp_fresh=lambda _stamp: True,
                            node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
                                now=lambda: SimpleNamespace(nanoseconds=101_050_000_000))))
    assert LocalizationGuard.stationary_through(guard, 100) is None
    lookup.side_effect = None
    lookup.return_value = transform(0, 101)
    assert LocalizationGuard.stationary_through(guard, 100) == 101

def test_stationary_check_accepts_recent_delayed_event_only_with_unbroken_odom():
    now = 117.1
    transform = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=117, nanosec=0)),
        transform=SimpleNamespace(translation=SimpleNamespace(x=0, y=0),
                                  rotation=SimpleNamespace(x=0, y=0, z=0, w=1)))
    guard = SimpleNamespace(buffer=SimpleNamespace(lookup_transform=Mock(return_value=transform)),
                            Time=lambda nanoseconds=None: nanoseconds, _stamp_fresh=lambda _stamp: True,
                            node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
                                now=lambda: SimpleNamespace(nanoseconds=int(now * 1e9)))))
    assert LocalizationGuard.stationary_through(guard, 100) is None
    assert LocalizationGuard.stationary_through(guard, 100, max_elapsed=30) == 117
    guard.buffer.lookup_transform.side_effect = RuntimeError("Missing odometry")
    assert LocalizationGuard.stationary_through(guard, 100, max_elapsed=30) is None
