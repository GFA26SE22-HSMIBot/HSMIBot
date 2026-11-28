"""Phase 2: fire emergency pause contract + patrol checkpoint semantics."""

from decimal import Decimal
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.full_ros import FullRos, Patrol
from robot_mqtt_gateway.protocol import Rejected


def _pause_params(**extra):
    value = dict(sessionId='a1b2c3d4-e5f6-7890-abcd-ef1234567890', pauseReason='FIRE_DETECTED',
                 checkpointVersion=1, missionId=9, alertId=42)
    value.update(extra)
    return value


class EmergencyPauseProtocolTest(unittest.TestCase):
    def test_operation_accepts_emergency_pause_params(self):
        now = Decimal('1000')
        value = dict(schemaVersion=2, type='OPERATION', robotId='hsmibot',
                     requestId='a1b2c3d4-e5f6-7890-abcd-ef1234567890',
                     operation='EMERGENCY_PAUSE',
                     sentAt='1970-01-01T00:16:40.000Z',
                     expiresAt='1970-01-01T00:16:45.000Z',
                     params=_pause_params())
        full_protocol.validate_operation(value, now)

    def test_empty_params_rejected(self):
        now = Decimal('1000')
        value = dict(schemaVersion=2, type='OPERATION', robotId='hsmibot',
                     requestId='a1b2c3d4-e5f6-7890-abcd-ef1234567890',
                     operation='EMERGENCY_PAUSE',
                     sentAt='1970-01-01T00:16:40.000Z',
                     expiresAt='1970-01-01T00:16:45.000Z',
                     params={})
        with self.assertRaises(Rejected):
            full_protocol.validate_operation(value, now)

    def test_emergency_paused_step_result_validates(self):
        from helpers import Clock, command as make_command
        command = make_command(Clock(), stepType='NAVIGATE', action='PATROL_ZONE',
                               input=dict(waypoints=[dict(x=float(i), y=0.0, yaw=0.0) for i in range(5)],
                                          leg_timeout_seconds=30, max_speed=0.15, frame_id='map',
                                          dwell_seconds=0))
        output = dict(action='EMERGENCY_PAUSED',
                      sessionId='a1b2c3d4-e5f6-7890-abcd-ef1234567890',
                      alertId=42,
                      checkpoint=dict(legIndex=2, completedStops=2, waypointCount=5, phase='NAVIGATING'))
        message = full_protocol.message(command, 'STEP_RESULT', status='SUCCEEDED', output=output, error=None)
        self.assertEqual(message['output']['checkpoint']['legIndex'], 2)
        self.assertEqual(message['output']['checkpoint']['completedStops'], 2)


class CheckpointSemanticsTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.node.create_publisher = Mock(return_value=Mock())
        self.node.create_timer = Mock()
        self.node.create_subscription = Mock()
        self.node.create_client = Mock(return_value=Mock(wait_for_service=Mock(return_value=False)))
        self.ros = FullRos(self.node, Mock, Mock(), localization=Mock(ready=Mock(return_value=True)),
                           configuration=Mock(syncing=False, navigation_permitted=Mock(return_value=True),
                                              world_model=None),
                           twist_type=Mock, pose_type=None, empty_type=None, local_map=None, mapping=Mock(
                               navigation_allowed=Mock(return_value=True)))
        self.ros.execution = Mock(idle=Mock(return_value=True), stop_cleanly=Mock(), cancel=Mock())
        self.ros.lease = Mock()
        self.ros.teleop_velocity = None

    def test_p1_p2_done_going_to_p3_snapshots_leg_index_2(self):
        waypoints = [dict(x=float(i), y=0.0, yaw=0.0) for i in range(5)]
        params = dict(waypoints=waypoints, leg_timeout_seconds=30, max_speed=0.15, frame_id='map',
                      dwell_seconds=0)
        value = dict(workflow_id=1, step_id='step-patrol', type='NAVIGATE', action='PATROL_ZONE',
                     params=params)
        patrol = Patrol(value)
        patrol.leg = 2
        patrol.stops = [dict(status='REACHED'), dict(status='REACHED')]
        self.ros.patrol = patrol
        self.ros.active = dict(value, params=full_protocol.patrol_leg(params, waypoints[2]))
        checkpoint = self.ros._snapshot_checkpoint()
        self.assertEqual(checkpoint['legIndex'], 2)
        self.assertEqual(checkpoint['completedStops'], 2)
        self.assertEqual(checkpoint['waypointCount'], 5)
        self.assertEqual(checkpoint['incompleteWaypointIndex'], 2)
        self.assertEqual(checkpoint['phase'], 'NAVIGATING')

    def test_emergency_pause_locks_and_returns_checkpoint(self):
        waypoints = [dict(x=float(i), y=0.0, yaw=0.0) for i in range(5)]
        params = dict(waypoints=waypoints, leg_timeout_seconds=30, max_speed=0.15, frame_id='map',
                      dwell_seconds=0)
        value = dict(workflow_id=1, step_id='step-patrol', type='NAVIGATE', action='PATROL_ZONE',
                     params=params)
        patrol = Patrol(value)
        patrol.leg = 2
        patrol.stops = [{}, {}]
        self.ros.patrol = patrol
        self.ros.active = dict(value, params=full_protocol.patrol_leg(params, waypoints[2]))
        self.ros.execution.idle = Mock(side_effect=[False, True, True])
        checkpoint = self.ros.emergency_pause(_pause_params())
        self.assertTrue(self.ros.emergency_motion_lock)
        self.assertEqual(checkpoint['legIndex'], 2)
        self.assertIsNone(self.ros.patrol)
        self.ros.execution.stop_cleanly.assert_called()
        with self.assertRaises(Rejected):
            self.ros.teleop(dict(sessionId='s', sequence=1, linear=dict(x=0.1), angular=dict(z=0.0),
                                 expiresAt='2099-01-01T00:00:00.000Z'))


if __name__ == '__main__':
    unittest.main()
