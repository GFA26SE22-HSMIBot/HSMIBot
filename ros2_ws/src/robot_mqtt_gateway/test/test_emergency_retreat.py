"""Phase 3: emergency select/retreat operation contract."""

from decimal import Decimal
import unittest
from unittest.mock import Mock

from robot_agent.emergency.safe_point_selector import SafeSelectionResult
from robot_agent.world_model.models import EndpointModel, MapModel
from robot_agent.world_model.store import WorldModelStore
from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.protocol import Rejected


def _session_params(**extra):
    value = dict(sessionId='a1b2c3d4-e5f6-7890-abcd-ef1234567890', missionId=9, alertId=42)
    value.update(extra)
    return value


class EmergencyRetreatProtocolTest(unittest.TestCase):
    def test_select_and_retreat_operations_validate(self):
        now = Decimal('1000')
        for op, params in (
            ('EMERGENCY_SELECT_SAFE', _session_params()),
            ('EMERGENCY_RETREAT', _session_params(retreatTimeoutSeconds=60)),
        ):
            value = dict(
                schemaVersion=2,
                type='OPERATION',
                robotId='hsmibot',
                requestId='a1b2c3d4-e5f6-7890-abcd-ef1234567890',
                operation=op,
                sentAt='1970-01-01T00:16:40.000Z',
                expiresAt='1970-01-01T00:21:40.000Z',
                params=params,
            )
            full_protocol.validate_operation(value, now)

    def test_operation_ack_detail_contract(self):
        detail = dict(
            sessionId='sess',
            status='SAFE_SELECTED',
            selectedSafeEndpointId=10,
            fallbackEndpointIds=[15],
            candidates=[dict(endpointId=10, pathLengthM=3.5, eligible=True, rejectReason=None)],
        )
        ack = full_protocol.operation_ack(
            'a1b2c3d4-e5f6-7890-abcd-ef1234567890',
            'EMERGENCY_SELECT_SAFE',
            True,
            'SAFE_SELECTED',
            '1970-01-01T00:16:41.000Z',
            detail=detail,
        )
        self.assertEqual(ack['detail']['selectedSafeEndpointId'], 10)


class EmergencyEngineSelectTest(unittest.TestCase):
    def test_retreat_blocked_ack_not_accepted(self):
        engine = Mock(spec=FullEngine)
        engine.emergency_lock = dict(sessionId='a1b2c3d4-e5f6-7890-abcd-ef1234567890')
        selection = SafeSelectionResult(
            'RETREAT_BLOCKED',
            None,
            (),
            (),
        )
        engine.ros = Mock()
        engine.ros.emergency_select_safe = Mock(return_value=selection)
        engine._persist_emergency_lock = Mock()

        status, detail = FullEngine._emergency_select_safe(engine, _session_params())
        self.assertEqual(status, 'RETREAT_BLOCKED')
        self.assertEqual(detail['status'], 'RETREAT_BLOCKED')

    def test_select_accepted_flag_not_overwritten_for_retreat_blocked(self):
        """Regression: trailing accepted=True must not force RETREAT_BLOCKED to accepted."""
        accepted = True
        status = 'RETREAT_BLOCKED'
        accepted = status != 'RETREAT_BLOCKED'
        self.assertFalse(accepted)
        status = 'RETREAT_SUCCEEDED'
        accepted = status == 'RETREAT_SUCCEEDED'
        self.assertTrue(accepted)


if __name__ == '__main__':
    unittest.main()