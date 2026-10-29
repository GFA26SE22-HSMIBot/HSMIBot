"""Offline state machine tests with real SQLite and fake ROS/MQTT/clock."""

from datetime import datetime, timezone
import json
import sqlite3
from types import SimpleNamespace
from unittest import mock

from helpers import GatewayCase, canonical, command, result_ack
from robot_mqtt_gateway.protocol import Rejected, validate


class EngineTests(GatewayCase):
    def test_valid_wait_commits_receipt_before_ack_and_dispatch(self):
        original = self.transport.publish
        def persisted(topic,payload):
            self.assertIsNotNone(self.journal.get(1))
            self.assertFalse(self.journal.db.in_transaction)
            return original(topic,payload)
        self.transport.publish=persisted
        request=self.dispatch()
        self.assertEqual(request['type'],'CONDITION')
        self.assertEqual(request['action'],'WAIT')
        self.assertEqual(request['params'],{'duration_seconds':1})
        self.assertEqual(self.journal.get(1)['state'],'IN_FLIGHT')
        self.assertEqual(self.published('COMMAND_ACK')[0]['status'],'RECEIVED')
        self.assertEqual(self.published('STEP_RESULT'),[])

    def test_success_persisted_before_publish_and_only_application_ack_retires(self):
        row=self.complete()
        self.assertEqual(row['state'],'RESULT')
        result=json.loads(row['result'])
        validate(result,'STEP_RESULT')
        self.assertEqual(result['output'],{'duration_seconds':1})
        self.assertIsNone(result['error'])
        self.assertEqual(self.published('STEP_RESULT'),[result])
        self.receive(result_ack(self.cmd),kind='RESULT_ACK')
        self.assertEqual(self.journal.get(1)['state'],'ACKED')

    def test_early_success_never_claims_one_second_elapsed(self):
        self.dispatch()
        self.engine.ros_result(canonical(self.success()))
        self.assertIsNone(self.journal.get(1)['result'])
        self.assertEqual(self.engine.diagnostics['PREMATURE_WAIT_SUCCESS'],1)

    def test_invalid_json_qos_retained_topic_and_identity_never_dispatch(self):
        for changes in (dict(raw=b'{'),dict(raw=b'{"schemaVersion":2}'),dict(qos=0),dict(qos=2),
                        dict(retained=True),dict(topic=self.topics['STEP_RESULT']),
                        dict(raw=canonical(dict(self.cmd,robotId='alien')))):
            with self.subTest(changes=changes),self.assertRaises(Rejected):self.receive(**changes)
        self.engine.tick()
        self.assertEqual(self.ros.requests,[])
        self.assertIsNone(self.journal.get(1))
        self.assertEqual(self.transport.publications,[])

    def test_expired_new_command_is_discarded_without_fake_result(self):
        self.clock.advance(31)
        with self.assertRaises(Rejected):self.receive()
        self.assertIsNone(self.journal.get(1))
        self.assertFalse(self.transport.publications)

    def test_insufficient_time_produces_valid_failure_before_deadline(self):
        self.clock.advance(28.5)
        self.receive()
        self.engine.tick()
        self.assertEqual(self.ros.requests,[])
        result=self.published('STEP_RESULT')[0]
        self.assertEqual(result['status'],'FAILED')
        self.assertEqual(result['error'],'INSUFFICIENT_WAIT_DEADLINE')
        self.assertIsNone(result['output'])

    def test_unauthorized_commands_are_rejected(self):
        self.authority.permits=lambda:False
        with self.assertRaises(Rejected):self.receive()
        self.assertIsNone(self.journal.get(1))
        self.engine.tick()
        self.assertEqual(self.ros.requests,[])

    def test_authority_or_graph_loss_after_receipt_prevents_dispatch(self):
        self.receive()
        self.ros.is_ready=False
        self.engine.tick()
        self.assertEqual(self.ros.requests,[])
        self.ros.is_ready=True
        self.authority.permits=lambda:False
        self.engine.tick()
        self.assertEqual(self.ros.requests,[])

    def test_duplicate_deliveries_before_and_after_execution_never_dispatch_twice(self):
        self.dispatch()
        for _ in range(4):self.receive()
        self.engine.tick()
        self.assertEqual(len(self.ros.requests),1)
        self.clock.advance(1)
        self.engine.ros_result(canonical(self.success()))
        self.receive()
        self.engine.tick()
        self.assertEqual(len(self.ros.requests),1)
        self.assertEqual(len(self.published('COMMAND_ACK')),6)

    def test_conflicting_command_id_and_step_ownership_are_rejected(self):
        self.receive()
        for changes in (dict(missionId=99),dict(missionStepId=99),dict(expiresAt='2099-01-01T00:00:00Z'),
                        dict(commandId=2)):
            with self.subTest(changes=changes),self.assertRaises(Rejected):self.receive(dict(self.cmd,**changes))
        self.assertEqual(len(self.journal.rows('RECEIVED')),1)

    def test_duplicate_and_conflicting_ros_results_cannot_replace_success(self):
        row=self.complete()
        original=row['result']
        self.engine.ros_result(canonical(self.success()))
        self.engine.ros_result(canonical(dict(self.success(),status='FAILED',error='late',output={})))
        self.assertEqual(self.journal.get(1)['result'],original)
        self.assertEqual(len(self.ros.requests),1)

    def test_wrong_ros_correlation_or_graph_is_never_a_result(self):
        self.dispatch()
        self.clock.advance(1)
        for changes in (dict(workflow_id='other'),dict(step_id='other'),dict(status='CANCELED'),
                        dict(output={'duration_seconds':1}),dict(error='non-null')):
            self.engine.ros_result(canonical(dict(self.success(),**changes)))
        self.assertIsNone(self.journal.get(1)['result'])
        self.ros.is_ready=False
        self.engine.ros_result(canonical(self.success()))
        self.assertEqual(json.loads(self.journal.get(1)['result'])['error'],'ROS_GRAPH_ISOLATION_LOST')

    def test_agent_failure_preserves_actual_error_with_wire_output_projection(self):
        self.dispatch()
        self.engine.ros_result(canonical(dict(self.success(),status='FAILED',output={},error='private arbitrary error')))
        result=json.loads(self.journal.get(1)['result'])
        validate(result,'STEP_RESULT')
        self.assertEqual(result['error'],'private arbitrary error')
        self.assertIsNone(result['output'])

    def test_missing_ros_result_fails_before_expiry_and_never_republishes_request(self):
        self.dispatch()
        self.clock.advance(29)
        self.engine.tick()
        self.assertEqual(len(self.ros.requests),1)
        self.assertEqual(json.loads(self.journal.get(1)['result'])['status'],'FAILED')
        self.engine.tick()
        self.assertEqual(len(self.ros.requests),1)

    def test_after_expiry_uncertain_execution_is_preserved_for_review(self):
        self.dispatch()
        self.clock.advance(31)
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'],'REVIEW')
        self.assertEqual(self.published('STEP_RESULT'),[])
        self.receive()
        self.assertEqual(len(self.ros.requests),1)

    def test_lost_application_ack_retries_immutable_result_with_bounded_backoff(self):
        expected=self.complete()['result']
        times=[]
        for delay in (0.5,1,2,4,5,5):
            self.clock.advance(delay)
            self.engine.tick()
            row=self.journal.get(1)
            self.assertLessEqual(row['next_retry']-self.clock.wall,5)
            self.assertEqual(row['result'],expected)
            times.append(row['attempts'])
        self.assertEqual(times,list(range(2,8)))
        self.assertTrue(all(canonical(value)==expected for value in self.published('STEP_RESULT')))

    def test_restart_with_pending_result_keeps_exact_payload_and_no_execution(self):
        row=self.complete()
        self.reopen()
        self.clock.advance(5)
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['result'],row['result'])
        self.assertEqual(len(self.ros.requests),1)
        self.receive()
        self.assertEqual(canonical(self.published('STEP_RESULT')[-1]),row['result'])

    def test_restart_ambiguous_receipt_and_inflight_never_rerun(self):
        for dispatched in (False,True):
            with self.subTest(dispatched=dispatched):
                self.cmd=command(self.clock,commandId=10+int(dispatched),missionStepId=10+int(dispatched))
                self.receive()
                if dispatched:self.engine.tick()
                count=len(self.ros.requests)
                self.reopen()
                self.receive()
                self.engine.tick()
                self.assertEqual(len(self.ros.requests),count)
                row=self.journal.get(self.cmd['commandId'])
                self.assertEqual(json.loads(row['result'])['error'],'GATEWAY_RESTART_EXECUTION_UNCERTAIN')

    def test_restart_ambiguous_expired_record_requires_reconciliation(self):
        self.dispatch()
        self.clock.advance(31)
        self.reopen()
        self.receive()
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'],'REVIEW')
        self.assertIsNone(self.journal.get(1)['result'])
        self.assertEqual(len(self.ros.requests),1)

    def test_ack_matches_all_ids_and_cannot_ack_unfinished_command(self):
        self.receive()
        with self.assertRaises(Rejected):self.receive(result_ack(self.cmd),kind='RESULT_ACK')
        self.engine.tick()
        self.clock.advance(1)
        self.engine.ros_result(canonical(self.success()))
        for changes in (dict(commandId=99),dict(missionId=99),dict(missionStepId=99)):
            with self.assertRaises(Rejected):self.receive(dict(result_ack(self.cmd),**changes),kind='RESULT_ACK')
        self.assertEqual(self.journal.get(1)['state'],'RESULT')
        self.receive(result_ack(self.cmd),kind='RESULT_ACK')
        self.receive(result_ack(self.cmd),kind='RESULT_ACK')
        self.assertEqual(self.journal.get(1)['state'],'ACKED')

    def test_broker_reconnect_does_not_repeat_action_and_resumes_result_retries(self):
        self.dispatch()
        self.transport.ready=False
        self.transport.epoch+=1
        self.clock.advance(1)
        self.engine.ros_result(canonical(self.success()))
        self.engine.tick()
        self.assertEqual(self.published('STEP_RESULT'),[])
        self.transport.ready=True
        self.engine.tick()
        self.receive()
        self.assertEqual(len(self.ros.requests),1)
        self.assertEqual(self.published('STEP_RESULT')[-1]['status'],'FAILED')
        self.assertEqual(self.published('STEP_RESULT')[-1]['error'],'MQTT_DELIVERY_UNCERTAIN')

    def test_retry_window_exhaustion_preserves_unconfirmed_and_allows_late_ack(self):
        result=self.complete()['result']
        self.clock.advance(86431)
        count=len(self.transport.publications)
        self.engine.tick()
        self.assertEqual(self.journal.get(1)['state'],'UNCONFIRMED')
        self.assertEqual(self.journal.get(1)['result'],result)
        self.assertEqual(len(self.transport.publications),count)
        self.receive(result_ack(self.cmd),kind='RESULT_ACK')
        self.assertEqual(self.journal.get(1)['state'],'ACKED')

    def test_storage_failure_withholds_mqtt_puback(self):
        self.transport.events=[(self.topics['COMMAND'],canonical(self.cmd).encode(),1,False,77,1)]
        with mock.patch.object(self.journal,'accept',side_effect=sqlite3.OperationalError('disk')):
            with self.assertRaises(sqlite3.OperationalError):self.engine.pump()
        self.assertEqual(self.transport.acknowledgements,[])
        self.assertEqual(self.ros.requests,[])

    def test_receipt_puback_and_result_ack_are_after_durable_commit(self):
        self.transport.events=[(self.topics['COMMAND'],canonical(self.cmd).encode(),1,False,77,1)]
        def ack(mid,qos,epoch):
            self.assertIsNotNone(self.journal.get(1))
            self.assertFalse(self.journal.db.in_transaction)
        self.transport.ack=ack
        self.engine.pump()
        self.engine.tick()
        self.clock.advance(1)
        self.engine.ros_result(canonical(self.success()))
        self.transport.events=[(self.topics['RESULT_ACK'],canonical(result_ack(self.cmd)).encode(),1,False,78,1)]
        def result_stored(mid,qos,epoch):self.assertEqual(self.journal.get(1)['state'],'ACKED')
        self.transport.ack=result_stored
        self.engine.pump()

    def test_stale_connection_event_and_clock_jump_prevent_execution(self):
        with self.assertRaises(Rejected):self.receive(epoch=0)
        self.clock.wall+=5
        with self.assertRaises(Rejected):self.receive()
        self.assertIsNone(self.journal.get(1))

    def test_ros_publish_exception_never_retries_or_claims_success(self):
        self.receive()
        with mock.patch.object(self.ros,'dispatch',side_effect=RuntimeError('uncertain')) as dispatch:
            self.engine.tick()
            self.engine.tick()
            dispatch.assert_called_once()
        self.assertEqual(json.loads(self.journal.get(1)['result'])['status'],'FAILED')

    def test_expiry_during_durable_intent_commit_never_publishes_ros(self):
        self.receive()
        original=self.journal.mark_dispatch
        def slow_commit(ident):
            original(ident)
            self.clock.advance(29)
        with mock.patch.object(self.journal,'mark_dispatch',side_effect=slow_commit):self.engine.tick()
        self.assertEqual(self.ros.requests,[])
        self.assertEqual(json.loads(self.journal.get(1)['result'])['error'],'DISPATCH_FENCED_AFTER_DURABLE_INTENT')

    def test_disconnect_during_durable_intent_commit_never_publishes_ros(self):
        self.receive()
        original=self.journal.mark_dispatch
        def disconnect(ident):
            original(ident)
            self.transport.ready=False
        with mock.patch.object(self.journal,'mark_dispatch',side_effect=disconnect):self.engine.tick()
        self.assertEqual(self.ros.requests,[])
        self.assertEqual(json.loads(self.journal.get(1)['result'])['status'],'FAILED')

    def test_shutdown_prevents_new_dispatch_and_preserves_intent(self):
        self.receive()
        self.engine.close()
        self.engine.tick()
        self.assertEqual(self.ros.requests,[])
        self.assertEqual(self.journal.get(1)['state'],'RECEIVED')
