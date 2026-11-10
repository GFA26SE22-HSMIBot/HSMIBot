"""T02/T08 regression: one Mission WORKFLOW (MOVE_TO_POINT, WAIT, MOVE_TO_POINT) through the real FullEngine."""

from dataclasses import replace
import json

from helpers import GatewayCase, command
from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.full_engine import FullEngine
from robot_mqtt_gateway.protocol import canonical

CANCELED = full_protocol.CANCELED_BY_BACKEND


class WorkflowRegressionTests(GatewayCase):
    def setUp(self):
        super().setUp()
        self.config = replace(self.config, profile='full_navigation')
        self.ros.faulted, self.ros.active = False, None
        self.ros.stops, self.ros.cancels, self.ros.leases = [], [], []
        self.ros.busy = False
        def stop(step=None, fault=False):
            self.ros.stops.append((step, fault))
        self.ros.stop = stop
        self.ros.cancel = lambda step: self.ros.cancels.append(step)
        self.ros.idle = lambda: not self.ros.busy
        self.ros.local_ready = lambda kind: not self.ros.busy
        self.ros.renew = lambda *args: self.ros.leases.append(args)
        self.ros.poll = lambda: None
        self.engine = FullEngine(self.config, self.journal, self.transport, self.ros, self.authority,
                                 clock=lambda: self.clock.wall, monotonic=lambda: self.clock.mono)
        move = dict(stepType='NAVIGATE', action='MOVE_TO_POINT')
        self.steps = [command(self.clock, commandId=1, missionStepId=11, input=dict(x=1.0, y=2.0, yaw=0.0,
                                                                                    timeout_seconds=600), **move),
                      command(self.clock, commandId=2, missionStepId=12),
                      command(self.clock, commandId=3, missionStepId=13, input=dict(x=0.5, y=0.5, yaw=1.0,
                                                                                    timeout_seconds=600), **move)]

    def workflow(self):
        return json.dumps(dict(schemaVersion=2, type='WORKFLOW', robotId='hsmibot', missionId=2,
                               commands=self.steps), separators=(',', ':'))

    def send_workflow(self):
        self.receive(raw=self.workflow())

    def results(self):
        """Durable STEP_RESULTs in commandId order (each is published separately by the next tick)."""
        rows = [self.journal.get(i) for i in (1, 2, 3)]
        values = [json.loads(row['result']) for row in rows if row and row['result']]
        return [(value['commandId'], value['status'], value['error']) for value in values]

    def published_results(self):
        self.engine.tick()
        return sorted({(v['commandId'], v['status'], v['error']) for v in self.published('STEP_RESULT')})

    def finish(self, request, status='SUCCEEDED', error=None):
        if request['type'] == 'CONDITION':
            output = dict(action='WAIT', duration_seconds=1, reason='DELAY')
        else:
            output = {'action': 'MOVE_TO_POINT'} if status == 'SUCCEEDED' else {}
        self.engine.ros_result(canonical(dict(workflow_id=request['workflow_id'], step_id=request['step_id'],
                                              status=status, output=output, error=error)))

    def states(self):
        return [self.journal.get(i)['state'] for i in (1, 2, 3)]

    def test_one_workflow_runs_move_wait_move_strictly_in_order_with_separate_results(self):
        self.send_workflow()
        self.assertEqual([ack['commandId'] for ack in self.published('COMMAND_ACK')], [1, 2, 3])
        self.engine.tick()
        self.assertEqual([r['action'] for r in self.ros.requests], ['MOVE_TO_POINT'])
        # The WAIT is never started while the first goal is still running, however long it takes.
        for _ in range(5):
            self.clock.advance(20)
            self.engine.tick()
        self.assertEqual(self.states(), ['IN_FLIGHT', 'RECEIVED', 'RECEIVED'])
        self.assertEqual(len(self.ros.requests), 1)
        # A Backend resend of the whole WORKFLOW never re-executes any step.
        self.send_workflow()
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1)
        self.finish(self.ros.requests[0])
        self.assertEqual(self.results(), [(1, 'SUCCEEDED', None)])
        self.engine.tick()
        self.assertEqual([r['action'] for r in self.ros.requests], ['MOVE_TO_POINT', 'WAIT'])
        self.assertEqual(self.states(), ['RESULT', 'IN_FLIGHT', 'RECEIVED'])
        self.clock.advance(1)
        self.finish(self.ros.requests[1])
        self.engine.tick()
        self.assertEqual([r['action'] for r in self.ros.requests], ['MOVE_TO_POINT', 'WAIT', 'MOVE_TO_POINT'])
        self.assertEqual(self.ros.requests[2]['params']['x'], 0.5)
        self.finish(self.ros.requests[2])
        self.assertEqual(self.results(), [(1, 'SUCCEEDED', None), (2, 'SUCCEEDED', None), (3, 'SUCCEEDED', None)])
        self.assertEqual(json.loads(self.journal.get(2)['result'])['output'], {'duration_seconds': 1})
        self.assertEqual(self.published_results(), self.results(), 'one STEP_RESULT per step')
        self.send_workflow()
        self.engine.tick()
        self.assertEqual(len(self.ros.requests), 3, 'a resend after completion only replays results')

    def test_cancel_mid_navigation_fails_every_remaining_step_and_never_succeeds(self):
        self.send_workflow()
        self.engine.tick()
        first = self.ros.requests[0]
        # Only the running step's CANCEL has arrived; the queued steps must not run afterwards.
        cancel = {key: self.steps[0][key] for key in full_protocol.COMMON}
        self.engine.receive(topic=full_protocol.topics(self.config.topic_prefix)['CANCEL'],
                            raw=canonical(dict(cancel, type='CANCEL')), qos=1, retained=False,
                            epoch=self.transport.epoch)
        self.assertEqual(self.ros.cancels, [first['step_id']])
        self.assertEqual(self.results(), [(1, 'FAILED', CANCELED), (2, 'FAILED', CANCELED), (3, 'FAILED', CANCELED)])
        for _ in range(5):
            self.clock.advance(1)
            self.engine.tick()
        self.assertEqual(len(self.ros.requests), 1, 'no queued step starts after a cancel')
        # A late Nav2 SUCCEEDED for the canceled goal is unowned and changes nothing.
        self.finish(first)
        self.assertNotIn('SUCCEEDED', [status for _, status, _ in self.published_results()])
        self.assertEqual(json.loads(self.journal.get(1)['result'])['error'], CANCELED)

    def test_nav2_execution_timeout_is_distinct_from_cancel_and_stops_the_rest(self):
        self.send_workflow()
        self.engine.tick()
        self.finish(self.ros.requests[0], 'FAILED', 'NAVIGATION_EXECUTION_TIMEOUT')
        self.engine.tick()
        self.assertEqual(self.results(), [(1, 'FAILED', 'NAVIGATION_EXECUTION_TIMEOUT'),
                                          (2, 'FAILED', 'PREVIOUS_STEP_FAILED'),
                                          (3, 'FAILED', 'PREVIOUS_STEP_FAILED')])
        self.assertEqual(len(self.ros.requests), 1)
        self.assertNotIn(CANCELED, [error for _, _, error in self.results()])
