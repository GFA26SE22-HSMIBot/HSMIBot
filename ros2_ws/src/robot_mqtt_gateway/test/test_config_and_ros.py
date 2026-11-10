"""Offline startup, authority evidence and ROS containment boundaries."""

import ast
from dataclasses import asdict, replace
from datetime import datetime, timezone
import importlib
import importlib.util
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest import mock

from helpers import ROOT, GatewayCase, canonical
from robot_mqtt_gateway.__main__ import main
from robot_mqtt_gateway.config import Authority, Config, private_file
from robot_mqtt_gateway.protocol import Rejected
from robot_mqtt_gateway.ros_bridge import RosBridge


class AuthorityTests(GatewayCase):
    def setUp(self):
        super().setUp()
        self.review=dict(broker_host=self.config.broker_host,broker_port=8883,
            topic_prefix=self.config.topic_prefix,robot_id='hsmibot',robot_username=self.config.username,
            backend_username='hsmibot-backend-active',single_backend_acl_verified=True,
            retained_messages_disabled=True,canonical_database_preserved=True,dds_wait_only_isolation_verified=True,
            valid_until=datetime.fromtimestamp(self.clock.wall+3600,timezone.utc).isoformat().replace('+00:00','Z'))

    def write_review(self):
        p=Path(self.config.authority_review_file)
        p.write_text(json.dumps(self.review))
        p.chmod(0o600)

    def load(self,config=None):
        return Authority(config or self.config,clock=lambda:self.clock.wall).load()

    def test_valid_expiring_external_review_and_expiration(self):
        self.write_review()
        authority=self.load()
        self.assertTrue(authority.permits())
        self.clock.advance(3600)
        self.assertFalse(authority.permits())

    def test_absent_or_disabled_authority_is_fail_closed(self):
        with self.assertRaises(Rejected):self.load()
        self.write_review()
        with self.assertRaisesRegex(Rejected,'STAGING_DISABLED'):self.load(replace(self.config,enabled=False))

    def test_review_requires_every_acl_backend_database_and_dds_precondition(self):
        original=dict(self.review)
        for key in original:
            self.review=dict(original)
            del self.review[key]
            self.write_review()
            with self.subTest(missing=key),self.assertRaises(Rejected):self.load()
        for key in ('single_backend_acl_verified','retained_messages_disabled','canonical_database_preserved',
                    'dds_wait_only_isolation_verified'):
            self.review=dict(original,**{key:False})
            self.write_review()
            with self.subTest(false=key),self.assertRaises(Rejected):self.load()

    def test_mismatched_identity_namespace_and_stale_review_rejected(self):
        original=dict(self.review)
        for key,value in (('broker_host','different.example'),('broker_port',8883.0),('robot_id','another'),
            ('robot_username','backend'),('backend_username','another-backend'),('topic_prefix','different/v1'),
            ('valid_until','2000-01-01T00:00:00Z'),('valid_until','2099-01-01T00:00:00Z')):
            self.review=dict(original,**{key:value})
            self.write_review()
            with self.subTest(key=key,value=value),self.assertRaises(Rejected):self.load()

    def test_secret_and_review_permissions_symlinks_devices_and_limits(self):
        p=self.directory/'private'
        p.write_bytes(b'offline-secret')
        p.chmod(0o600)
        self.assertEqual(private_file(p),b'offline-secret')
        p.chmod(0o644)
        with self.assertRaises(Rejected):private_file(p)
        p.chmod(0o600)
        with self.assertRaises(Rejected):private_file(p,limit=1)
        link=self.directory/'private-link'
        link.symlink_to(p)
        with self.assertRaises(OSError):private_file(link)
        with self.assertRaises(Rejected):private_file(self.directory)

    def test_config_rejects_insecure_ports_types_wildcards_and_relative_paths(self):
        for changes in (dict(broker_port=1883),dict(enabled='true'),dict(topic_prefix='a/#'),
                        dict(state_dir='relative'),dict(broker_host='mqtt://broker'),dict(transit_margin_seconds=0)):
            with self.subTest(changes=changes),self.assertRaises(Rejected):replace(self.config,**changes)

    def test_check_config_and_disabled_runtime_do_not_import_ros_or_open_journal(self):
        cfg=self.directory/'config.json'
        cfg.write_text(json.dumps(asdict(replace(self.config,enabled=False))))
        with mock.patch('robot_mqtt_gateway.__main__.run',side_effect=AssertionError('runtime forbidden')) as run, \
                mock.patch('sys.stdout',new=io.StringIO()),mock.patch('sys.stderr',new=io.StringIO()):
            self.assertEqual(main(['--config',str(cfg),'--check-config']),0)
            self.assertEqual(main(['--config',str(cfg),'--run-wait-only-staging']),2)
        run.assert_not_called()

    def test_malformed_config_does_not_leak_credential_contents(self):
        cfg=self.directory/'config.json'
        cfg.write_text('{"password":"sensitive"}')
        err=io.StringIO()
        with mock.patch('sys.stderr',new=err):self.assertEqual(main(['--config',str(cfg),'--check-config']),2)
        self.assertNotIn('sensitive',err.getvalue())


class RosContainmentTests(GatewayCase):
    def setUp(self):
        super().setUp()
        endpoint=lambda name:SimpleNamespace(node_name=name,node_namespace='/')
        self.node=mock.Mock()
        self.node.get_node_names_and_namespaces.return_value=[('robot_mqtt_gateway','/'),('robot_agent_wait_only_test','/')]
        self.pubs={'/robot_agent/step_result':[endpoint('robot_agent_wait_only_test')],
                   '/robot_agent/step_request':[endpoint('robot_mqtt_gateway')],'/cmd_vel':[]}
        self.subs={'/robot_agent/step_request':[endpoint('robot_agent_wait_only_test')],'/cmd_vel':[]}
        self.node.get_publishers_info_by_topic.side_effect=lambda topic:self.pubs[topic]
        self.node.get_subscriptions_info_by_topic.side_effect=lambda topic:self.subs[topic]
        self.bridge=RosBridge(self.node,SimpleNamespace)

    def test_only_existing_step_request_is_published(self):
        self.assertTrue(self.bridge.ready())
        request={'workflow_id':'w','step_id':'s','type':'CONDITION','action':'WAIT','params':{'duration_seconds':1}}
        self.bridge.dispatch(request)
        self.node.create_publisher.assert_called_once_with(SimpleNamespace,'/robot_agent/step_request',10)
        self.assertEqual(json.loads(self.node.create_publisher.return_value.publish.call_args.args[0].data),request)
        self.node.create_client.assert_not_called()

    def test_normal_agent_hardware_or_extra_cli_node_refuses_dispatch(self):
        for name in ('robot_agent','ros_robot_controller','controller_server','_ros2cli_123'):
            self.node.get_node_names_and_namespaces.return_value=[('robot_mqtt_gateway','/'),(name,'/')]
            self.assertFalse(self.bridge.ready())
            with self.assertRaises(RuntimeError):self.bridge.dispatch({})
        self.node.create_publisher.return_value.publish.assert_not_called()

    def test_duplicate_agent_or_unauthorized_request_publisher_refuses_dispatch(self):
        self.pubs['/robot_agent/step_request'].append(SimpleNamespace(node_name='terminal',node_namespace='/'))
        self.assertFalse(self.bridge.ready())
        self.pubs['/robot_agent/step_request'].pop()
        self.subs['/robot_agent/step_request'].append(self.subs['/robot_agent/step_request'][0])
        self.assertFalse(self.bridge.ready())

    def test_cmd_vel_graph_and_unavailable_discovery_fail_closed(self):
        self.pubs['/cmd_vel']=[object()]
        self.assertFalse(self.bridge.ready())
        self.pubs['/cmd_vel']=[]
        self.subs['/cmd_vel']=[object()]
        self.assertFalse(self.bridge.ready())
        self.subs['/cmd_vel']=[]
        self.node.get_node_names_and_namespaces.side_effect=RuntimeError('unavailable')
        self.assertFalse(self.bridge.ready())

    def test_gateway_sources_import_no_agent_hardware_or_legacy_gateway(self):
        directory=ROOT/'ros2_ws/src/robot_mqtt_gateway/robot_mqtt_gateway'
        for path in directory.glob('*.py'):
            for node in ast.walk(ast.parse(path.read_text())):
                names=([item.name for item in node.names] if isinstance(node,ast.Import)
                       else [node.module or ''] if isinstance(node,ast.ImportFrom) else [])
                if (path.name in ('telemetry.py', 'localization.py') and isinstance(node,ast.ImportFrom) and node.module=='geometry_msgs.msg'
                        and [item.name for item in node.names]==['PoseWithCovarianceStamped']):
                    continue  # read-only localization pose; never a velocity/motion message
                if (path.name=='full_runtime.py' and isinstance(node,ast.ImportFrom) and node.module=='geometry_msgs.msg'
                        and [item.name for item in node.names]==['PoseWithCovarianceStamped']):
                    continue  # SET_INITIAL_POSE publishes /initialpose only; never a goal or velocity
                if (path.name=='full_runtime.py' and isinstance(node,ast.ImportFrom) and node.module=='geometry_msgs.msg'
                        and [item.name for item in node.names]==['Twist']):
                    # The Gateway is the only MQTT consumer, so TELEOP originates here. The explicit
                    # entrypoint injects the type; full_ros.py stays message-agnostic and the sample
                    # still traverses velocity_smoother, collision_monitor and NavigationGate.
                    continue
                self.assertFalse(any(name.startswith(('robot_gateway','robot_agent.adapters','nav2_msgs',
                    'cv2','serial','smbus','geometry_msgs')) for name in names),path)

    def test_fake_mqtt_through_actual_isolated_pipeline_returns_exact_backend_result(self):
        spec=importlib.util.spec_from_file_location('c5_existing_wait_test',
            ROOT/'ros2_ws/src/robot_agent/test/test_isolated_wait_agent.py')
        module=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with module.fake_ros_agent() as (target,_ros):
            agent=target.WaitOnlyTestAgentNode()
            # The actual handler's injectable sleep replaces wall-clock waiting;
            # no live ROS, network, hardware or executor thread is constructed.
            agent._dispatcher._registry.get('CONDITION')._sleep=self.clock.advance
            def forward(request):
                self.ros.requests.append(request)
                agent._request_callback(SimpleNamespace(data=canonical(request)))
            self.ros.dispatch=forward
            self.receive()
            self.engine.tick()
            self.assertEqual(len(agent._worker.pending),1)
            agent._worker.run_next()
            results=agent.publications['/robot_agent/step_result']
            self.assertEqual(len(results),1)
            self.engine.ros_result(canonical(results[0]))
            self.engine.tick()
            self.assertEqual(self.published('STEP_RESULT')[0],dict(schemaVersion=2,type='STEP_RESULT',
                robotId='hsmibot',commandId=1,missionId=2,missionStepId=3,
                status='SUCCEEDED',output={'duration_seconds':1},error=None))
            self.receive()
            self.engine.tick()
            self.assertEqual(len(self.ros.requests),1)
            self.assertEqual(agent._worker.pending,[])
            agent.close()
