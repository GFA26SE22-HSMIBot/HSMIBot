"""Parse deployment artifacts only: never invoke Docker/ROS or build an image."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET
import unittest

import yaml

from helpers import ROOT
from robot_mqtt_gateway.config import Config


class DeploymentTests(unittest.TestCase):
    def test_default_example_is_disabled_and_has_no_embedded_password(self):
        config=Config.load(ROOT/'ops/mqtt/gateway.staging.json.example')
        self.assertFalse(config.enabled)
        self.assertEqual(config.broker_port,8883)
        self.assertEqual(config.username,'hsmibot-robot')
        self.assertNotIn('password',json.loads((ROOT/'ops/mqtt/gateway.staging.json.example').read_text()))
        review=json.loads((ROOT/'ops/mqtt/authority-review.json.example').read_text())
        self.assertFalse(review['single_backend_acl_verified'])
        self.assertFalse(review['dds_wait_only_isolation_verified'])

    def test_gateway_is_manual_nonprivileged_arm64_and_external_persistent_state(self):
        compose=yaml.safe_load((ROOT/'ops/mqtt/compose.staging.yaml').read_text())
        self.assertEqual(set(compose['services']),{'robot-mqtt-gateway'})
        service=compose['services']['robot-mqtt-gateway']
        self.assertEqual(service['profiles'],['wait-staging'])
        self.assertEqual(service['restart'],'no')
        self.assertEqual(service['user'],'10001:10001')
        self.assertEqual(service['platform'],'linux/arm64')
        self.assertTrue(service['read_only'])
        self.assertEqual(service['cap_drop'],['ALL'])
        self.assertNotIn('privileged',service)
        self.assertNotIn('devices',service)
        self.assertNotIn('network_mode',service)
        self.assertNotIn('depends_on',service)
        volumes=service['volumes']
        writable=[volume for volume in volumes if not volume.get('read_only',False)]
        self.assertEqual(len(writable),1)
        self.assertEqual(writable[0]['target'],'/var/lib/hsmibot-mqtt')
        self.assertTrue(all(volume['bind']['create_host_path'] is False for volume in volumes))
        self.assertTrue(compose['networks']['wait-staging']['external'])

    def test_docker_image_default_only_prints_help_and_includes_no_agent_or_hardware(self):
        docker=(ROOT/'docker/robot-mqtt-gateway.Dockerfile').read_text()
        self.assertIn('USER 10001:10001',docker)
        self.assertIn('ROS_LOG_DIR=/tmp/ros-log',docker)
        self.assertIn('CMD ["--help"]',docker)
        self.assertNotIn('/robot_gateway',docker)
        for package in ('nav2','navigation2','robot_agent','ros_robot_controller','deptrum'):
            self.assertNotIn(package,docker)

    def test_dds_unicast_peers_and_domain_match_staging_network(self):
        xml=ET.parse(ROOT/'ops/mqtt/cyclonedds.xml.example')
        ns={'c':'https://cdds.io/config'}
        domain=xml.find('c:Domain',ns)
        self.assertEqual(domain.attrib['Id'],'78')
        self.assertEqual(domain.find('c:General/c:AllowMulticast',ns).text,'false')
        self.assertEqual({node.attrib['Address'] for node in domain.findall('c:Discovery/c:Peers/c:Peer',ns)},
                         {'172.30.78.2','172.30.78.3'})

    def test_acl_permissions_exactly_match_backend_contract(self):
        grants={};user=None
        for line in (ROOT/'ops/mqtt/acl.contract.example').read_text().splitlines():
            words=line.split()
            if not words or words[0]=='#':continue
            if words[0]=='user':user=words[1];grants[user]=set()
            elif words[0]=='topic':grants[user].add(tuple(words[1:]))
        root='hsmibot/v2/robots/hsmibot/'
        self.assertEqual(set(grants),{'hsmibot-robot','hsmibot-backend-active','hsmibot-robot-telemetry'})
        self.assertEqual(grants['hsmibot-robot'],{('read',root+'commands'),('read',root+'result-acks'),
            ('read',root+'cancels'),('read',root+'config-sync/requests'),('write',root+'command-acks'),('write',root+'step-results')})
        self.assertEqual(grants['hsmibot-backend-active'],{('write',root+'commands'),('write',root+'result-acks'),
            ('write',root+'cancels'),('write',root+'config-sync/requests'),('read',root+'command-acks'),('read',root+'step-results'),
            ('read',root+'telemetry')})
        self.assertEqual(grants['hsmibot-robot-telemetry'],{('write',root+'telemetry')})

class ManualConfigurationDeploymentTests(unittest.TestCase):
    def test_full_only_private_settings_and_persistent_state_are_represented(self):
        script=(ROOT/'ops/bringup/hsmibot-containers.sh').read_text()
        full,telemetry=script.split('docker create --name "$TELEMETRY"',1)
        self.assertIn('--env-file "$FULL_DIR/config-sync.env"',full)
        self.assertIn('gateway-key:/run/mqtt/gateway-key:ro',full)
        self.assertIn('backend-ca.pem:/run/mqtt/backend-ca.pem:ro',full)
        self.assertIn('$JOURNAL_DIR:/var/lib/hsmibot-mqtt',full)
        self.assertNotIn('CONFIG_SYNC',telemetry)
        self.assertNotIn('config-sync.env',telemetry)
        template=(ROOT/'ops/bringup/config-sync.env.example').read_text()
        self.assertIn('https://backend.example.test',template)
        self.assertIn('HSMIBOT_ROBOT_GATEWAY_KEY_FILE=',template)
        self.assertNotIn('HSMIBOT_ROBOT_GATEWAY_KEY=',template)
