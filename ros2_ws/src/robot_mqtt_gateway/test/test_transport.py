"""Actual pinned Paho API objects, mocked client/network; never connects a socket."""

import json
import queue
import ssl
from types import SimpleNamespace
import unittest
from unittest import mock

import paho.mqtt as paho_package
import paho.mqtt.client as mqtt

from helpers import GatewayCase, canonical
from robot_mqtt_gateway.mqtt_transport import MqttTransport
from robot_mqtt_gateway.protocol import Rejected


class TransportTests(GatewayCase):
    def setUp(self):
        super().setUp()
        password=self.directory/'password'
        password.write_text('offline-fixture-password\n')
        password.chmod(0o600)
        self.client=mock.Mock()
        self.client.subscribe.return_value=(mqtt.MQTT_ERR_SUCCESS,42)
        self.client.publish.return_value=SimpleNamespace(rc=mqtt.MQTT_ERR_SUCCESS)
        self.tls=ssl.create_default_context()
        self.factory=mock.Mock(return_value=self.client)
        self.api=SimpleNamespace(Client=self.factory,CallbackAPIVersion=mqtt.CallbackAPIVersion,
                                 MQTTv5=mqtt.MQTTv5,MQTT_ERR_SUCCESS=mqtt.MQTT_ERR_SUCCESS)
        with mock.patch('ssl.create_default_context',return_value=self.tls) as create:
            self.adapter=MqttTransport(self.config,mqtt=self.api)
        create.assert_called_once_with(ssl.Purpose.SERVER_AUTH,cafile=self.config.ca_file)

    def connected(self):
        self.adapter.on_connect(self.client,None,None,SimpleNamespace(is_failure=False),None)
        self.adapter.on_subscribe(self.client,None,42,[SimpleNamespace(value=1)]*2,None)
        self.assertTrue(self.adapter.ready)

    def test_pinned_paho_version_and_v2_api(self):
        self.assertEqual(paho_package.__version__,'2.1.0')
        self.factory.assert_called_once_with(callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id='hsmibot-robot',protocol=mqtt.MQTTv5,transport='tcp',reconnect_on_failure=True,manual_ack=True)

    def test_tls_certificate_hostname_and_minimum_tls12_are_mandatory(self):
        self.assertEqual(self.tls.verify_mode,ssl.CERT_REQUIRED)
        self.assertTrue(self.tls.check_hostname)
        self.assertGreaterEqual(self.tls.minimum_version,ssl.TLSVersion.TLSv1_2)
        self.client.tls_set_context.assert_called_once_with(self.tls)
        self.client.tls_insecure_set.assert_not_called()
        self.client.connect_async.assert_not_called()
        self.client.loop_start.assert_not_called()
        self.client.will_set.assert_not_called()

    def test_persistent_v5_session_and_bounded_queues_reconnect(self):
        self.adapter.start()  # Mocked network client only.
        kwargs=self.client.connect_async.call_args.kwargs
        self.assertIs(kwargs['clean_start'],False)
        self.assertEqual(kwargs['properties'].SessionExpiryInterval,86400)
        self.assertEqual(kwargs['properties'].ReceiveMaximum,16)
        self.assertEqual(kwargs['properties'].MaximumPacketSize,16384)
        self.client.reconnect_delay_set.assert_called_once_with(min_delay=1,max_delay=5)
        self.client.max_queued_messages_set.assert_called_once_with(32)
        self.client.max_inflight_messages_set.assert_called_once_with(8)
        self.adapter.close()
        self.client.loop_stop.assert_called_once()

    def test_exact_subscriptions_qos1_and_retained_delivery_detection(self):
        self.connected()
        subscriptions=self.client.subscribe.call_args.args[0]
        self.assertEqual([topic for topic,_ in subscriptions],[self.topics['COMMAND'],self.topics['RESULT_ACK']])
        for _,options in subscriptions:
            self.assertEqual(options.QoS,1)
            self.assertTrue(options.retainAsPublished)
            self.assertEqual(options.retainHandling,2)
            self.assertTrue(options.noLocal)

    def test_rejected_connack_and_suback_fail_closed(self):
        self.adapter.on_connect(self.client,None,None,SimpleNamespace(is_failure=True),None)
        self.assertFalse(self.adapter.ready)
        self.client.subscribe.assert_not_called()
        for reasons in ([SimpleNamespace(value=0)]*2,[SimpleNamespace(value=128)]*2,[]):
            self.adapter.on_subscribe(self.client,None,42,reasons,None)
            self.assertFalse(self.adapter.ready)
        self.assertTrue(self.client.disconnect.called)

    def test_incompatible_broker_qos_or_session_window_is_fail_closed(self):
        for properties in (SimpleNamespace(MaximumQoS=0),SimpleNamespace(SessionExpiryInterval=30)):
            self.adapter.on_connect(self.client,None,None,SimpleNamespace(is_failure=False),properties)
            self.assertFalse(self.adapter.ready)
        self.client.subscribe.assert_not_called()
        self.assertEqual(self.client.disconnect.call_count,2)

    def test_reconnect_resubscribes_and_stale_packet_ack_is_not_sent(self):
        self.connected()
        old=self.adapter.epoch
        self.adapter.on_disconnect(self.client,None,None,None,None)
        self.assertFalse(self.adapter.ready)
        self.connected()
        self.assertEqual(self.client.subscribe.call_count,2)
        self.adapter.ack(123,1,old)
        self.client.ack.assert_not_called()
        self.adapter.ack(124,1,self.adapter.epoch)
        self.client.ack.assert_called_once_with(124,1)

    def test_only_ack_and_result_can_be_published_qos1_nonretained(self):
        self.connected()
        for topic in (self.topics['COMMAND'],self.topics['RESULT_ACK'],'other'):
            with self.assertRaises(Rejected):self.adapter.publish(topic,'{}')
        self.adapter.publish(self.topics['STEP_RESULT'],'{}')
        self.client.publish.assert_called_once_with(self.topics['STEP_RESULT'],'{}',qos=1,retain=False)

    def test_persistent_session_delivery_before_suback_is_buffered_not_lost(self):
        self.adapter.on_connect(self.client,None,None,SimpleNamespace(is_failure=False),None)
        msg=SimpleNamespace(topic=self.topics['COMMAND'],payload=canonical(self.cmd).encode(),qos=1,retain=False,mid=99)
        self.adapter.on_message(self.client,None,msg)
        self.assertIsNone(self.adapter.pop())
        self.assertEqual(self.adapter.events.qsize(),1)
        self.client.disconnect.assert_not_called()
        self.client.ack.assert_not_called()
        self.adapter.on_subscribe(self.client,None,42,[SimpleNamespace(value=1)]*2,None)
        self.assertEqual(self.adapter.pop()[1],msg.payload)

    def test_network_callback_enqueues_and_never_automatically_pubacks(self):
        self.connected()
        msg=SimpleNamespace(topic=self.topics['COMMAND'],payload=canonical(self.cmd).encode(),qos=1,retain=False,mid=99)
        self.adapter.on_message(self.client,None,msg)
        self.client.ack.assert_not_called()
        event=self.adapter.pop()
        self.assertEqual(event[:5],(msg.topic,msg.payload,1,False,99))
        self.assertEqual(event[5],self.adapter.epoch)

    def test_bounded_event_queue_disconnects_without_ack_on_overflow(self):
        self.connected()
        msg=SimpleNamespace(topic=self.topics['COMMAND'],payload=b'{}',qos=1,retain=False,mid=99)
        for _ in range(129):self.adapter.on_message(self.client,None,msg)
        self.assertEqual(self.adapter.events.qsize(),128)
        self.assertFalse(self.adapter.ready)
        self.client.disconnect.assert_called_once()
        self.client.ack.assert_not_called()

    def test_oversized_input_is_discarded_without_application_ack(self):
        self.connected()
        msg=SimpleNamespace(topic=self.topics['COMMAND'],payload=b'x'*4097,qos=1,mid=99)
        self.adapter.on_message(self.client,None,msg)
        self.assertIsNone(self.adapter.pop())
        self.client.ack.assert_called_once_with(99,1)
        self.client.publish.assert_not_called()

    def test_offline_publish_does_not_grow_paho_queue(self):
        self.assertFalse(self.adapter.publish(self.topics['STEP_RESULT'],'{}'))
        self.client.publish.assert_not_called()
