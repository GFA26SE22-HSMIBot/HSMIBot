"""Pinned Paho MQTT 5 adapter. No network activity until explicit start()."""

import queue
import ssl
import threading

from robot_mqtt_gateway.config import private_file
from robot_mqtt_gateway.protocol import Rejected, topics


class MqttTransport:
    SUBSCRIPTIONS = ('COMMAND', 'RESULT_ACK')

    def __init__(self, config, mqtt=None):
        if mqtt is None:
            import paho.mqtt.client as mqtt
        self.mqtt, self.config = mqtt, config
        self.events = queue.Queue(maxsize=128)
        self.gate = threading.RLock()
        self.ready = False
        self.connected = False
        self.epoch = 0
        self.sub_mid = None
        self.started = False
        self.client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=config.client_id, protocol=mqtt.MQTTv5, transport='tcp',
            reconnect_on_failure=True, manual_ack=True)
        context = ssl.create_default_context(ssl.Purpose.SERVER_AUTH, cafile=config.ca_file)
        context.minimum_version = ssl.TLSVersion.TLSv1_2
        context.verify_mode = ssl.CERT_REQUIRED
        context.check_hostname = True
        self.client.tls_set_context(context)
        password = private_file(config.password_file, 1024).decode('utf-8').rstrip('\n')
        if not password or '\n' in password or '\r' in password or '\x00' in password:
            raise Rejected('INVALID_PASSWORD_FILE')
        self.client.username_pw_set(config.username, password)
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)
        self.client.max_inflight_messages_set(8)
        self.client.max_queued_messages_set(32)
        self.client.on_connect = self.on_connect
        self.client.on_disconnect = self.on_disconnect
        self.client.on_subscribe = self.on_subscribe
        self.client.on_message = self.on_message
        self.topics = topics(config.topic_prefix)

    def start(self):
        from paho.mqtt.packettypes import PacketTypes
        from paho.mqtt.properties import Properties
        props = Properties(PacketTypes.CONNECT)
        props.SessionExpiryInterval = 86400
        props.ReceiveMaximum = 16
        props.MaximumPacketSize = 16384
        self.client.connect_async(self.config.broker_host, port=self.config.broker_port,
                                  keepalive=30, clean_start=False, properties=props)
        self.started = True
        self.client.loop_start()

    def on_connect(self, client, _userdata, _flags, reason, _properties):
        from paho.mqtt.subscribeoptions import SubscribeOptions
        with self.gate:
            self.ready = False
            self.connected = False
            self.epoch += 1
            self.sub_mid = None
            if reason.is_failure:
                return
            if ((_properties is not None and getattr(_properties, 'MaximumQoS', 1) < 1) or
                    (_properties is not None and getattr(_properties, 'SessionExpiryInterval', 86400) != 86400)):
                client.disconnect()
                return
            self.connected = True
            options = SubscribeOptions(qos=1, noLocal=True, retainAsPublished=True, retainHandling=2)
            rc, mid = client.subscribe([(self.topics[kind], options) for kind in self.SUBSCRIPTIONS])
            if rc == self.mqtt.MQTT_ERR_SUCCESS:
                self.sub_mid = mid
            else:
                client.disconnect()

    def on_subscribe(self, client, _userdata, mid, reasons, _properties):
        with self.gate:
            if (mid == self.sub_mid and len(reasons) == len(self.SUBSCRIPTIONS) and
                    all(reason.value == 1 for reason in reasons)):
                self.ready = True
            else:
                self.ready = False
                client.disconnect()

    def on_disconnect(self, _client, _userdata, _flags, _reason, _properties):
        with self.gate:
            self.ready = False
            self.connected = False
            self.epoch += 1
            self.sub_mid = None

    def on_message(self, client, _userdata, msg):
        with self.gate:
            epoch = self.epoch
            if not self.connected:
                client.disconnect()  # Leave unacknowledged for persistent redelivery.
                return
            try:
                if not self.delivery_permitted(msg):
                    client.ack(msg.mid, msg.qos)
                    return
                if len(msg.payload) > self.payload_limit(msg.topic):
                    client.ack(msg.mid, msg.qos)  # Invalid oversized payload; no application ACK.
                    return
                self.events.put_nowait(self.delivery_event(msg, epoch))
            except (UnicodeError, queue.Full):
                # No loss hidden behind automatic PUBACK; requires operator restart.
                self.ready = False
                client.disconnect()

    def delivery_permitted(self, msg):
        return True

    def payload_limit(self, topic):
        return 4096

    def delivery_event(self, msg, epoch):
        return (msg.topic, bytes(msg.payload), msg.qos, msg.retain, msg.mid, epoch)

    def active(self, epoch):
        with self.gate:
            return self.ready and epoch == self.epoch

    def pop(self):
        # Persistent-session deliveries may precede resubscription SUBACK. Keep
        # them queued and unacknowledged until both subscriptions are granted.
        if not self.ready:
            return None
        try:
            return self.events.get_nowait()
        except queue.Empty:
            return None

    def ack(self, mid, qos, epoch):
        with self.gate:
            if self.ready and epoch == self.epoch and qos == 1:
                self.client.ack(mid, qos)

    def publish(self, topic, payload):
        if topic not in (self.topics['COMMAND_ACK'], self.topics['STEP_RESULT']):
            raise Rejected('UNAUTHORIZED_PUBLICATION_TOPIC')
        with self.gate:
            if not self.ready:
                return False
            info = self.client.publish(topic, payload, qos=1, retain=False)
            return info.rc == self.mqtt.MQTT_ERR_SUCCESS

    def close(self):
        with self.gate:
            self.ready = False
            self.connected = False
            self.epoch += 1
        self.client.disconnect()
        if self.started:
            self.client.loop_stop()
            self.started = False
