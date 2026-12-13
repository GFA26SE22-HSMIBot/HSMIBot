"""FULL needs MQTT 5 delivery expiry as well as the v2 JSON envelopes."""

import time
import queue
import logging

from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.mqtt_transport import MqttTransport


class FullMqttTransport(MqttTransport):
    SUBSCRIPTIONS = ('COMMAND', 'RESULT_ACK', 'CANCEL', 'TELEOP', 'CONFIG_SYNC', 'OPERATION')

    def __init__(self, config, mqtt=None, fire_alarm=None):
        super().__init__(config, mqtt)
        self.topics = full_protocol.topics(config.topic_prefix)
        self.config_topic = self.topics['CONFIG_SYNC']
        self.config_events = queue.Queue(maxsize=8)
        self.fire_alarm = fire_alarm
        if fire_alarm is not None:
            self.topics['EMERGENCY'] = self.topics['COMMAND'].rsplit('/', 1)[0] + '/emergency/events'
            self.SUBSCRIPTIONS = self.SUBSCRIPTIONS + ('EMERGENCY',)

    def on_message(self, client, userdata, msg):
        if msg.topic == getattr(self, 'topics', {}).get('EMERGENCY'):
            try:
                with self.gate:
                    if self.connected and self.fire_alarm is not None:
                        self.fire_alarm.handle(bytes(msg.payload), qos=msg.qos, retained=msg.retain)
            except Exception:
                logging.getLogger(__name__).exception('Emergency fire event handling failed')
            finally:
                if msg.qos == 1:
                    client.ack(msg.mid, msg.qos)
            return
        if msg.topic != getattr(self, 'config_topic', None):
            return super().on_message(client, userdata, msg)
        # A notification is only a hint. HTTP recovery authenticates the persisted manual request.
        if self.connected and msg.qos == 1 and not msg.retain and len(msg.payload) <= 4096:
            try:
                self.config_events.put_nowait(bytes(msg.payload))
            except queue.Full:
                pass  # Durable Backend request retries; never stall the Mission/lease queue.
        if msg.qos == 1:
            client.ack(msg.mid, msg.qos)

    def pop_config(self):
        try:
            return self.config_events.get_nowait()
        except queue.Empty:
            return None

    def payload_limit(self, topic):
        # A WORKFLOW message carries every Robot step of a Mission; each inner COMMAND keeps the 4096-byte bound.
        return full_protocol.WORKFLOW_MAX_BYTES if topic == self.topics['COMMAND'] else super().payload_limit(topic)

    def publish(self, topic, payload):
        if topic in (self.topics['TELEOP_ACK'], self.topics['OPERATION_ACK']):
            with self.gate:
                if not self.ready:
                    return False
                info = self.client.publish(topic, payload, qos=1, retain=False)
                return info.rc == self.mqtt.MQTT_ERR_SUCCESS
        return super().publish(topic, payload)

    def delivery_permitted(self, msg):
        if msg.topic != self.topics['COMMAND']:
            return True
        # Backend MUST set this to 1 on EVERY original/repeated publication.
        # With that agreement the broker cannot replay a long queued heartbeat.
        expiry = getattr(getattr(msg, 'properties', None), 'MessageExpiryInterval', None)
        return type(expiry) is int and expiry == 1

    def delivery_event(self, msg, epoch):
        return time.monotonic(), super().delivery_event(msg, epoch)

    def pop(self):
        queued = super().pop()
        if queued is None:
            return None
        received, event = queued
        if time.monotonic() - received > 0.25:
            # Never convert a stalled local queue into fresh Backend authority.
            with self.gate:
                self.ready = False
                self.client.disconnect()
            return None
        return event
