"""FULL needs MQTT 5 delivery expiry as well as the v2 JSON envelopes."""

import time
import queue

from robot_mqtt_gateway import full_protocol
from robot_mqtt_gateway.mqtt_transport import MqttTransport


class FullMqttTransport(MqttTransport):
    SUBSCRIPTIONS = ('COMMAND', 'RESULT_ACK', 'CANCEL', 'CONFIG_SYNC', 'TELEOP')

    def __init__(self, config, mqtt=None):
        super().__init__(config, mqtt)
        self.topics = full_protocol.topics(config.topic_prefix)
        self.config_topic = self.topics['CONFIG_SYNC']
        self.teleop_topic = self.topics.get('TELEOP')
        self.config_events = queue.Queue(maxsize=8)
        self.teleop_events = queue.Queue(maxsize=16)

    def on_message(self, client, userdata, msg):
        if msg.topic == getattr(self, 'teleop_topic', None):
            if self.connected and len(msg.payload) <= 4096:
                try:
                    val = full_protocol.decode(msg.payload)
                    lx, az = full_protocol.validate_teleop(val)
                    try:
                        self.teleop_events.put_nowait((lx, az, time.monotonic()))
                    except queue.Full:
                        pass
                except Exception:
                    pass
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

    def pop_teleop(self):
        try:
            return self.teleop_events.get_nowait()
        except queue.Empty:
            return None

    def payload_limit(self, topic):
        # A WORKFLOW message carries every Robot step of a Mission; each inner COMMAND keeps the 4096-byte bound.
        return full_protocol.WORKFLOW_MAX_BYTES if topic == self.topics['COMMAND'] else super().payload_limit(topic)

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
