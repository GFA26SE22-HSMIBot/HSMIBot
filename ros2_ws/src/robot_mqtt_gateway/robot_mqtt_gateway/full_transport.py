"""FULL needs MQTT 5 delivery expiry as well as unchanged v1 JSON envelopes."""

import time

from robot_mqtt_gateway.mqtt_transport import MqttTransport


class FullMqttTransport(MqttTransport):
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
