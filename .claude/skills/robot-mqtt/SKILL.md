---
name: robot-mqtt
description: Use for HSMIBot robot MQTT Gateway, Mosquitto/TLS connection, MQTT command admission, ROS request/result bridge, persistence or ACK/replay tasks.
---
# Robot MQTT Gateway integration

1. Trace the exact Backend MQTT v1 -> Broker -> Gateway -> ROS Agent -> StepResult path.
2. Preserve command admission, exclusivity/ownership, persistence, ACK/replay, expiry and cancellation semantics.
3. Do not change Backend-owned wire contracts without cross-repo review; other repositories remain read-only unless authorized.
4. Never print credentials or start a real broker/Gateway/ROS Agent or publish live commands without explicit approval.
5. Verify with focused offline contract tests and report precise limits of mock versus real E2E evidence.
