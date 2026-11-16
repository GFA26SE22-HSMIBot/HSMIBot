# Local Face AI retired from FULL bringup

`robot-up` no longer reads `/etc/hsmibot-full/face-ai.json`, starts the local
`hsmibot-face-ai-face-ai-1` container, or waits for its readiness. A missing or
stopped local AI container does not block robot startup. `robot-status` does not
probe an unmanaged AI service.

`robot-down` retains compatibility with older managed session records: after
stopping the Robot consumers, it stops an AI container only when that exact
container ID was recorded as started by the session. This allows an existing
session to be shut down safely before removing the local service.

The local face-capture and gallery-embedding clients still call Pi loopback
port 8100 when those optional jobs are enabled. They will report AI unavailable
until a replacement workflow is implemented. This change does not make them
use the VPS or alter camera, navigation, sensor, or MQTT services.
