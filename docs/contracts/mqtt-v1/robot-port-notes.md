# C5 contract audit

The supplied Backend Markdown and JSON Schema are preserved byte-for-byte.
`snapshot.sha256` records their supplied content. Backend commit provenance was
not supplied; confirm this snapshot with the Backend owner before staging.

The JSON Schema integer type permits JSON numbers such as `1.0`; the prose
requires JSON integers without coercion. C5 validates the unchanged schema AND
rejects float/bool values for version, IDs and duration. `date-time` alone permits
non-UTC offsets; C5 additionally requires a UTC instant as specified in prose.

MQTT delivers no authenticated publisher username to the subscribing Gateway.
The contract supplies authority through verified TLS, exclusive Backend credentials
and an exact broker ACL. C5 cannot attest a running broker's ACL or active Backend
ownership from a payload. An expiring, operator-provided deployment review must
attest these conditions plus the same canonical Backend DB and isolated WAIT-only
DDS graph. Missing/expired review prevents dispatch. This review is a deployment
precondition, not a second command issuer, lease, token or protocol extension.
Backend remains responsible for command/run/step DB ownership. Gateway journals
reject conflicting ID reuse and conflicting ownership of a run/step.

The task requires ROS forwarding; the contract says no ROS/hardware command is
needed to implement WAIT. C5 uses the requested existing ROS StepRequest/StepResult
interface and isolated WAIT Agent. The Agent owns the one-second monotonic sleep;
Gateway additionally rejects premature success. No MQTT fields change. ROS string
correlation IDs are private bridge identifiers; all MQTT IDs remain JSON integers.

Referenced files `mqtt-transport.md`, `flyway-v34-c41.md`, `../deploy/mqtt/*` and
`../.env.example` are not in the supplied snapshot. Backend provisioning, actual
broker ACL acceptance and controlled live E2E remain external prerequisites.

Implementation plan: independent `robot_mqtt_gateway` package; strict schema and
TLS config; synchronous durable SQLite execution/result journal with one instance
lock; bounded MQTT event handoff to ROS executor; one-shot WAIT dispatch; immutable
result retry until application RESULT_ACK; no execution replay after restart.
FULL/MINIMAL operations remain fail-closed. Docker/ROS/Gateway/Broker/hardware
must not be started during implementation or verification.
