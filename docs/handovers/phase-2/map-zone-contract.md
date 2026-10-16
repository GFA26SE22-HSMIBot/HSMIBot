# M5 map/zone extension contract

Status: Gateway IMPLEMENTED; BE/FE contract **PROPOSED**, not a confirmed endpoint
or deployment. Single robot. M4 `hsmibot.gateway.v1`, protocol_version=1 and its
original schema are unchanged. M5 adds an explicitly negotiated `map_zone_v1`
extension with payload schema_version=1, in a separate
[machine schema](../../../ros2_ws/src/robot_gateway/robot_gateway/protocol/map-zone-v1.schema.json).
[Complete examples](../../../ros2_ws/src/robot_gateway/robot_gateway/protocol/map-zone-v1.examples.json)
cover all twelve extension types. They are independent synthetic cases, not a
replay transcript. Existing M0–M4 BE/FE handovers continue to apply.

## Enablement, envelope and ownership

Robot initiates the existing authenticated WSS connection. No second socket,
credential or production URL is introduced. Both map_telemetry_enabled and
catalog_sync_enabled default false. M5 requires explicit map_id and enabled realtime.
With M5 initialized, hello.capabilities adds `map_zone_v1`; every existing hello
field retains its meaning. BE supporting only M4 may ignore the capability and
receives no extension messages. BE must opt in AFTER normal establishment/resume:

```json
{
  "protocol_version": 1,
  "message_id": "m5-ready-001",
  "type": "map.integration.ready",
  "robot_id": "hsmibot",
  "session_id": "session-001",
  "timestamp": "2026-10-16T08:00:00Z",
  "correlation_id": null,
  "stream_id": null,
  "seq": null,
  "expires_at": null,
  "payload": {
    "schema_version": 1,
    "extension": "map_zone_v1",
    "retained_snapshot_hash": null
  }
}
```

All new messages use the existing envelope with stream_id/seq=null: they do not
consume the M4 reliable-event cursor. Session and authenticated robot ID must match.
Reject unknown properties, bad direction, invalid Unicode/JSON and size/depth
violations using existing bounds. Extension errors are isolated diagnostics and do
not reinterpret M4 ACKs, resume or command states. No new physical action is added.
Malformed extension frames are discarded with a health/log code; they receive no
success ACK. Validly framed stage requests receive a correlated durable decision
when admission succeeds; schema/session failures do not claim a durable stage.

Backend owns long-term maps/catalog definitions, configuration versions and future
activation decisions. Current Agent still uses its frozen local World Model; this
milestone exports it read-only and stages proposals in Gateway state only. Neither
BE agreement nor activation is implied by commit or successful visualization.

## Message table

| Type / direction | Data / durability |
|---|---|
| map.integration.ready BE -> robot | Explicit extension opt-in; BE's durably retained snapshot hash or null |
| map.integration.ack BE -> robot | Separate ACK of map metadata/chunk/final message; correlation matches acked_message_id |
| map.metadata robot -> BE | Map geometry, origin quaternion, ROS source/load stamps, UTC observation, hashes and transfer sizes; acknowledged |
| map.snapshot.chunk robot -> BE | snapshot_hash, transfer_id, zero-based index, base64 of <=8192 zlib bytes; acknowledged |
| map.snapshot.available robot -> BE | Complete version/hash, transfer_id, compressed hash, count, activation=NONE; acknowledge only after durable complete snapshot commit |
| robot.pose robot -> BE | Latest position/yaw or explicit UNAVAILABLE; ephemeral/coalesced |
| robot.localization.status robot -> BE | Fresh map/base TF availability, reason, base frame; ephemeral, not AMCL quality/covariance |
| navigation.path robot -> BE | Planned Path, frame/stamp, sampled points, LIVE/STALE/EMPTY/UNAVAILABLE; ephemeral |
| robot.trail robot -> BE | Actual sampled verified poses, LIVE/STALE and map hash; bounded volatile history |
| world.catalog robot -> BE | Read-only original World Model JSON, catalog hash, frame/map/hash association; latest replay on each opt-in, no ACK/history guarantee |
| world.catalog.stage BE -> robot | Expiring versioned proposal with expected map snapshot and base catalog hash; persist decision locally |
| world.catalog.status robot -> BE | Correlated staged/rejected result or status; activation=BLOCKED always; BE retries identical proposal to recover lost status |

## Map representation and reliable transfer

Map identity is explicit configured `map_id`, currently operator-bound, so metadata
states identity_binding=CONFIGURED_UNVERIFIED. A matching frame does not prove the
semantic map ID. `snapshot_hash` is SHA-256 of compact ASCII-escaped sorted JSON
geometry + NUL byte + signed occupancy bytes reinterpreted as uint8. Geometry keys:
map_id, frame_id, width, height, resolution, origin(position x/y/z, normalized
orientation x/y/z/w). Timestamp changes alone do not create a new version. Catalog
`map_version` (e.g. local-fixture-v1) is a separate semantic identifier, not this hash.

`transfer_id` hashes compact canonical metadata before adding transfer_id itself.
It distinguishes immutable observations/compression from content identity: revisiting
content A after B preserves snapshot_hash A but receives a new transfer_id/packet
identity if observation metadata changed. Persisted cache/retries retain both IDs.

Cells are row-major, index=row*width+column; -1 unknown is byte 255, free=0,
occupied=100, intermediate 1..99 retained exactly. zlib wraps the complete bytes.
data_sha256 hashes uncompressed bytes; compressed_sha256 hashes the transferred
zlib blob. Occupancy values are not image luminance or PGM thresholds. Full origin
quaternion is retained; yaw rotation is supported, nonplanar rotation is explicitly
rejected for this 2D adapter. See FE conversion in frontend-map-integration.md.

The latest snapshot is durable in independent maps.sqlite3, outside Media/M4 DBs.
Only one latest version is retained; rapid unacknowledged revisions coalesce. This
is reliable recovery of the latest snapshot, **not an audit log of every map update**.
The BE must assemble each version independently and retain long-term history itself.

Order per snapshot: metadata -> chunks 0..N-1 -> available. One packet awaits ACK.
ACK uses its own extension type with payload schema_version=1 and acked_message_id;
correlation_id must equal that ID. Packet IDs and UTC timestamps remain stable across
retry/restart. Default three sends per packet per negotiation, ACK timeout inherited
from M4 (10 s). Exhaustion pauses that snapshot transfer, reports a diagnostic and
leaves M4 connected; new ready negotiation or connection can retry. Transfers are
paced at one bulk packet/second by default and only scheduled after M4 reliable
work drains; telemetry uses latest-value slots between chunk sends.

BE persists chunk/metadata receipt before packet ACK and commits original snapshot,
validated metadata/checksums and idempotent index BEFORE final available ACK. Bound
decompression by configured cell count and hard maximum 4,194,304 bytes; reject
extra/trailing streams and inconsistent sizes/hash/index counts. Never trust a
compressed size as a bound on decompressed output. Do not ACK corrupt content.
Dedup assembly by map_id/transfer_id/index, bind it to snapshot_hash, and verify
immutable metadata/content. A partial
transfer or old duplicate final packet cannot activate/replace the ROS map.

After reconnect, ready.retained_snapshot_hash equal to the cached version skips
retransmission. Otherwise replay starts at metadata with the same stable IDs. No
partial-chunk resume API or second durable cursor is invented. A lost cache/BE
partial transfer can retry from the beginning. New map hash abandons the previous
pending transfer; BE must expire incomplete assemblies and never mix their chunks.
Cached restart snapshots retain original observed_at and are not proof of an active
ROS source. Pose remains unavailable until a new map observation confirms the local
association. All shipped feature flags remain false.

## Telemetry time, frames, units and freshness

Geometry/pose/path/trail use meters and map-frame coordinates. Resolution is meters
per cell. Yaw/orientation is radians, positive counterclockwise about +Z from +X.
source_stamp/load_stamp/point source_stamp are ROS seconds, clock_domain=ROS; they
can represent simulation time. Envelope timestamp/observed_at are UTC Gateway
observation time. Do not subtract ROS seconds from UTC to calculate age.

No odom-to-map substitution. Pose needs fresh map -> configured base TF, default
base_footprint, positive source stamp, age <=2 s and future tolerance 0.1 s using
the same ROS clock. Missing/stale/wrong-frame/nonplanar TF yields UNAVAILABLE and
pose=null. AVAILABLE means transform availability only, not statistically validated
localization or navigation safety. BE/FE must also expire LIVE data after transport
loss using agreed receipt-time policy.

Pose lookup/tick is 2 Hz default, no blocking TF wait. Planned paths are not generated
by Gateway: only verified source publication yields data. Paths expire after 5 s
default, including empty paths; no publication means UNAVAILABLE, never a guessed
route. Every incoming pose frame is validated; mixed/wrong frames are rejected.
Oversized paths are rejected, accepted paths uniformly sampled preserving endpoints.
Trail is actual verified TF samples, not /plan or dead reckoning. It retains <=128
points /60 s by default, samples at >=0.5 s and >=0.05 m displacement, clears on
map hash/time rollback and starts a new segment after a localization gap. Stale
history is labeled STALE; long-term trajectory belongs to BE.

## Catalog synchronization: staging only

world.catalog preserves schema_version=1, map, zones, endpoints, endpoint_groups
with their existing field names and ID values. Optional source file must be
explicitly configured; Gateway reads it once, never rewrites it or imports Agent.
ID comparisons normalize int/string IDs like existing World Model lookups, while
raw exported data is retained. No file watching/hot activation is introduced.

Stage payload requires map_id, snapshot_hash, base_catalog_hash, config_version
(positive monotonic integer), catalog. expires_at is required, max authorization
TTL inherited 30 s; check session and expiration. Map/frame, semantic map_version
and expected hashes must match the current observed map and exported catalog.
Validate strict schema, finite coordinates, positive tolerance/speed, unique IDs,
nondegenerate simple polygon (no duplicate vertices/crossings), group references and
sequence uniqueness. Existing zone restrictions/priorities are preserved as data;
new validators apply to proposals, not to active navigation semantics.

Persist proposal and response in maps.sqlite3 atomically. Same message ID is immutable
excluding session binding; identical replay returns stored decision even after its
deadline, changed content is CATALOG_MESSAGE_ID_CONFLICT. A lower config_version or
same version/different content is rejected. Same version/same content is idempotent.
config_version is a staging revision, **not evidence of activation**. Stage result:
STAGED_NOT_ACTIVE with ACTIVATION_NOT_IMPLEMENTED, or REJECTED with controlled code;
activation=BLOCKED. No ACK claims physical application. A lost status is recovered
by resending the exact original stage request; its durable decision is returned.

Bounded defaults: four queued stage requests, four reply slots, 128 retained proposal
decisions. Overflow rejects or drops only replaceable replies; BE retries immutable
request IDs, never resets versions. No automatic proposal archival/activation API.
Activation and active storage writes remain BLOCKED pending a separately approved
integration design; BE cannot safely implement activation by changing this payload.
