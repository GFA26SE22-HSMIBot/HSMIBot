# Manual configuration sync — offline MVP

Implementation date: 2026-10-30. Branch `feat/manual-config-sync` in each repository. This feature is manual only. SAVE persists Map metadata/Zone/Endpoint changes and advances `desiredVersion` when semantic data changes. Reads, no-op saves and Sync Now do not advance the data version. Endpoint groups and Face synchronization are outside this snapshot.

Sync Now creates a durable UUID request with one immutable JSON snapshot. An existing pending request is returned on repeated clicks. After a terminal result, another click creates a new request ID even when the data version is unchanged. Later edits cannot change the pending snapshot. A request can therefore finish with appliedVersion below the current desiredVersion; the UI shows that another manual sync is needed.

## Runtime and safety

BE takes House → Robot locks for request/claim/ACK and Mission admission. Claim returns DEFERRED while a Mission is RUNNING, PAUSED, CANCEL_REQUESTED or RECONCILING. QUEUED Missions have not started and do not prevent applying configuration. SYNCING is a durable fence preventing Robot Mission starts until an authenticated terminal ACK or DEFERRED response. Map lifecycle deactivation/detach is also rejected while SYNCING. There is no unsafe timeout that silently drops this fence. Restart/reconnect recovers the existing manual request.

A navigation Mission must start against the current applied map/version. BE freezes its applied snapshot into `Mission.executionSnapshot.robotConfiguration`; MOVE_TO_POINT continues resolving endpointKey to coordinates on BE, using that frozen snapshot. Later CRUD cannot change the targets of that Mission. WAIT/backend actions retain their existing behavior; only the short actual-apply fence blocks new Robot steps.

The existing FULL Gateway owns the sync worker; no new service or motion channel exists. HTTPS runs on a daemon worker, outside the 50 ms lease loop. Dispatch and activation share a lock. Robot also checks its actual local idle state before swapping. The lease loop compares the admitted World Model pointer rather than performing disk hashes or network work.

The parser validates schema, identity, exact snapshot SHA-256, map-file checksums, resolution/origin/dimensions/frame, finite waypoint coordinates, FREE occupancy for enabled waypoints, polygon bounds/self-intersections and convex wall-following geometry. Yaw is normalized in radians. The pinned local `active-map.json` and official map `map_classroom_3_20261023` must match. File hashes are computed from actual immutable map import bytes. Map display names are not identities.

Activation constructs the existing **WorldModelStore** and **ZoneManager**, then commits SQLite active snapshot, previous snapshot and ACK outbox atomically. FULL navigation admission uses this actual store to verify BE-resolved target poses; deleted/disabled endpoints disappear. ZoneManager consumes synchronized polygons to resolve the target's semantic zone. Zones are metadata here: no new Nav2 keepout mask, speed-zone enforcement or wall-following behavior is claimed.

Only after the store is active and persistence commits does Robot send APPLIED. Restart validates and reloads its previously applied local store, then retries persisted ACKs; this is not adoption of newer BE data. Duplicate notifications/requests do not reapply a processed request. Timeouts, invalid data, wrong map or storage failures preserve the previous valid store and report an explicit failure. If a local consumer is lost, an authenticated failure may report appliedVersion=null; BE must then stop claiming the old version is applied. Unknown higher/lower non-null versions and conflicting terminal ACKs are rejected.

Sync never publishes a goal, replaces map files, writes START, grants localization confirmation, cancels an active Mission or changes existing lease/watchdog/cancellation authority. Missing configuration blocks navigation, while unrelated non-navigation actions remain available. An applied configuration does not establish physical START correctness, AMCL readiness, Nav2 availability or permission to move.

## API contract

All IDs are positive database IDs. Snapshot schemaVersion is **1**, separate from Mission MQTT schemaVersion **2**. Coordinates use map-frame meters and radians. JSON is bounded to 2 MiB; Robot accepts at most 1,000 endpoints/zones each and 256 vertices per polygon. HTTPS uses a 5 s socket timeout and checks a 20 s read budget between bounded chunks. The three repositories contain byte-identical [contract examples](contracts/config-sync-v1/README.md): [request](contracts/config-sync-v1/request.json), [notification](contracts/config-sync-v1/notification.json), [snapshot](contracts/config-sync-v1/snapshot.json), [ACK](contracts/config-sync-v1/ack.json), [status](contracts/config-sync-v1/status.json). These are synthetic test data, never measured START coordinates.

| Method | Path | Authorization / result |
| --- | --- | --- |
| GET | `/api/houses/{houseId}/robots/{robotId}/configuration/status` | Bearer; ACTIVE OWNER/MEMBER; actual desired/applied/map/last sync/error |
| POST | `/api/houses/{houseId}/robots/{robotId}/configuration/sync` | Bearer; ACTIVE OWNER only; 202 persisted request, never optimistic APPLIED |
| GET | `/api/gateway/robots/{robotId}/configuration-sync/pending` | Gateway key; data:null or an existing manual request |
| POST | `…/requests/{requestId}/claim` | Gateway key; optional `{}` body; SYNCING/DEFERRED descriptor |
| GET | `…/requests/{requestId}/snapshot` | Gateway key; raw frozen JSON, no-store, exact SHA-256 bytes |
| POST | `…/requests/{requestId}/ack` | Gateway key; validated identity/version/hash/result; idempotent receipt |

Gateway routes require `X-Robot-Gateway-Key`, matching BE `ROBOT_GATEWAY_SHARED_SECRET`, and the configured `MQTT_ROBOT_DATABASE_ID`. Human JWTs do not replace this key. ADMIN has no House permission bypass. Deployment must serve these routes through HTTPS; Robot refuses HTTP, untrusted certificates and redirects. URLs and private CA are configurable. No gateway key appears in MQTT or snapshot data.

Example minimal MQTT notification:

```json
{"schemaVersion":1,"type":"CONFIG_SYNC_REQUEST","robotId":9,"requestId":"00000000-0000-4000-8000-000000000081","configVersion":8,"snapshotSha256":"<64 lowercase hex characters>"}
```

`<topicPrefix>/config-sync/requests` is QoS 1, non-retained, expiry 30 s. Only the Backend principal may write; the existing FULL robot principal may read. The telemetry principal has no grant. No full map/snapshot travels over MQTT. BE retries only durable explicit pending requests (at least 5 s between notifications), not arbitrary changed configurations. The robot checks pending once on startup/reconnect, and retries work only while that manual request/outbox exists.

Status fields: `robotId`, `mapId`, `mapName`, `desiredVersion`, nullable `appliedVersion`, `status`, latest `requestId`, nullable `pendingRequestId`, `requestStatus`, `lastSyncAt`, `lastSyncError`, `robotOnline`. Status may be PENDING_SYNC, ROBOT_OFFLINE, DEFERRED, SYNCING, APPLIED, SYNC_FAILED or MAP_MISMATCH. APPLIED requires a valid ACK and desired/applied map/version equality. lastSyncAt records the most recent successful ACK, even after a later failure. `requestStatus` is the terminal/pending result of the latest manual request, independently of later edits.

Web uses the existing Slam Studio CRUD and real House robot status. Only actual Backend maps mount the panel; sample maps do not. Save refreshes GET status only. Only OWNER sees Sync Now. The request stays pending/offline until ACK. Polling tracks an existing manual request, stops on terminal/unmount/House change, aborts HTTP on close, and stops with a visible message after two minutes or an HTTP error. “Làm mới” checks the durable result again; it does not create a request.

## Deployment preparation — do not execute during offline work

BE adds V48 `manual_robot_configuration_sync`: map version, Robot applied fields and durable request table (38 active entity tables). Old migrations remain byte unchanged. Back up and review the target history before applying V48 through a controlled migration. If `FLYWAY_ENABLED=false`, deploying the new BE image alone will not install the required schema. Do not enable schema auto-update as a shortcut. Existing robots initially have appliedVersion=null; navigation requires manual sync before use.

Robot configuration uses the existing FULL persistent `$JOURNAL_DIR:/var/lib/hsmibot-mqtt` mount. SQLite state lives under `configuration/state.sqlite3`, mode 600, private directory 700, owned by UID 10001. It holds active/previous snapshots and retryable receipts. Keep this volume when recreating containers. Do not copy/delete it while processes use it. Disk evidence is retained when startup validation fails; repair the provisioned map/storage rather than bypassing the guard.

Copy Robot `ops/bringup/config-sync.env.example` outside Git to `$FULL_DIR/config-sync.env` (mode 600). Configure:

```dotenv
HSMIBOT_BACKEND_URL=https://backend.example.test
HSMIBOT_CONFIG_ROBOT_ID=9
HSMIBOT_ROBOT_GATEWAY_KEY_FILE=/run/mqtt/gateway-key
# HSMIBOT_BACKEND_CA_FILE=/run/mqtt/backend-ca.pem
```

Provision `$FULL_DIR/gateway-key` with the same private value as BE `ROBOT_GATEWAY_SHARED_SECRET`, owner 10001:10001 and mode 600. The container script mounts it read-only. Alternatively a private env file may supply `HSMIBOT_ROBOT_GATEWAY_KEY`. An optional `$FULL_DIR/backend-ca.pem` is mounted read-only; public certificates use system trust. Missing Backend URL leaves sync idle; invalid settings are logged without the credential. Existing effects/media configuration remains independent.

Update broker ACL using BE `deploy/mqtt/acl.example` / Robot `ops/mqtt/broker/acl`, matching `deployment.sha256` and preflight contract. These are source templates only; no live broker was changed. FULL now requires four successful subscription grants; WAIT-only transport remains unchanged.

For future acceptance, with motor power disabled:

1. Back up DB, review/apply V48 and deploy BE. Check generated OpenAPI JSON/YAML and UI.
2. Deploy the narrow MQTT ACL changes, confirm only one Backend principal, and restart/reconnect the relevant clients.
3. Provision HTTPS URL/key/CA, persistent state and exact official local map files. Start the Pi using existing FULL bringup without enabling motor power.
4. Read FULL logs: config_version/config_sync_error. With no manual request, confirm no configuration download or goal publication. Existing unconfigured START/localization must still block navigation.
5. Open the real House map in Web. Edit a valid free-cell waypoint and SAVE. Confirm desiredVersion advances, appliedVersion/Robot store stays unchanged and no config-sync notification is emitted.
6. Click Sync Now. Record request UUID; confirm the small notification, authenticated claim/download and matching exact snapshot hash.
7. Confirm active WorldModelStore contains the updated endpoint, persistence committed, ACK is recorded and Web shows the actual version/result. Sync alone must not dispatch any goal.
8. Repeat create/edit/delete Zone and Endpoint; verify deleted/disabled endpoints no longer admit targets. Do not claim Nav2 zone enforcement.
9. During an existing authorized Mission, request sync and verify DEFERRED; the Mission must retain its frozen targets and complete without cancellation before apply.
10. Repeat while Robot offline: request survives; reconnect recovers only that request. Test duplicate notification/ACK and restart with an undelivered ACK.
11. Test wrong map, invalid geometry, interrupted HTTPS and a controlled storage failure; verify explicit failure and LKG preservation. Repair the cause and issue a new manual request.
12. Confirm physical START file unchanged and localization/session/watchdog/cancellation guards retained. Physical measurement, AMCL confirmation and navigation acceptance are separate hardware work.

No VPS/Storage/PostgreSQL migration, live broker, Pi, ROS graph, motor power or physical localization acceptance was performed in this task. See `manual-config-sync-report.md` for exact automated results and baseline limits.
