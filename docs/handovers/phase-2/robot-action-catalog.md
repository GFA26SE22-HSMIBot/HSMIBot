# Frozen Robot Agent action and parameter catalog — Web App v1

Source authority: merge `5813f4e`, tree `bd88573d61a58f51b5a6450aa5627cb7890780cf`.
The Agent subtree is identical to finalized Phase 1/WonderEcho commit `ae06747`.
This is documentation of existing behavior, not new validation or execution code.
Robot payloads below are CONFIRMED source contracts; BE routing/APIs remain
PROPOSED until independently accepted. Exactly one robot executes one active step.

Read [integration handover](integration-handover.md) first. The
[20 complete request examples](examples/robot-actions.json) cover all 11 routable
type/action pairs and supported input/media/vision variants. They are independent
shape examples, not an executable workflow or authorization to operate hardware.
Two additional examples demonstrate Gateway rejection of Backend-owned NOTIFY.
Only each case's `step_request` is the existing ROS payload; file/case metadata
is documentation-only and must not be sent as new Robot Agent fields. WSS wraps
that payload using the existing M4 envelope; examples do not invent a new API.

## Envelopes, context and lifecycle

The unchanged ROS interfaces use `std_msgs/msg/String` containing JSON:

| Topic | Existing fields / meaning |
|---|---|
| `/robot_agent/step_request` | `workflow_id`, `step_id`, `type`, `action`, `params` |
| `/robot_agent/step_result` | `workflow_id`, `step_id`, `status`, `output`, `error` |
| `/robot_agent/cancel_request` | Nonempty string `workflow_id`, `step_id` matching the active step |
| `/robot_agent/cancel_result` | `workflow_id`, `step_id`, boolean `success`, string `message`, object `data`; malformed requests can have null IDs |
| `/robot_agent/current_zone` | `map_id`, nullable `zone_id`/`zone_name`, `x`, `y`; no source timestamp or yaw |

StepRequest requires nonblank string `step_id`, `type`, `action`; `params` is an
object, default `{}` on direct ROS input. Agent strips these strings. Direct ROS
may omit `workflow_id`, which defaults to `default`; Web App/Gateway requests must
always supply explicit execution-unique workflow/step IDs and `params`.
Gateway's [existing stepRequest schema](../../../ros2_ws/src/robot_gateway/robot_gateway/protocol/realtime-v1.schema.json)
adds transport input limits and forbids unknown envelope fields; it deliberately
does not validate each action's `params`. Backend must do business validation.

Registry lookup normalizes type to uppercase. NAVIGATE, SENSE_AND_DETECT and
CONDITION normalize action; EXECUTE_ACTION/COMMUNICATE expect exact action names.
Gateway requires canonical allowlisted names: send uppercase names everywhere.
Extra action parameters are explicitly rejected by ANALYZE_VISION, COMMUNICATE
and legacy NOTIFY. Other handlers do not universally reject unrelated keys;
that is not a promise those keys have meaning. Send only fields listed here.
Unless otherwise stated, a numeric parameter excludes booleans.

`output` is an object; `error` is null on success or a string on failure/cancel.
The enum declares PENDING/RUNNING/SUCCEEDED/FAILED/CANCELED, but normal Agent
completion emits terminal results, not a progress/acceptance event stream.
Validation/adapter exceptions generally produce FAILED with empty output; runtime
navigation failures may retain partial progress. Malformed requests can produce
FAILED with null workflow/step IDs. Preserve the original result privately in BE.

Busy requests and already-completed `(workflow_id, step_id)` pairs are rejected.
Completed IDs and workflow context live in Agent RAM, including failed/canceled
attempts; they are not durable workflow state. Dispatcher records robot results
in `context.results`; actions do not populate arbitrary BE variables into
`context.data`. The Backend Workflow Executor owns sequencing, persistent state,
branch decisions and notifications. Agent restart/context loss must not trigger
automatic replay. Gateway ACK and ROS publish success are not execution success.

| Step family | Cancellation / timeout |
|---|---|
| NAVIGATE | Calls existing Nav2 cancellation; await terminal StepResult. Optional requested timeout and adapter result waits described below |
| COMMUNICATE | TEXT/VOICE prepared or waiting reception can be canceled; terminal result becomes CANCELED |
| CONDITION, SENSE_AND_DETECT, EXECUTE_ACTION, NOTIFY | Agent rejects cancel as unsupported; closing UI/disconnecting WSS does not stop execution |

No generic workflow `timeout`, priority, retry or cancellation token parameter is
added. Gateway command expiry limits dispatch authorization, not execution time.

Sources: [models](../../../ros2_ws/src/robot_agent/robot_agent/models.py),
[AgentNode](../../../ros2_ws/src/robot_agent/robot_agent/agent_node.py),
[dispatcher](../../../ros2_ws/src/robot_agent/robot_agent/dispatcher.py),
[registry](../../../ros2_ws/src/robot_agent/robot_agent/registry.py).

## NAVIGATE — shared rules

Source: [navigate.py](../../../ros2_ws/src/robot_agent/robot_agent/steps/navigate.py),
[Nav2 adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/nav2_navigation.py).

All four actions accept optional `timeout_seconds`: integer > 0, no explicit
handler upper bound; and `max_speed`: finite number `0 < value <= 0.20` m/s.
With a zone speed limit, effective speed is the minimum applicable limit including
the 0.20 m/s ceiling. If neither request nor zone provides a speed, the adapter's
existing configuration applies; no new speed setting is sent.

Installed Agent uses its packaged World Model JSON. Entity IDs accept integer or
nonblank string, excluding bool, with int/string lookup normalization. Legacy
injected YAML resolvers accept string IDs; they are not the installed runtime's
authoritative store. Unknown IDs, invalid models or forbidden target zones fail.
Restricted/`allowed_robot=false` checks apply to resolved target/patrol zones;
they are not continuous route, occupancy or house-boundary enforcement. Targets
outside known zones are not automatically denied. Explicit other frames bypass
map-frame zone lookup. See [navigation limitations](navigation-map-limitations.md).

Navigation requires a separately approved live Nav2 server `/navigate_to_pose`,
valid map/localization/TF and safe robot bring-up. `/speed_limit` is the existing
`nav2_msgs/msg/SpeedLimit` topic. These prerequisites are not started by Gateway.
Adapter defaults: 10 s server/send wait, 300 s result wait per goal, 5 s cancel
response wait. Requested timeout replaces the result wait; server/send/cancel
waits mean it is not a hard wall-clock deadline. Patrols pass remaining requested
overall time to each goal; without a request timeout there is no whole-patrol cap.
Timeout may request cancellation but reports FAILED, not fabricated CANCELED;
unconfirmed active goals can continue and prevent another goal from starting.

Navigation `output.navigation` is adapter diagnostic data, not a second contract:
it can include `backend`, `action_name`, `elapsed_sec`, numeric Nav2 `status`,
feedback `distance_remaining`/`number_of_recoveries`/`navigation_time_sec`, speed
and cancellation/timeout evidence. Fields depend on how far execution progressed.

### MOVE_TO_POINT

| Parameter | Required / constraints |
|---|---|
| `endpoint_id` | Alternative to coordinate form; existing World Model entity ID |
| `x`, `y`, `yaw` | All required if endpoint_id is absent; finite numbers, metres/metres/radians |
| `frame_id` | Coordinate form only; nonblank string, default `map` |
| `timeout_seconds`, `max_speed` | Optional shared navigation parameters |

When `endpoint_id` is present, its stored position/orientation/map frame take
precedence; supplied coordinates/frame are ignored, not mutually-exclusive-field
errors. Output: `action`, `target:{x,y,yaw,frame_id}` with `endpoint_id`/`zone_id`
when resolved, `navigation`, optional `message`, `timeout_seconds`,
`requested_max_speed`, `zone_speed_limit`, `max_speed`. No action-level position
range or yaw normalization is imposed. Nav2 absence/rejection/failure, forbidden
zone, timeout or cancellation produce the corresponding failure/canceled result.

### DOCK

Required `dock_endpoint_id`; optional shared navigation parameters. Resolves and
navigates to the stored endpoint. It does not verify endpoint type is DOCK and
does not implement charging, electrical contact, docking hardware or a separate
docking action server. Output has the MOVE_TO_POINT shape with `action:"DOCK"`
and `target.dock_endpoint_id` instead of `endpoint_id`; failures/cancel/prerequisites
are shared with navigation. Endpoint tolerance is catalog data, not a per-request
goal-checker override.

### PATROL_ZONE

Required `zone_id`; optional `path_pattern` (nonblank string, normalized,
`ZIGZAG` default or `WALL_FOLLOWING`), `coverage_required` (finite number 0..100,
default 100), and shared navigation parameters. Generates geometric waypoints
from the semantic polygon and visits them sequentially. Internal spacing 0.75 m
and boundary margin 0.30 m are constants, **not request parameters**.
Coverage 0 selects no waypoints and can succeed without movement. Coverage limits
the generated path; it does not measure explored/cleaned area or
prove collision-free coverage. WALL_FOLLOWING is polygon geometry, not live
LiDAR wall tracking. Degenerate/small/unsupported geometry or empty paths can fail.

Output: `action`, `zone_id`, `path_pattern`, `frame_id`, `waypoint_count`,
`full_waypoint_count`, `completed_waypoints`, `coverage_required`,
`boundary_margin_m`; ZIGZAG adds `spacing_m`. Speed/timeout fields are as above.
Failure/cancel can add zero-based `failed_waypoint_index` and `navigation` evidence;
success adds `message`. Progress is terminal output, not a streaming progress API.

### PATROL_ENDPOINT_GROUP

Required `endpoint_group_id`; optional shared navigation parameters. Requires
World Model and a nonempty group with `group_type=PATROL`; members execute in
`sequence_no` order. All targets resolve before movement. Required-member policy
failure rejects the step; optional forbidden members are skipped. During execution,
required navigation failure fails the step, optional failure is retained and
execution continues; cancellation terminates the patrol. No request parameter
changes member order, required flags, group contents or endpoint tolerance.

Output: `action`, `endpoint_group_id`, `group_name`, `member_count`,
`completed_endpoints`, `optional_failure_count`, `member_results`, optional
`timeout_seconds`, `requested_max_speed`, `failed_endpoint_id`, `message`.
Each member result includes `endpoint_id`, `sequence_no`, `required`, `status`,
optional `zone_id`, `navigation`, `max_speed`, `error`. Member statuses are
SUCCEEDED/CANCELED/FAILED/OPTIONAL_SKIPPED/OPTIONAL_FAILED. A SUCCEEDED step can
have optional failures; inspect them rather than treating all members as visited.

## SENSE_AND_DETECT / READ_ENVIRONMENT

Source: [sense_and_detect.py](../../../ros2_ws/src/robot_agent/robot_agent/steps/sense_and_detect.py),
[serial adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/serial_environment.py).

| Parameter | Required / constraints |
|---|---|
| `sensors` | Nonempty array of strings; trim/uppercase to SMOKE, TEMPERATURE, HUMIDITY, AIR_QUALITY; duplicates rejected |
| `duration_seconds` | Optional integer > 0; absent means one sample |
| `sample_interval_ms` | Optional integer > 0, default 500 |

Sample count is `max(1, floor(duration_seconds*1000/sample_interval_ms)+1)` when
duration is supplied. Sequential serial I/O adds latency; duration is not a hard
deadline. There is no action-level duration/sample-count upper bound. BE must
apply operational limits. Prerequisites: Arduino telemetry/firmware, configured
serial device (default `/dev/arduino`, 115200 baud) and pyserial; neither is
created by this action. Adapter serial timeout defaults to 2 s with bounded
line-reading attempts and startup delay. Malformed/unavailable telemetry fails.

Output always includes `action`, normalized `sensors`, `sample_count`,
`sample_interval_ms`, `air_quality_raw`, `arduino_uptime_ms`; supplied duration is
echoed. Requested SMOKE adds maximum `smoke` raw MQ2; requested TEMPERATURE adds
maximum non-null `temperature` Celsius; non-null humidity samples add maximum
`humidity` percent even if HUMIDITY was not requested. Missing requested DHT22
temperature/humidity fails. Air quality is maximum raw MQ135, not calibrated ppm.
No thresholds, fire decision, notification or cancel support are added here.

## SENSE_AND_DETECT / ANALYZE_VISION

Required `mode`; only optional fields are `timeout_seconds`, `max_age_seconds`,
`min_confidence`. Unknown fields fail. All modes use finite numeric
`0.01 <= timeout_seconds <= 30` (default 5) and
`0.01 <= max_age_seconds <= 5`; age defaults differ below. No cancel support.

| Mode | Age default / additional parameters | Required independent source |
|---|---|---|
| PERSON_DETECTION | 1 s; min_confidence finite 0..1, default 0.35 | `/robot_agent/vision/person_detections`, model `yolo26n_ncnn` |
| FACE_DETECTION | 1 s; same confidence filter | `/robot_agent/vision/face_detections`, model `scrfd_500m` |
| FACE_RECOGNITION | 3 s; supplying min_confidence is rejected | `/robot_agent/vision/face_recognition`, model `w600k_mbf` |
| MOTION | 2 s; supplying min_confidence is rejected | `/robot_agent/vision/motion_detections`, model `frame_diff_v1` |

Sources are `std_msgs/msg/String` worker results. Agent consumes a fresh validated
observation; it does not start a worker/camera or guarantee a frame captured after
the step began. Missing/malformed/stale results, worker failure, shutdown or
timeout fail rather than returning stale identities/detections. Receive freshness
checks local receipt age and publisher time, with limited future-clock tolerance.
Workers need separately provisioned dependencies/models and existing RGB frames.

PERSON/FACE output: `action`, `mode`, filtered `person_count` or `face_count`,
`detections`, `image_width`, `image_height`, `model`, `source_topic`,
`published_at_unix_ms`, `inference_ms`, `pipeline_ms`. Detection fields:
`class_id`, `class`, `confidence`, pixel `bbox:[x,y,width,height]`; FACE also has
five pixel `[x,y]` landmarks. Camera stamp accepted by the adapter is not copied
into this action output. Empty detections can be successful observations.

Recognition output: `action`, `mode`, `model`, image dimensions, `face_count`,
nullable `face_bbox`, `face_confidence`, `recognition_status` (KNOWN/UNKNOWN/
UNVERIFIED), nullable `person_id`, `candidate_person_id`, `max_cosine`,
`mean_cosine`, `reason`, `experimental_decisions`, `liveness_verified:false`,
`inference_ms`, `detection_ms`, `embedding_ms`, `pipeline_ms`,
`published_at_unix_ms`, `source_topic`, plus `unknown_person_detected` only true
for UNKNOWN with experimental decisions enabled. Raw worker `status` is removed.
Default worker identity decisions remain UNVERIFIED; cosine is not an identity
probability. This is not production biometric authentication or liveness detection.

Multi-frame best shot (2026-10-31). When the worker reports `quality_gate:true`
(recognition server default; `--no-quality-gate` restores the old gate), each single
face gets a quality score from size, sharpness (Laplacian variance on a 112x112 crop),
brightness/contrast and roll/yaw from the five landmarks; occlusion is NOT_ASSESSED.
A face failing a threshold is not embedded (`reason:INSUFFICIENT_QUALITY`) and breaks
the temporal streak. FACE_RECOGNITION then collects results for
`HSMIBOT_FACE_BEST_SHOT_WINDOW_SECONDS` (default 3, never past `timeout_seconds`) or
`HSMIBOT_FACE_BEST_SHOT_MAX_FRAMES` (default 10) and picks the highest-scoring accepted
frame, not the latest. KNOWN/UNKNOWN is kept only if every accepted frame matched the
same way on its own and the worker confirmed it; otherwise UNVERIFIED
(`IDENTITY_INCONSISTENT` when frames disagree). Extra output: `quality_status`
(OK/INSUFFICIENT_QUALITY/NO_FACE/MULTIPLE_FACES/NOT_ASSESSED), `best_shot` (frame
sequence, camera stamp, bbox, quality), `frames` counts and `selection`. No image is
kept or published. The MQTT v2 wire output is unchanged: INSUFFICIENT_QUALITY travels
as UNVERIFIED. A worker without the gate keeps the single-result behavior.

Person evidence (FACE-04, 2026-10-31). Identity now belongs to the Backend; Robot
FACE_RECOGNITION above stays as an opt-in rollback path (`--recognition-fps 0` default)
and is never started by the new flow. PERSON_DETECTION accepts an optional
`on_detect` (`capture_mode` BEST_SHOT, `duration_seconds` 1..10, `max_images` 1..3,
`media_ids` reserved by the Backend): the step waits up to `timeout_seconds` for a
person (YOLO26n), then captures in the same step, ranks frames by SCRFD face quality
(usable face > any face > person only, ≥0.5 s apart), uploads the selected full frames
over HTTPS and returns `evidence` references. No person: `evidence:null`, nothing
uploaded. See [PERSON-EVIDENCE](../../../ops/mqtt/PERSON-EVIDENCE.md).

MOTION output: `action`, `mode`, `model`, image dimensions, `analysis_ready`,
`motion_detected` (null during warm-up), `motion_score`, `reason`,
`camera_motion_sensitive:true`, latency fields, publication time and source topic.
Camera movement can produce motion; no person attribution or obstacle avoidance
is established. See [recognition adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/face_recognition_result.py),
[detection adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/vision_result.py)
and [motion adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/motion_result.py).

## CONDITION

Source: [condition.py](../../../ros2_ws/src/robot_agent/robot_agent/steps/condition.py).
Pure Agent context operations; no hardware prerequisite and no cancel support.

| Action | Parameters | Output / failures |
|---|---|---|
| CHECK_IF | Required nonblank strings left_operand, operator, on_true, on_false; required right_operand string/finite number/bool/array | `{action,condition_met,next_step_id}`; invalid operand/operator/reference or missing prior result fails |
| WAIT | Required duration_seconds integer > 0; optional reason exactly CAMERA_STABILIZATION, USER_INSPECTION or DELAY (default) | `{action,duration_seconds,reason}` after blocking sleep; no action-level upper bound or generic timeout |

CHECK_IF operators normalize to EQ/NE/GT/GTE/LT/LTE/IN/NOT_IN. Ordered comparisons
require finite nonboolean numbers; equality distinguishes bool from number while
allowing numeric int/float equality. IN/NOT_IN require array/string RHS; string
membership requires a string LHS. Standalone null/object RHS is rejected.
`left_operand` resolves `steps.<step_id>.output.<nested.field>`, or exact
`context.data` keys via `data.<key>`/unprefixed key; no expression evaluation.
Direct dispatch provides no API to inject context.data. Prior results must exist
in the same live Agent workflow context. `next_step_id` is a branch suggestion;
Agent does not validate that branch exists or dispatch it. Backend decides next work.

## COMMUNICATE / RECEIVE_COMMAND

Source: [communicate.py](../../../ros2_ws/src/robot_agent/robot_agent/steps/communicate.py),
[TEXT adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/text_command.py),
[VOICE adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/voice_command.py).

Required `input_type` exactly TEXT/VOICE. Optional `timeout_seconds` number
`0 < value <= 300`, default 30; optional `source_type` MEMBER/STRANGER (or null).
Unknown parameters fail. VOICE rejects any non-null source_type: it cannot verify
speaker identity. Missing backend, no matching fresh input, I/O failure or timeout
fails; supported cancellation returns CANCELED, not FAILED.

TEXT listens only while receive is waiting on `/robot_agent/text_command`
(`std_msgs/msg/String` JSON). Input requires nonblank `command_id`, nonblank `text`
of at most 2048 characters and source_type MEMBER/STRANGER; optional source_id is
string/null. Malformed/unsolicited/mismatched inputs are ignored. Output:
`action`, `command_id`, `text`, `source_type`, `source_id`, `input_type:"TEXT"`,
`topic`. Source labels are incoming claims, not cryptographic identity validation.
The current Gateway does not bridge this text-input topic; BE must not invent a
WSS message for it. Agree a separate integration if Web App text input is needed.

VOICE polls WonderEcho I2C for idle ID 0 before accepting a fresh nonzero ID.
Output: `action`, string `command_id`, integer `raw_command_id`,
`input_type:"VOICE"`, `device:"WonderEcho"`, `identity_verified:false`, optional
`text` for known phrases. Only ID 1 -> `forward` is mapped in source; it is returned
as input, not automatically dispatched as movement. Other valid IDs can be returned
without text. This is firmware command recognition, not arbitrary speech-to-text.

## EXECUTE_ACTION / CAPTURE_MEDIA

Source: [execute_action.py](../../../ros2_ws/src/robot_agent/robot_agent/steps/execute_action.py),
[camera adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/ros_camera.py).
Required `mode` exactly SNAPSHOT/VIDEO/STREAM. Optional `storage_required` must be
bool. Supplying `resolution` always fails. Supplying `duration_seconds` outside
VIDEO fails. No request changes topic, codec, FPS, directory, stream host or port.
No cancel support. Requires existing `/aurora/rgb/image_raw`
(`sensor_msgs/msg/Image`), OpenCV/cv_bridge and an available camera producer.

| Mode | Parameters / behavior | Successful output after action/mode |
|---|---|---|
| SNAPSHOT | storage_required absent/true; false unsupported. Wait for fresh frame (adapter default 5 s), write JPEG | file_path, media_id, width, height, size_bytes, encoding=jpeg, topic |
| VIDEO | Required finite duration_seconds `0 < value <= 60`; storage_required absent/true. Writes and verifies decodable MP4 | file_path, media_id, width, height, size_bytes, encoding=mp4v, container=mp4, topic, frames, fps, duration_seconds, requested_duration_seconds |
| STREAM | storage_required absent/false; true rejected. Fresh frame before opening existing tailnet MJPEG listener | stream_url, protocol=MJPEG, topic, width, height; no file_path or media_id |

Default media directory is `/home/ubuntu/ros2_ws/media` inside Docker, configurable
only by existing HSMIBOT_MEDIA_DIR environment. VIDEO's default 15 FPS and 3 s
fresh-frame wait are adapter settings, not request fields. Returned duration is
encoded duration, which can differ from request. Missing frames, conversion/write/
codec/decoding/length verification failure produce FAILED, with partial file cleanup.

STREAM requires HSMIBOT_STREAM_HOST in Tailscale IPv4 100.64.0.0/10; port defaults
8081, environment override 1024..65535. It also requires HSMIBOT_STREAM_KEY or
HSMIBOT_STREAM_KEY_FILE (>= 16 characters); without it no listener opens. Output is
HTTP `/stream` on that address, authenticated by X-Robot-Camera-Key, not a public
browser URL. No workflow stop-stream action exists; Agent camera close stops its
listener. BE relay and auth are IMPLEMENTED; live camera-to-browser is unverified.
Capture success does not establish upload or processing success. Gateway only
queues successful SNAPSHOT/VIDEO file events; STREAM is never a file-upload job.

## EXECUTE_ACTION / PLAY_AUDIO

Required `mode` exactly TTS/SIREN. TTS requires nonblank string `content`; SIREN
rejects content and is currently unsupported by the backend. Any supplied volume
or duration_seconds is unsupported even when its preliminary type/range validates.
No cancellation or request timeout/device/voice parameter is implemented.

Exact trimmed preset phrases `Moving forward` and `Hazardous waste` use WonderEcho
I2C IDs (0x00,1) and (0xFF,3). Output: `action`, `mode`, `backend:WONDERECHO_PRESET`,
`speech_mode:PRESET`, `content`, `text_synthesized:false`, `request_sent:true`,
`playback_confirmed:false`, `phrase_type`, `phrase_id`.

Other text uses the installed Agent's separate eSpeak NG + ALSA fallback, not
arbitrary WonderEcho TTS. Trimmed text <=500 characters; control characters below
32 except tab/newline rejected. Environment selects ALSA device and auto/en/vi
voice; synthesis timeout 30 s, playback command timeout 60 s. Output: `action`,
`mode`, `backend:ESPEAK_NG_ALSA`, `speech_mode:DYNAMIC_TTS`, `content`,
`text_synthesized:true`, `tts_voice`, `audio_device`,
`playback_command_succeeded:true`, `playback_confirmed:false`. Temporary WAV is
not a CAPTURE_MEDIA asset. Missing executables/device, invalid WAV, nonzero exit,
I2C error or timeout fails. Neither subprocess exit nor I2C request proves sound
was heard. Prerequisites are provisioned hardware/audio routes and separate approval.

Sources: [preset audio](../../../ros2_ws/src/robot_agent/robot_agent/adapters/wonderecho_preset_audio.py),
[dynamic audio](../../../ros2_ws/src/robot_agent/robot_agent/adapters/espeak_dynamic_tts.py).

## Backend-owned NOTIFY — fail closed on robot

LOG_EVENT and PUSH_ALERT belong solely to Backend Workflow Executor/services.
Do not dispatch them to Robot Agent, including under another step type. Gateway
returns BACKEND_OWNED_ACTION before ROS publication. The frozen Agent retains a
legacy NotifyStep with UnconfiguredNotificationAdapter; a valid direct ROS request
fails with `NOTIFY backend is not configured`. Unsupported actions/invalid params
fail validation first. No robot network notification backend is configured.

For historical audits only, legacy PUSH_ALERT validation expects alert_type
(UNKNOWN_PERSON/MOTION/FIRE/TEMPERATURE), severity (INFO/WARNING/CRITICAL), message;
optional media_ids/recipient_ids are unique arrays of nonblank strings.
Legacy LOG_EVENT expects event_type (PATROL/UNKNOWN_PERSON/MOTION/FIRE/TEMPERATURE),
severity, description; optional nonblank location_id and unique media_ids.
Other keys fail. These are not a newly approved Backend API or supported robot
delivery parameters. Injected success adapters in unit tests do not enable delivery.

Sources: [legacy step](../../../ros2_ws/src/robot_agent/robot_agent/steps/notify.py),
[fail-closed adapter](../../../ros2_ws/src/robot_agent/robot_agent/adapters/notification.py),
[Gateway allowlist/rejection](../../../ros2_ws/src/robot_gateway/robot_gateway/realtime_protocol.py).
