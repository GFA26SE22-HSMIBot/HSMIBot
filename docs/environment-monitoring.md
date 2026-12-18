# ENV-03 continuous environment telemetry

Robot environment monitoring reuses the MQTT v2 `TELEMETRY` envelope and the existing telemetry client.
It does not add a Broker topic, credential, command, motion path, or replay queue.

## Runtime path

```text
Arduino Mega JSON-lines (/dev/arduino)
  -> environment_monitor (the sole serial owner)
  -> /environment/telemetry (std_msgs/String, history depth 1)
     -> robot_agent_effects / legacy agent READ_ENVIRONMENT cache
     -> robot_mqtt_telemetry -> hsmibot/v2/robots/hsmibot/telemetry
```

`environment_monitor` holds the non-blocking process lock
`/tmp/hsmibot-environment-serial.lock`. A duplicate owner exits without opening serial. On timeout,
disconnect, or malformed/out-of-range Arduino data it closes the port, publishes `{"available":false}`
once for the outage, and retries after one second. A valid reconnect resumes samples. ROS and workflow
buffers are depth one/drop-oldest, so reconnect never replays a backlog.

The ROS sample is an internal contract. MQTT emits only Backend-approved fields:

```json
"environment":{"ageMs":420,"mq2RawAdc":213,"mq135RawAdc":198,
               "temperatureC":27.4,"humidityPct":61.0}
```

- Environment source disabled: omit `environment`.
- Source configured but missing, invalid, disconnected, or older than 5 seconds: `environment: null`.
- Fresh samples have all five keys. DHT fields may be null. Optional `mq2` and `mq135` objects carry the Pi estimates and calibration state. See [MQ conversion](mq-gas-ppm-conversion.md).

MQTT remains QoS 0, retain false, expiry 5 seconds. The normal telemetry period, boot ID, sequence, pose,
battery, navigation and optional plan semantics are unchanged. Connection loss drops ticks; it does not
queue old state for reconnect.

## READ_ENVIRONMENT compatibility

Both FULL `effects_agent` and the legacy agent use `RosEnvironmentAdapter`; neither creates
`SerialEnvironmentAdapter`. The step still collects the requested number of samples at its existing
interval, computes maxima and returns the same StepResult shape. Each read waits for a newer topic
generation, preventing one cached line from being counted repeatedly.

ENV-06B correction: ENV-03 described the step as observing an existing cancellation path, which it did
not. `_collect_samples` had no cancellation check and no deadline, so a canceled Workflow kept sampling
for the whole `duration_seconds` and then reported SUCCEEDED on a topic the Gateway had already
abandoned. See "ENV-06B safety fixes" below.

## Firmware

MQ-2 A0 and MQ-135 A1 remain raw ADC values. DHT22 remains Celsius/percent and is read every two seconds.
After a failed DHT transaction the firmware now writes `null` instead of retaining a previous good reading.
The source change must be flashed to the Arduino during a later attended hardware maintenance window; this
offline implementation does not flash or access the device.

The 0–25 V voltage module's `S` output connects to Mega A3 and its ground connects to Mega ground;
the module input terminals connect across the robot battery. The firmware discards the first A3 ADC read
after switching from A1, averages 20 reads, then emits `battery_adc_raw`, `battery_voltage_v`, and
`battery_millivolts` in each Arduino JSON line. It assumes a 5:1 divider and a 5.0 V ADC reference.
Compare both the module input and the Mega 5 V rail against a multimeter before adjusting
`VOLTAGE_DIVIDER_RATIO`, `ADC_REFERENCE_V`, or `BATTERY_CALIBRATION_FACTOR`. The raw ADC field is for local
calibration; it does not enter MQTT. Keep the highest possible battery or charger voltage below the
module's 25 V input limit.

The Pi monitor forwards `battery_millivolts` to the MQTT publisher. After its first valid A3 sample,
the publisher uses fresh A3 readings and reports null during an A3 outage instead of reverting to the
older board reading. A 0.03 EMA plus 100 mV publish quantization reduces short display fluctuations and resets after missing or stale
samples; it cannot correct an incorrectly calibrated voltage. The backend converts the voltage to
`batteryVoltage`. It computes a relative `batteryLevel` from verified empty and full endpoints configured
as `MQTT_BATTERY_EMPTY_MILLIVOLTS` and `MQTT_BATTERY_FULL_MILLIVOLTS`; until then it returns null.
The firmware does not output a percentage because it has no verified battery endpoints. A 4S4P pack
uses 4S voltage endpoints, but its chemistry and actual connection must be checked before setting them.
The earlier approximately 7 V board reading and approximately 9 V A3 reading came from different
measurement sources; neither alone establishes the true full-pack voltage.

When the Arduino raw millivolts are systematically low (common before multimeter calibration), the Pi
monitor may apply a provisional scale from `HSMIBOT_BATTERY_MV_SCALE` or
`ops/environment/battery_calibration.json` / `~/.config/hsmibot/battery_calibration.json`
(`mvScale`). Optional `maxMillivolts` / `assumedFullMillivolts` (or
`HSMIBOT_BATTERY_MAX_MILLIVOLTS`) hard-caps the published value so a 4S pack never reports above
full charge (16800 mV). The scale is multiplied into published `batteryMillivolts` only; Arduino
JSON stays raw. Replace the provisional factor after a meter reading, or move the correction into
firmware `BATTERY_CALIBRATION_FACTOR`.

## Configuration and live verification

Telemetry config accepts `environment_topic` (default `/environment/telemetry`); setting it to JSON `null`
disables the source and omits the MQTT field. FULL launch starts the monitor; MINIMAL does not.

After building/flashing in an attended Pi session:

1. Confirm only `environment_monitor` has `/dev/arduino` open and duplicate startup is rejected.
2. Inspect `/environment/telemetry`; verify valid samples and DHT failure as null.
3. Confirm `robot-status` environment row is OK, then observe MQTT with QoS 0/retain false/expiry 5.
4. Disconnect/reconnect serial; verify unavailable/null, no backlog, then fresh recovery.
5. Run WAIT and NAVIGATE Missions while telemetry continues, then one legacy READ_ENVIRONMENT action.
6. Verify Backend REST/STOMP freshness and alert behavior with configured House thresholds.

These are live acceptance steps and were not executed by ENV-03 offline work.


## ENV-06B safety fixes

Three correctness fixes found by the ENV-05 review. None changes the MQTT v2 schema: the three copies
stay byte-identical with the Backend at SHA-256 `5e6a18f9…1585`.

### 1. FULL readiness: DEGRADED is not a motion gate

`full_session.motion_ready()` now derives motion readiness from the core and motion gates instead of the
aggregate state. Previously any `extra` failure made the state DEGRADED, and `motion_ready` was read
straight off that state, so an Arduino outage reported the motor path as unready.

`MOTION_NEUTRAL_EXTRA = ('environment',)` is the only capability exempted, because losing it touches no
Nav2 lifecycle node, localization, motor watchdog, execution lease, geofence or command authorization.
Every other `extra` failure (camera, vision, effects, telemetry) still blocks motion exactly as before.
`subsystem_ready` is unchanged and still reports the outage.

| Core | Motion | Backend | Extra | state | motion_ready |
|---|---|---|---|---|---|
| OK | OK | OK | OK | WAITING_BACKEND / EXECUTING | **true** |
| OK | OK | OK | environment FAIL | DEGRADED | **true** |
| OK | OK | OK | camera FAIL | DEGRADED | false |
| OK | OK | OK | environment + vision FAIL | DEGRADED | false |
| OK | FAIL | OK | environment FAIL | DEGRADED | false |
| OK | OK | FAIL | environment FAIL | DEGRADED | false |
| FAIL | — | — | — | FAILED | false |
| any UNKNOWN | — | — | — | UNVERIFIED | false |
| conflict | — | — | — | CONFLICT | false |

MINIMAL never reaches this code: `--minimal` routes to the SB-01 legacy CLI, so MINIMAL does not require
an Arduino.

### 2. Serial ownership is released only after the reader has stopped

`EnvironmentReader` now sets `released` in a `finally` block, after the loop exits and the serial port is
closed. `stop_reader(worker, reader, timeout)` returns True only when both are true, and `main()` releases
the owner lock only then. A reader still blocked inside `read_sample` keeps the lock: ownership is then
released by process exit, which is correct, because the port is still open. Previously the lock was
released after a 3.5 s join regardless, while a blocked read could still own `/dev/arduino` for up to
12 s, letting a second reader open the same port.

`SHUTDOWN_JOIN_SECONDS = 15.0` is derived from the adapter's own budget (six attempts at a 2 s timeout
plus one 2 s reconnect delay), so an ordinary stop completes while shutdown stays finite — no unbounded
wait and no deadlock. `SerialOwnerLock.acquire()` now refuses a second acquire from the same process
instead of leaking the first descriptor, and `held()` exposes the state for fail-closed checks.

**Limitation, unchanged:** this lock is cooperative. It only excludes processes that take this same lock.
It is not a kernel device lock and does not protect against a legacy process or another container that
opens `/dev/arduino` without joining the protocol.

### 3. READ_ENVIRONMENT cancellation and bounded deadline

The Gateway already publishes `/full/effect_cancel` for any non-CONDITION local step via
`FullRos._abandon_local()`, and already reports `CANCELED_BY_BACKEND` to the Backend itself. The gap was
entirely on the agent side. `effects_agent._on_effect_cancel` now routes the cancel to
`SenseAndDetectStep.cancel(step_id)` as well as to evidence capture.

Semantics:

- One sampling run at a time, keyed by `step_id`; a second concurrent run is refused with
  `READ_ENVIRONMENT_BUSY`. A cancel for a different step, or for no active run, is a no-op.
- `_collect_samples` checks cancellation and the deadline before every read and during every
  inter-sample wait, which is sliced at `SLEEP_SLICE_SECONDS = 0.25` so a large `sample_interval_ms`
  cannot delay the stop.
- A canceled run returns `StepResult.canceled` with `READ_ENVIRONMENT_CANCELED` and discards its partial
  samples. It **never** reports SUCCEEDED.
- Deadline = `duration_seconds + ENVIRONMENT_DEADLINE_MARGIN_SECONDS (10 s)`, inside the Backend's own
  `duration + 20 s` expiry budget. Exceeding it fails with `READ_ENVIRONMENT_DEADLINE_EXCEEDED`, never
  SUCCEEDED.
- Max aggregation and multi-sample reads are unchanged; WAIT, NAVIGATE and every other action's
  StepResult path is untouched.
- The continuous monitor is a separate single-owner node and is **never** stopped by a Workflow cancel.

**Limitation:** the cancel is delivered on the ROS callback thread while steps run on the pipeline's
single worker thread, so cancellation is prompt but not instantaneous — it takes effect at the next
check, bounded by one adapter read plus one 0.25 s slice. End-to-end cancellation across
Backend → MQTT → Gateway → agent has **not** been executed; only the agent-side semantics are covered
offline.
