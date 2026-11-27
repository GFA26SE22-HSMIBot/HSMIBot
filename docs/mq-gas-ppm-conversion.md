# MQ-2 / MQ-135: ADC → ppm (HSMIBot)

## Demo đồ án (mặc định)

`demo_mode: true` (file `ops/environment/mq_calibration.json` hoặc không cần file):

- Vref/Vcc = 5 V, RL MQ-2 = 5 kΩ, MQ-135 = 10 kΩ (điển hình Mega + module)
- Warm-up ~30 s, rồi **baseline R0** từ mẫu không khí lúc đó
- `calibrationStatus=READY` + ppm **tương đối** (tăng khi khí/khói gần sensor)
- Không cần đo multimeter / hiệu chuẩn lab

Tắt: `HSMIBOT_MQ_DISABLE=1`.

## Audit summary (verified in repo)

| Layer | Finding |
|-------|---------|
| MCU | `firmware/arduino_sensor_bridge/arduino_sensor_bridge.ino` — **Arduino Mega** (DHT pin 28), MQ-2 `A0`, MQ-135 `A1`, `analogRead` 10-bit, no `analogReference` → default **AVcc ≈ 5 V** (measure to confirm) |
| Serial | JSON-lines 115200: `mq2_raw`, `mq135_raw`, DHT, `uptime_ms` |
| Pi ROS | `environment_monitor` → `/environment/telemetry` → `robot_mqtt_telemetry` |
| MQTT | `TELEMETRY.environment`: `mq2RawAdc` / `mq135RawAdc` (raw only until this change) |
| BE | Classifies ADC → `SMOKE`/`AIR_QUALITY` unit `ADC_COUNT`; alerts only if house threshold matches unit |
| FE | Shows “ADC raw”; never invents ppm |

**Not verified on this robot (must be filled before trusting ppm):**

1. Measured **Vref** (AVcc) and **Vcc** to the MQ modules  
2. Load resistor **RL** on each breakout (Hanwei Fig.3 uses 5 kΩ; boards often differ)  
3. Clean-air **R0** after heater warm-up  
4. Whether modules are Hanwei or Winsen (R0 definition differs)  
5. Target gas actually present in the house (MQ-2 “SMOKE” ≠ total smoke mass; MQ-135 `CO2_EQ` ≠ NDIR CO₂ ≠ AQI)

## Conversion pipeline (Robot)

```
ADC → V = ADC / (2^n - 1) * Vref
   → Rs = RL * (Vcc - V) / V
   → ratio = Rs / R0
   → ppm = curve(ratio)   # datasheet-digitized; null unless READY
```

Module: `robot_agent/mq_gas/`  
Config: `ops/environment/mq_calibration.json.example` → copy to `/etc/hsmibot/mq_calibration.json` or set `HSMIBOT_MQ_CONFIG`.

Without `vref_volts`, `vcc_volts`, `rl_ohm`: status `MISSING_HARDWARE_CONFIG`, **ppm = null**.  
Without `r0_ohm`: `UNCALIBRATED` (Rs may still be reported).  
During `warmup_seconds`: `WARMING_UP`.  
Only `READY` carries a non-null `ppm` on the wire.

### Target gases (business)

| Sensor | Default `target_gas` | Meaning |
|--------|----------------------|---------|
| MQ-2 | `SMOKE` | Hanwei MQ-2 Fig.3 **smoke** line (digitized). Combustible/smoke proxy — **not** optical smoke density. Alternatives: `LPG`, `H2`, `CO`. |
| MQ-135 | `CO2_EQ` | Winsen-style CO₂ sensitivity digitization — **CO₂-equivalent proxy only**. Alternative: `NH3`. **Not AQI.** |

Curve provenance is coded in `mq_gas/curves.py`.

### Clean-air R0 calibration

```bash
# After heaters warm (see warmup_seconds), with RL/Vref/Vcc already set in JSON:
python3 -m robot_agent.mq_gas.calibrate_cli \
  --config /etc/hsmibot/mq_calibration.json \
  --mq2-adc <analogRead> --mq135-adc <analogRead>
```

MQ-2 with `r0_reference=DATASHEET_H2_1000PPM` stores `Rs_clean / 9.8` so Hanwei curves apply.  
MQ-135 uses `CLEAN_AIR` (stores `Rs_clean`).

## Wire additions (backward compatible)

Required keys unchanged. Optional:

```json
"mq2": {"gas":"SMOKE","calibrationStatus":"READY","ppm":420.5,"rsOhm":12000.1,"rsOverR0":1.2},
"mq135": {"gas":"CO2_EQ","calibrationStatus":"UNCALIBRATED","ppm":null}
```

Schemas updated in all three `mqtt-v2.schema.json` copies. Older Robots omit these keys → BE/FE behave as before.

## Backend / alerts

| Metric | Unit | Judged when |
|--------|------|-------------|
| `SMOKE` / `AIR_QUALITY` | `ADC_COUNT` | Existing ADC thresholds (unchanged) |
| `SMOKE_PPM` / `AIR_QUALITY_PPM` | `PPM` | Only if Robot sends `READY` ppm **and** house has enabled PPM thresholds |

**Never** copy ADC warning/critical numbers into PPM rows. Catalog has no default PPM thresholds.

## Frontend

Live cards: if `calibrationStatus=READY`, show **ppm** (+ gas name) with ADC as secondary; otherwise keep **ADC raw** and show calibration status.

## Tests

- `robot_agent/test/test_mq_gas_convert.py` — formula, gates, topic encode/decode  
- Existing environment / telemetry tests remain valid for legacy payloads
