# MQ-2 / MQ-135: ADC → ppm (HSMIBot)

Luồng duy nhất: **Sensor → Arduino Mega → Raspberry Pi → MQTT → Backend → Frontend**.

Không còn `demo_mode`, auto-baseline session, hay ppm giả lập.

## Cấu hình

`ops/environment/mq_calibration.json` (hoặc `/etc/hsmibot/…` / `~/.config/hsmibot/…`):

- Cần `vref_volts`, `vcc_volts`, `rl_ohm` theo board thật.
- **Bắt buộc** `r0_ohm` đã persist qua `calibrate_cli` — không tự tạo R0 khi start.
- Chưa cal → `calibrationStatus=UNCALIBRATED`, `ppm=null`; FE hiện `--` ppm, ADC chỉ ở dòng debug.
- Ngoài dải curve → vẫn trả **ppm đã tính** với `measurementStatus=BELOW_RANGE` / `OUT_OF_RANGE` (ngoại suy, độ tin cậy thấp). **Không clamp**, không `ppm=null` chỉ vì ngoài dải.
- `ppm=null` chỉ khi thiếu R0 / ADC không hợp lệ / không tính được.
- Cảnh báo ADC giữ nguyên. PPM alerts **chỉ** khi measurement READY (bỏ qua ngoại suy).

Tắt chuyển đổi: `HSMIBOT_MQ_DISABLE=1`.

## Hiệu chuẩn trên Raspberry Pi

```bash
mkdir -p ~/.config/hsmibot
cp /home/hsmibot/GFA26SE22-HSMIBot/ops/environment/mq_calibration.json.example \
   ~/.config/hsmibot/mq_calibration.json

# Sửa vref/vcc/rl nếu đo được. Đợi warm-up ~180 s, lấy ADC sạch.
cd /home/hsmibot/GFA26SE22-HSMIBot/ros2_ws
source /opt/ros/*/setup.bash && source install/setup.bash
python3 -m robot_agent.mq_gas.calibrate_cli \
  --config ~/.config/hsmibot/mq_calibration.json \
  --mq2-adc <ADC_MQ2_CLEAN> \
  --mq135-adc <ADC_MQ135_CLEAN>

sudo systemctl restart hsmibot-robot.service
```

## Công thức

```
V = ADC / (2^n - 1) * Vref
Rs = RL * (Vcc - V) / V
ratio = Rs / R0
ppm = curve(ratio)   # null + BELOW_RANGE/OUT_OF_RANGE nếu ngoài [ppm_min, ppm_max]
```

| Sensor | Default gas | R0 reference | Curve |
|--------|-------------|--------------|-------|
| MQ-2 | SMOKE | Hanwei Fig.3 / 1000 ppm H₂ (`Rs_clean/9.8`) | power-law digitize |
| MQ-135 | CO2_EQ | Clean-air Rs | `110.47 * ratio^-2.862` (proxy) |

## Wire

```json
"mq2": {
  "gas": "SMOKE",
  "calibrationStatus": "READY",
  "measurementStatus": "READY",
  "ppm": 420.5,
  "rsOhm": 12000.1,
  "rsOverR0": 1.2
}
```

`calibrationStatus=READY` trên wire = calibrated + in-band (tương thích BE cũ).
