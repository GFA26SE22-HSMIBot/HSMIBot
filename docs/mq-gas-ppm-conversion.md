# MQ-2 / MQ-135 trong HSMIBot

Luồng duy nhất: **Sensor → Arduino Mega → Raspberry Pi → MQTT → Backend → Frontend**.

MQ-2 cung cấp một tín hiệu chung phản ứng với khói, LPG và các khí dễ cháy.
MQ-135 cung cấp tín hiệu tương đối để theo dõi biến động thành phần không khí.
Arduino gửi một giá trị ADC 10 bit (0–1023) cho mỗi cảm biến. Web hiển thị
giá trị ADC và tỷ số Rs/R0 khi có hiệu chuẩn. Các ngưỡng vận hành dùng đơn vị ADC_COUNT.

## Cấu hình

`ops/environment/mq_calibration.json` (hoặc `/etc/hsmibot/…` / `~/.config/hsmibot/…`):

- Cần `vref_volts`, `vcc_volts`, `rl_ohm` theo board thật.
- **Bắt buộc** `r0_ohm` đã persist qua `calibrate_cli` — không tự tạo R0 khi start.
- Chưa có R0 thì vẫn có ADC. Khối phản hồi tương đối báo `UNCALIBRATED` và bỏ tỷ số Rs/R0.
- Telemetry hiện tại gửi `ppm=null`. Backend đọc được payload ppm từ Robot phiên bản cũ để tương thích với dữ liệu đã có.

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
```

| Cảm biến | Mốc R0 mặc định |
|---|---|
| MQ-2 | Hanwei Fig. 3, 1.000 ppm H₂ (`Rs_clean / 9.8`) |
| MQ-135 | Điện trở trong không khí tham chiếu |

## Wire

```json
"mq2": {
  "gas": "RELATIVE_RESPONSE",
  "calibrationStatus": "CALIBRATED",
  "measurementStatus": "UNAVAILABLE",
  "ppm": null,
  "rsOhm": 12000.1,
  "rsOverR0": 1.2
}
```

`measurementStatus=UNAVAILABLE` trong ví dụ áp dụng cho trường ppm.
Trạng thái cập nhật của giá trị ADC được báo riêng.
