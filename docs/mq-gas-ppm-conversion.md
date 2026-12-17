# Ước tính ppm cho MQ-2 và MQ-135

Arduino Mega gửi ADC 10 bit (0–1023) cho MQ-2 ở A0 và MQ-135 ở A1. Raspberry Pi chuyển ADC sang điện áp, Rs, tỷ số Rs/R0 và ppm ước tính. MQTT giữ ADC gốc cùng khối `mq2` và `mq135` hiện có. Mỗi kênh dùng ngưỡng ADC cho đến khi OWNER bật cấu hình ppm tương ứng.

| Cảm biến | Mô hình | Quy ước hiệu chuẩn |
|---|---|---|
| MQ-2 | `LPG`, dùng đường LPG hiện có trong `curves.py` | `DATASHEET_H2_1000PPM`. CLI lấy Rs trong không khí tham chiếu chia cho 9,8 để xấp xỉ R0 theo đường Hanwei. Đối chiếu kết quả với thiết bị thử khí chuẩn trong điều kiện kiểm soát. |
| MQ-135 | `CO2_EQ`, hệ số 110,47 và −2,862 từ hồi quy MQSensorsLib | `CO2_REFERENCE`. CLI tính `R0 = Rs / (ppm_ref / 110.47)^(1 / -2.862)` từ ADC và ppm đo cùng lúc bằng thiết bị CO₂ tham chiếu. Đối chiếu tại nhiều mức sau khi hiệu chuẩn. |

Winsen công bố dải MQ-2 cho khí dễ cháy và dải MQ-135 cho nhóm khí thử có amoniac, toluene, hydro và khói. CO₂ tương đương là kết quả hồi quy trên một cảm biến đáp ứng nhiều chất khí. [Winsen MQ-2](https://www.winsen-sensor.com/product/mq-2.html) · [Winsen MQ-135](https://www.winsen-sensor.com/manual/mq135.html) · [MQSensorsLib](https://github.com/miguel5612/MQSensorsLib/blob/master/examples/MQ-135-ALL/MQ-135-ALL.ino).

## Cấu hình trên Raspberry Pi

Dùng `ops/environment/mq_calibration.json.example` làm mẫu. Cập nhật `vref_volts`, `vcc_volts` và `rl_ohm` theo số đo thực tế. Với cấu hình đang sử dụng, chọn `target_gas: LPG` cho MQ-2 và `target_gas: CO2_EQ` cho MQ-135. Chờ bộ gia nhiệt ổn định theo hướng dẫn của module rồi lấy nhiều mẫu ADC và dùng giá trị đại diện cho từng điều kiện đo.

Sau khi nạp môi trường ROS của robot, chạy CLI với file cấu hình mà monitor thực sự đọc và điền số đo thay cho các biến dưới đây.

```bash
python3 -m robot_agent.mq_gas.calibrate_cli \
  --config "$MQ_CONFIG_PATH" \
  --mq2-adc "$MQ2_CLEAN_ADC" \
  --mq135-adc "$MQ135_REFERENCE_ADC" \
  --mq135-reference-ppm "$METER_CO2_PPM"
```

CLI lưu `r0_ohm` riêng từng kênh và xóa xác nhận mô hình của kênh vừa hiệu chuẩn. Với MQ-135, `--mq135-adc` chạy riêng vẫn lưu được mốc điện trở trong không khí tham chiếu, dùng cho tín hiệu tương đối. Dùng `--mq135-reference-ppm` để lưu mốc `CO2_REFERENCE` cho ppm tương đương. Số đo ppm tham chiếu được lưu trong `r0_reference_ppm`.

Sau khi đối chiếu với thiết bị tham chiếu, đặt `verified_ppm_model` thành `LPG` hoặc `CO2_EQ` tương ứng cho kênh đã kiểm chứng. Monitor nạp cấu hình khi khởi động. Triển khai Gateway cùng bản cập nhật hoặc trước monitor để Gateway giữ được ADC khi khối ppm báo ngoài dải. Nếu thay thiết bị hay điều chỉnh thông số điện thì hiệu chuẩn và đối chiếu lại với cấu hình mới. Đặt `HSMIBOT_MQ_DISABLE=1` để tắt khối chuyển đổi MQ và tiếp tục gửi ADC.

## Kết quả truyền

- Mẫu trong dải từ mô hình đã kiểm chứng gửi `calibrationStatus: CALIBRATED` và `measurementStatus: READY`. Mẫu trong dải chưa kiểm chứng dùng token tương thích `calibrationStatus: READY` để hiển thị.
- Mẫu dưới hoặc trên dải gửi `BELOW_RANGE` hoặc `OUT_OF_RANGE` cùng giá trị ngoại suy nếu biểu diễn được trên MQTT.
- MQ-2 có thể hiển thị ppm ước tính cho mô hình khói hoặc LPG với mốc `DATASHEET_H2_1000PPM`. MQ-135 cần mốc `CO2_REFERENCE` để đưa ra ppm CO₂ tương đương. Mốc `CLEAN_AIR` chỉ cho tỷ số Rs/R0.
- Khi đang làm nóng, thiếu R0, sai mốc tham chiếu hoặc ADC không hợp lệ, ppm là `null`. Khi nguồn Serial mất kết nối, Gateway gửi `environment: null`.

## Cảnh báo theo ppm

OWNER cấu hình `LPG_PPM` và `AIR_QUALITY_PPM` tại trang ngưỡng cảm biến hoặc API ngưỡng theo nhà. Hai cấu hình độc lập. Khi một cấu hình ppm được bật, Backend chỉ xét ngưỡng nồng độ của kênh đó bằng mẫu đã kiểm chứng còn mới. Ngưỡng ADC tương ứng có thể tiếp tục sử dụng bằng cách tắt lại cấu hình ppm. Ngưỡng 1.000 và 2.000 ppm dùng trong kiểm thử nghiệp vụ. Cơ sở quy đổi của hai module nằm trong tài liệu hãng và hồi quy ở đầu trang.

MQ-2 tạo `GAS`, mức WARNING sau 5 giây và CRITICAL ngay khi chạm ngưỡng nghiêm trọng. MQ-135 tạo `AIR_QUALITY`, mức WARNING hoặc HIGH sau xác nhận. Khi cảnh báo đang mở, lần nâng mức cập nhật cùng bản ghi và làm mới thông báo. Sau 10 giây có số đo mới dưới ngưỡng trừ khoảng chênh hồi phục, trạng thái chuyển sang đã hồi phục. Sau một đợt gửi thông báo, cooldown của kênh mặc định là 600 giây. Mẫu lỗi, mất dữ liệu và bản tin lặp không xác nhận hồi phục. ADC bão hòa phát cảnh báo tín hiệu riêng.

Backend ước tính thời điểm nhận mẫu tại Gateway từ `sentAt − ageMs`, với dung sai làm tròn 5 ms để nhận biết bản tin gửi lại cùng mẫu ROS. Chu kỳ đọc Arduino hiện tại là 500 ms. Giữ đồng hồ Pi và Backend đồng bộ. Khu vực xuất hiện khi Alert Engine khớp được vị trí và bản đồ với thời điểm đo.
