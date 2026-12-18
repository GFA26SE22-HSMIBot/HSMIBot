# Ước tính ppm cho MQ-2 và MQ-135

Arduino gửi ADC đã lọc. Raspberry Pi tính điện áp, điện trở Rs và tỷ số Rs/R0, rồi tính `ppm = A × (Rs/R0)^B` trong dải của mô hình. MQTT tiếp tục dùng `environment.mq2`, `environment.mq135` và hai trường ADC hiện có. Backend dùng ppm do Pi gửi.

| Cảm biến | Mô hình | Điều kiện có ppm |
|---|---|---|
| MQ-2 | `PROPANE_EQ` | Mốc R0 trong không khí sạch và kết quả nằm trong dải 300–10.000 ppm. Đường cong mặc định là xấp xỉ từ đồ thị propane Winsen. |
| MQ-135 | `CO2_EQ` | Mốc R0 trong không khí sạch, mô hình thực nghiệm được kiểm chứng bằng máy NDIR và kết quả nằm trong dải đã kiểm chứng. |

Các hệ số MQ-2 mặc định là A ≈ 33,352876 và B ≈ −1,404454, khớp log-log bốn điểm xấp xỉ trên đồ thị propane Hình 3. MQ-135 đáp ứng nhiều loại khí và cần dữ liệu thực nghiệm cho từng mô hình CO₂ tương đương. [Đồ thị propane MQ-2 của Winsen](https://www.mouser.com/datasheet/2/813/MQ_2-1915159.pdf#page=4) · [Tài liệu Winsen MQ-135](https://www.winsen-sensor.com/manual/mq135.html)

## Hiệu chuẩn trên Raspberry Pi

1. Dùng cấu hình mẫu `ops/environment/mq_calibration.json.example`. Điền điện áp tham chiếu, điện áp mạch đo và điện trở tải đã đo. Dùng `r0_reference: CLEAN_AIR` cho cả hai kênh và hiệu chuẩn lại khi chuyển từ mốc cũ.
2. Sau khi cảm biến ổn định theo tài liệu module, lấy giá trị ADC đại diện trong không khí sạch và chạy CLI với đúng file cấu hình của monitor.

```bash
python3 -m robot_agent.mq_gas.calibrate_cli \
  --config "$MQ_CONFIG_PATH" \
  --mq2-adc "$MQ2_CLEAN_ADC" \
  --mq135-adc "$MQ135_CLEAN_ADC"
```

3. Với MQ-2, đối chiếu với khí chuẩn propane trong môi trường chuyên dụng. Với MQ-135, ghép các cặp ADC và ppm NDIR đo cùng lúc tại nhiều mức, tính tỷ số bằng R0 đã lưu rồi khớp `ln(ppm) = ln(A) + B × ln(Rs/R0)`. Dùng tập đo riêng để kiểm chứng sai số và độ lặp.
4. Lưu mô hình thực nghiệm dưới `hardware.mq135.ppm_curve` với các trường `a`, `b`, `min_ppm`, `max_ppm` và `source` ghi nguồn dữ liệu kiểm chứng. Cùng định dạng có thể ghi đè đường cong MQ-2 nếu có dữ liệu phù hợp. Mỗi lần hiệu chuẩn R0, CLI xóa xác nhận mô hình của kênh đó. Sau kiểm chứng, đặt `verified_ppm_model` thành `PROPANE_EQ` hoặc `CO2_EQ` tương ứng rồi khởi động lại monitor để nạp cấu hình.

## MQTT và cảnh báo

- Mẫu đã kiểm chứng trong dải gửi `calibrationStatus: CALIBRATED`, `measurementStatus: READY`. MQ-2 có thể gửi ước lượng để hiển thị trước khi kiểm chứng với `calibrationStatus: READY`. MQ-135 giữ `ppm: null` cho đến khi có mô hình thực nghiệm đã kiểm chứng.
- Mẫu chưa có R0, ADC lỗi hoặc ngoài dải gửi `ppm: null`. MQTT vẫn giữ ADC và tỷ số hợp lệ để theo dõi tín hiệu. Web và Mobile hiển thị `-- ppm` khi thiếu kết quả.
- Backend chỉ xét ppm hợp lệ, còn mới và đã kiểm chứng với cấu hình `LPG_PPM` hoặc `AIR_QUALITY_PPM` của ngôi nhà. Chọn ngưỡng dựa trên dữ liệu kiểm chứng của robot. `GAS_LEAK_SUSPECTED` có mức HIGH, `AIR_QUALITY_WARNING` có mức WARNING. Ngưỡng trên của LPG có thể kích hoạt ngay, còn trường hợp thông thường dùng cửa sổ xác nhận của Alert Engine.
- Khi cả hai kênh cùng vượt ngưỡng trong một mẫu, nội dung cảnh báo nêu nguy cơ môi trường và hai giá trị ppm. Hai cảnh báo theo dõi hồi phục riêng. Cảnh báo cháy từ AI có thể kèm dữ liệu môi trường của các cảnh báo còn mới tại khu vực ghi nhận cháy.
- Kiểm thử ngoại tuyến có thể dùng mẫu MQTT trong `EnvironmentMonitoringIntegrationTest` để kiểm tra thiếu hiệu chuẩn, ADC bão hòa, cảnh báo theo ppm, khu vực ghi nhận và hồi phục. Để nghiệm thu với robot thật, đối chiếu số đo và thời gian cập nhật trên Trang tổng quan với dữ liệu Pi, sau đó xác nhận thông báo được ghi tại khu vực đo.

### Kịch bản demo ngoại tuyến

| Mẫu | Tổng quan và danh sách sự cố |
|---|---|
| Có ADC, thiếu mô hình | Tổng quan hiển thị `-- ppm` và tuổi mẫu. |
| Propane vượt ngưỡng đã cấu hình | Tổng quan cập nhật ppm. Danh sách sự cố có nghi ngờ rò rỉ khí gas mức HIGH và tên khu vực nếu đã xác định. |
| CO₂ tương đương vượt ngưỡng đã cấu hình | Danh sách sự cố có cảnh báo không khí bất thường mức WARNING. |
| Cả hai cùng vượt ngưỡng | Nội dung cảnh báo có hai giá trị ppm và thông tin nguy cơ môi trường. |
| AI phát hiện lửa trong khu vực vừa có cảnh báo MQ | Sự cố cháy mức CRITICAL kèm số đo còn mới từ khu vực đó. |
| Các mẫu mới trở về dưới ngưỡng hồi phục | Cảnh báo MQ hồi phục sau khoảng xác nhận. |
