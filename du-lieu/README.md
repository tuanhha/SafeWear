# Dữ liệu đã thu của SafeWear

Bản chép từ máy phát triển ngày 2026-12-12. Bản gốc vẫn nằm trong F:\SafeWear, xem cột "Gốc" ở bảng dưới.
Người đeo chỉ ghi bằng mã (P01, P03, P04), không có tên. Mọi giờ trong tên file là giờ ghi lúc thu:
`S2026…` là giờ máy (giờ Việt Nam), còn `…Z` là giờ UTC (chậm hơn giờ Việt Nam 7 tiếng).

| Thư mục | Nội dung | Web/công cụ ghi ra | Gốc |
|---|---|---|---|
| `tu-the-imu-nguc/` | IMU bo ngực 50 Hz, có dán nhãn tư thế | `tools/chest_fall_collect.py` (cổng 8772) | `data/raw/chest-imu/` |
| `nhip-tim-lk87/` | Nhịp tim/SpO2 vòng tay so với máy kẹp tay LK87 | `tools/c3_reference_dashboard.py` (8771), `tools/c3_ntfy_lk87.py` | `.cache/test-results/` |
| `tam-xa-lora/` | Đo tầm xa và độ mất gói LoRa | `tools/lora_range_monitor.py` (8773) | `data/raw/lora-range/` |
| `mo-hinh/` | Báo cáo kết quả huấn luyện (không có file mô hình) | `tools/train_chest_fall.py`, `tools/train_model.py` | `data/models/*.report.json` |

## tu-the-imu-nguc

Mỗi phiên có một `<người>_<phiên>.csv` và thường kèm một `.json` cùng tên (kế hoạch tư thế, dòng log firmware).
Cột CSV: `person_id, session_id, label, activity, block, block_ms, timestamp_ms, pc_ms, ax_g, ay_g, az_g,
gx_dps, gy_dps, gz_dps, confirm`.

- `label`/`activity`: tư thế đang làm (stand, walk, run, sit, lie, fall, …). Nhãn `wait`, `calib` là lúc chờ
  hoặc đứng yên hiệu chuẩn, không dùng để train.
- `ax/ay/az_g`: gia tốc theo g; `gx/gy/gz_dps`: con quay theo độ/giây (trống với firmware cũ trước 2026-12-01).
- Phiên P01 ngày 29/11 chưa có con quay. P03 ngày 11/12 là bo ngực mới (trục đứng là +Z, phiên cũ là trục khác).

Dùng để train: mô hình ngã trên bo ngực (`tools/train_chest_fall.py`) và mô hình vận động của server
(gộp các file, bỏ wait/calib, rồi chạy `tools/train_model.py`).

## nhip-tim-lk87

- `c3-reference-*.jsonl` (27/11, web đối chiếu): dòng `c3_adv` là số vòng tay đang hiện, dòng `reference` là số
  LK87 gõ tay kèm độ lệch (`hr_difference_bpm`, `spo2_difference_pp`), dòng cuối `session_result` là tổng kết
  (lệch trung bình, MAE).
- `c3-ntfy-*.jsonl` (10/12, nhập số LK87 qua điện thoại): dòng `serial` là log vòng tay, dòng `ref` là tin nhắn
  người đeo gửi (số LK87 hoặc đánh dấu yên/động), dòng `summary` là tổng kết. `*.pairs.json` là các cặp
  vòng tay–LK87 đã ghép. Một số lượt ngắn chỉ là thử, không có cặp nào.
- Cảm biến cổ tay được thay mới và cho vào vỏ khoảng 11/12, nên sai số ở các lượt trước đó không áp dụng cho phần cứng hiện tại.

Dữ liệu này dùng để đánh giá độ chính xác, không dùng để train.

## tam-xa-lora

`range-*.csv`: mỗi gói nhận được (giờ, `seq`, RSSI, SNR, khoảng cách người dùng nhập). `*.points.json`: tổng kết
từng điểm đo (khoảng cách, số gói nhận/kỳ vọng, PDR %, RSSI). Khoảng cách là người đo tự báo, không có GPS.
