# SafeWear: mã nguồn trình bày khi bảo vệ

Thư mục này chỉ chứa **mã đang chạy trên các bo và trên máy chủ**. Đã bỏ khỏi bản này:
- firmware thử nghiệm, công cụ đo, script huấn luyện, test, log và dữ liệu;
- chế độ thử ML (`SW_ML_TEST`), luật ngưỡng ngã cũ, và các biến thể gateway "wired"/HTTP/thu PPG thô (không nạp).

Chú thích trong code của nhóm đã dịch sang tiếng Việt và bỏ khối chú thích đầu file. Các file bên thứ ba (`algorithm_by_RF`, CMSIS `arm_biquad_cascade_df2T_f32.c`, `lora_sx1276`) giữ nguyên chú thích gốc và phần giấy phép.

Mỗi thư mục firmware build được độc lập bằng PlatformIO. Đã build cả 4 ngày 2026-12-12: RAM/Flash khớp bản gốc (bo ngực và relay trùng từng byte; vòng tay và gateway lệch dưới 10 byte).

Mở trong VS Code: **File → Open Workspace from File → `SafeWear-code.code-workspace`**. File để chế độ chỉ đọc, tránh sửa nhầm khi trình bày.

## Sơ đồ hệ thống

```
Vòng tay ESP32-C3 ──BLE 1 s──► Bo ngực nRF52840 ──LoRa 433 MHz──► (Relay STM32) ──LoRa──► Gateway ESP32 ──USB JSON──► Server Python ──WebSocket──► Web
MAX30102: HR, SpO2, OLED       MPU-6500: ML phát hiện ngã         chuyển tiếp, lọc trùng     nhận khung, còi         lưu SQLite        hiển thị, xác nhận
                               nút SOS, còi, hợp nhất sinh hiệu
```

Mọi khung dữ liệu theo [tai-lieu/protocol-v1.md](tai-lieu/protocol-v1.md). Có hai loại khung, đều kết thúc bằng CRC16:
- **SNAPSHOT** 70 byte, gửi mỗi 5 s: đặc trưng IMU, HR, SpO2, cờ trạng thái.
- **EVENT** 20 byte: `FALL_SUSPECT`, `MANUAL_SOS`, `LOCAL_CLEAR`, `VITAL_ALERT`.

## Lộ trình đọc code (theo đường đi của dữ liệu)

### 1. Vòng tay: [1-vong-tay/src/main.cpp](1-vong-tay/src/main.cpp)

| Bước | Hàm | Việc làm |
|---|---|---|
| Cấu hình cảm biến | `maxConfigure` (dòng 139) | MAX30102: dòng LED, trung bình 16 mẫu, 25 cặp đỏ/IR mỗi giây |
| Đọc FIFO | `ppgPoll` (199) | Đọc mẫu, phát hiện mất mẫu |
| Tính HR/SpO2 | `ppgCalculate` (354) → `sw_bench_spo2_poll` ([spo2_measurement.c:127](1-vong-tay/src/spo2_measurement.c)) | Cửa sổ 200 mẫu (8 s), lọc thông dải 0,9–3 Hz, thuật toán RF ([algorithm_by_RF.c](1-vong-tay/src/algorithm_by_RF.c)), cổng chất lượng |
| Tổng hợp 1 phút | `minuteService` (313), [minute_summary.h](1-vong-tay/include/minute_summary.h) | Median/MAD loại ngoại lai, ra số trung bình phút |
| Gửi BLE | `advertise` (470) | Gói 25 byte (định dạng ở [wrist_ble.h](1-vong-tay/include/wrist_ble.h)), đúng số đang hiện trên OLED kèm tuổi của số |
| Màn hình | `oledService` (633) | Vẽ từng trang để không chặn việc đọc FIFO |
| Vòng chính | `loop` (722) | Mỗi 20 ms đọc và tính; mỗi 1 s quảng bá BLE |

### 2. Bo ngực: [2-bo-nguc/src/main.cpp](2-bo-nguc/src/main.cpp) (trung tâm xử lý)

| Bước | Hàm | Việc làm |
|---|---|---|
| Đọc IMU 50 Hz | `imuRead` (164) | I²C mềm, thang ±8 g |
| Nhận số từ vòng tay | `scanCallback` (226) | Quét BLE, lấy gói của vòng tay |
| Phát hiện ngã bằng ML | `mlEvaluate` (647), `mlFallService` (683), [fall_model.h](2-bo-nguc/include/fall_model.h) | Mỗi 1 s lấy 5 s gần nhất, tính 9 đặc trưng rồi cho qua rừng ngẫu nhiên 15 cây. Báo ngã khi ≥10/15 phiếu trong 2 cửa sổ liên tiếp **và** người nghiêng ≥70° |
| Hợp nhất sinh hiệu | `vitalService` (473) | SpO2 <90 % hoặc HR <50 / >120 khi nằm yên 2 phút liền (SpO2 <85 % thì báo ngay), hoặc SpO2 <92 % / HR bất thường trong 3 phút sau ngã → `VITAL_ALERT` |
| Nút bấm | `sw_button_update` ([node_core.c:103](2-bo-nguc/src/node_core.c)), `demoFallButton` (388) | Giữ 1 s → SOS. Khi đang báo ngã: giữ 5 s → hủy, nhả trong 1–5 s → nâng lên SOS |
| Chuyển trạng thái | `eventTransition` (420) | Lưu flash (còn sau khi reset), kêu còi, đưa EVENT vào hàng gửi |
| Còi | `feedback` (266) | Kêu liên tục 0,5 s / 0,5 s đến khi giữ nút hủy |
| Đóng gói 5 s | `makeSnapshot` (506), `sw_encode_snapshot` ([node_core.c:25](2-bo-nguc/src/node_core.c)) | Khung SNAPSHOT 70 byte |
| Gửi LoRa | `transportService` (345), cấu hình `radio.begin` (300) | EVENT ưu tiên, phát tối đa 3 lần; tuân thủ thời gian nghỉ giữa các lần phát |
| Vòng chính | `loop` (748) | |

### 3. Relay: [3-relay/src/relay_core.c](3-relay/src/relay_core.c)

- `relay_receive` (dòng 58): kiểm CRC, độ dài, mã sự kiện; bỏ khung trùng.
- `relay_next` (89): chọn khung để phát lại, EVENT trước SNAPSHOT, cộng thời gian trễ vào tuổi dữ liệu.
- Phần cứng và watchdog nằm trong [main.c](3-relay/src/main.c), hàm `main` ở dòng 174.

### 4. Gateway: [4-gateway/src/main.cpp](4-gateway/src/main.cpp)

- `receiveRadio` (dòng 230): nhận khung LoRa, đo RSSI/SNR.
- `forwardFrame` (153): chuyển khung thành JSON và gửi qua USB.
- `handleCommand` (118): nhận lệnh tiếp nhận/xử lý cảnh báo từ server để tắt còi.
- Sổ cảnh báo (`AlarmBook`, lọc trùng): [gateway_core.h:224](4-gateway/include/gateway_core.h).

### 5. Server: [server/safewear](server/safewear)

| File | Vai trò |
|---|---|
| [protocol.py](server/safewear/protocol.py) | Giải mã khung, kiểm CRC (`decode_frame`, dòng 69) |
| [service.py](server/safewear/service.py) | `SerialSource` (318) đọc cổng COM của gateway; `ingest` (118) xử lý từng dòng; `_snapshot` (181) cập nhật trạng thái; `state` (240) dữ liệu cho web |
| [storage.py](server/safewear/storage.py) | SQLite: khung, sự kiện, thao tác của người trực |
| [app.py](server/safewear/app.py) | FastAPI: REST + WebSocket `/ws`, phục vụ thư mục `web/` |
| [ml.py](server/safewear/ml.py), [bp.py](server/safewear/bp.py) | Phân loại hoạt động, ước lượng huyết áp (thử nghiệm) |
| [demo.py](server/safewear/demo.py) | Nguồn dữ liệu **giả lập**, chỉ chạy với `--demo` và có nhãn trên web |

### 6. Web: [web/app.js](web/app.js)

Nhận trạng thái qua WebSocket. Hiển thị HR/SpO2 (số đang giữ có ghi tuổi), nhật ký cảnh báo, nút "Tiếp nhận" / "Đã xử lý".

## Câu hỏi hay gặp

- **Sao biết code này là code trên bo?** Build lại bằng PlatformIO trong từng thư mục, so RAM/Flash với bản gốc. Bản này được sinh tự động từ dự án gốc bằng `tools/build_code_showcase.py`.
- **Thư viện bên ngoài?** RadioLib, ArduinoJson, U8g2, CMSIS-DSP, thuật toán RF (Fraczkiewicz) và driver SX1276 (belyalov). Xem [tai-lieu/giay-phep](tai-lieu/giay-phep).
- **Phần nào chưa kiểm chứng?** Chưa đối chiếu độ chính xác HR/SpO2 với máy đo y tế trên nhiều người. Mô hình ngã mới thử trên dữ liệu tự thu. Tầm phủ LoRa mới đo ở vài điểm.

## Chạy thử server + web từ thư mục này

```powershell
cd F:\SafeWear\code-bao-ve\server
F:\SafeWear\.venv\Scripts\python.exe -m safewear.app --demo --port 8000
```

Sau đó mở `http://127.0.0.1:8000`. Với `--demo` web hiện nhãn dữ liệu giả lập. Dùng phần cứng thật thì thay `--demo` bằng `--serial COM7`.
