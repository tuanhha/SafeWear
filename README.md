# SafeWear: mã nguồn trình bày khi bảo vệ

Thư mục này chỉ chứa **mã đang chạy trên các bo và trên máy chủ**. Đã bỏ khỏi bản này:
- firmware thử nghiệm, công cụ đo, script huấn luyện, test, log và dữ liệu;
- chế độ thử ML (`SW_ML_TEST`), luật ngưỡng ngã cũ, và các biến thể gateway "wired"/HTTP/thu PPG thô (không nạp).

Chú thích trong code của nhóm đã dịch sang tiếng Việt và bỏ khối chú thích đầu file. Các file bên thứ ba (`algorithm_by_RF`, CMSIS `arm_biquad_cascade_df2T_f32.c`, `lora_sx1276`) giữ nguyên chú thích gốc và phần giấy phép.

Đầu mỗi file có khối **TỔNG QUAN** nói file làm gì. Trước các hàm chính có dòng bắt đầu bằng **►** giải thích hàm đó làm gì và theo các bước nào. Trong file bên thứ ba, các dòng này ghi rõ "[SafeWear]" vì là phần nhóm thêm vào. Muốn đọc nhanh, tìm "TỔNG QUAN" hoặc "►" bằng Ctrl+Shift+F.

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

## Các KHU quan trọng: đánh dấu ★★★ KHU trong code

Trước mỗi đoạn code quan trọng có một dòng chú thích dạng `★★★ KHU N4: ... ★★★`, kèm 1–2 dòng nói đoạn đó làm gì và
dữ liệu đi tiếp sang KHU nào. Trong VS Code bấm **Ctrl+Shift+F**, gõ `★★★ KHU` để thấy tất cả, hoặc gõ `KHU N4` để tới
thẳng một khu. Chữ cái đầu là nơi chạy: **V** vòng tay, **N** bo ngực, **R** relay, **G** gateway, **S** server/Pi, **W** web, **T** huấn luyện AI (chạy trên laptop).

Đường đi của dữ liệu: V1 → V2 → V3 → V4 ⟶ (BLE) ⟶ N2; N1 → N3/N4 → N5 → N7 → N8 ⟶ (LoRa) ⟶ R1 → R2 ⟶ G1 → G2 ⟶ (USB) ⟶ S1 → S2 → S3 → S4 → S5 → S6 ⟶ W1 → W2/W3.
Riêng phần AI: **N3** (đặc trưng) → **N4** (15 cây bỏ phiếu) → **N4b** (quyết định báo ngã) trên bo; **S5a/S5** (mô hình vận động) trên server.
Huấn luyện AI (thư mục `5-huan-luyen/`): T1 → T2 (thu, dán nhãn) → T3 → T4 (cửa sổ, đặc trưng) → T5 → T6 → T7 (train 15 cây, kiểm tra, xuất `fall_model.h` cho N4c); T8 (so với luật cũ); T9 → T10 (mô hình vận động cho S5).

| KHU | Làm gì | Vị trí |
|---|---|---|
| **V1** | Đọc cảm biến MAX30102 | [1-vong-tay/src/main.cpp:226](1-vong-tay/src/main.cpp:226) |
| **V2** | Tính nhịp tim và SpO2 | [1-vong-tay/src/main.cpp:401](1-vong-tay/src/main.cpp:401) |
| **V3** | Tổng hợp 1 phút | [1-vong-tay/src/main.cpp:353](1-vong-tay/src/main.cpp:353) |
| **V4** | Phát BLE sang bo ngực | [1-vong-tay/src/main.cpp:528](1-vong-tay/src/main.cpp:528) |
| **V5** | Hiện màn hình OLED | [1-vong-tay/src/main.cpp:701](1-vong-tay/src/main.cpp:701) |
| **N1** | Đọc IMU 50 lần/giây | [2-bo-nguc/src/main.cpp:183](2-bo-nguc/src/main.cpp:183) |
| **N2** | Nhận BLE từ vòng tay | [2-bo-nguc/src/main.cpp:251](2-bo-nguc/src/main.cpp:251) |
| **N3** | Tính 10 đặc trưng IMU (cửa sổ 5 s) | [2-bo-nguc/src/node_core.c:73](2-bo-nguc/src/node_core.c:73) |
| **N4** | AI ngã: tính 9 đặc trưng + hỏi 15 cây | [2-bo-nguc/src/main.cpp:712](2-bo-nguc/src/main.cpp:712) |
| **N4b** | AI ngã: ≥10/15 phiếu + nghiêng ≥70°, 2 lần liên tiếp → báo ngã | [2-bo-nguc/src/main.cpp:755](2-bo-nguc/src/main.cpp:755) |
| **N4c** | 15 cây quyết định (sinh tự động từ dữ liệu) | [2-bo-nguc/include/fall_model.h:10](2-bo-nguc/include/fall_model.h:10) |
| **N5** | Sự kiện cảnh báo (ngã / SOS / sinh hiệu) | [2-bo-nguc/src/main.cpp:464](2-bo-nguc/src/main.cpp:464) |
| **N6** | Ghép ngã + sinh hiệu → VITAL_ALERT | [2-bo-nguc/src/main.cpp:523](2-bo-nguc/src/main.cpp:523) |
| **N7** | Đóng gói snapshot 70 byte (mỗi 5 s) | [2-bo-nguc/src/main.cpp:563](2-bo-nguc/src/main.cpp:563) |
| **N8** | Gửi LoRa | [2-bo-nguc/src/main.cpp:383](2-bo-nguc/src/main.cpp:383) |
| **N9** | Vòng lặp chính bo ngực | [2-bo-nguc/src/main.cpp:826](2-bo-nguc/src/main.cpp:826) |
| **R1** | Relay nhận LoRa | [3-relay/src/main.c:129](3-relay/src/main.c:129) |
| **R2** | Relay phát lại | [3-relay/src/main.c:162](3-relay/src/main.c:162) |
| **G1** | Gateway nhận LoRa | [4-gateway/src/main.cpp:251](4-gateway/src/main.cpp:251) |
| **G2** | Gateway chuyển lên Pi qua USB | [4-gateway/src/main.cpp:167](4-gateway/src/main.cpp:167) |
| **S1** | Server đọc cổng USB của gateway | [server/safewear/service.py:342](server/safewear/service.py:342) |
| **S2** | Giải mã khung dữ liệu | [server/safewear/protocol.py:79](server/safewear/protocol.py:79) |
| **S3** | Server xử lý gói, tạo cảnh báo | [server/safewear/service.py:131](server/safewear/service.py:131) |
| **S4** | Cập nhật người đeo + gọi AI vận động | [server/safewear/service.py:197](server/safewear/service.py:197) |
| **S5a** | Công thức 10 đặc trưng (bản Python, dùng khi huấn luyện) | [server/safewear/ml.py:59](server/safewear/ml.py:59) |
| **S5** | Mô hình vận động (Random Forest 100 cây) | [server/safewear/ml.py:154](server/safewear/ml.py:154) |
| **S6** | Đẩy trạng thái lên web | [server/safewear/app.py:200](server/safewear/app.py:200) |
| **W1** | Web nhận dữ liệu thời gian thực | [web/app.js:123](web/app.js:123) |
| **W2** | Web vẽ thẻ người đeo | [web/app.js:36](web/app.js:36) |
| **W3** | Web bảng cảnh báo | [web/app.js:77](web/app.js:77) |
| **T1** | Bắt đầu phiên thu dữ liệu | [5-huan-luyen/chest_fall_collect.py:200](5-huan-luyen/chest_fall_collect.py:200) |
| **T2** | Nhận mẫu IMU và dán nhãn (nút SOS bắt đầu nhãn) | [5-huan-luyen/chest_fall_collect.py:125](5-huan-luyen/chest_fall_collect.py:125) |
| **T3** | Cắt cửa sổ 5 s, tính đặc trưng | [5-huan-luyen/chest_fall_ml.py:245](5-huan-luyen/chest_fall_ml.py:245) |
| **T4** | Đổi sang phương đứng (9 đặc trưng mô hình ngã) | [5-huan-luyen/chest_fall_ml.py:172](5-huan-luyen/chest_fall_ml.py:172) |
| **T5** | Huấn luyện mô hình ngã cho bo (15 cây, sâu 6) | [5-huan-luyen/export_fall_model_c.py:35](5-huan-luyen/export_fall_model_c.py:35) |
| **T6** | Kiểm tra chừa từng phiên, phát lại liên tục | [5-huan-luyen/export_fall_model_c.py:49](5-huan-luyen/export_fall_model_c.py:49) |
| **T7** | Xuất mô hình ra mã C `fall_model.h` | [5-huan-luyen/export_fall_model_c.py:83](5-huan-luyen/export_fall_model_c.py:83) |
| **T8** | Đánh giá ML so với luật ngưỡng cũ | [5-huan-luyen/train_chest_fall.py:51](5-huan-luyen/train_chest_fall.py:51) |
| **T9** | Đọc CSV cho mô hình vận động | [5-huan-luyen/train_model.py:29](5-huan-luyen/train_model.py:29) |
| **T10** | Huấn luyện mô hình vận động (100 cây, sâu 10) | [5-huan-luyen/train_model.py:117](5-huan-luyen/train_model.py:117) |

## Bản đồ thư mục: tìm gì ở đâu

Thư mục đánh số theo đường đi của dữ liệu: 1 → 2 → 3 → 4 → server → web. Trong mỗi thư mục firmware (quy ước PlatformIO):
- `src/`: code chạy thật. `main.cpp`/`main.c` là điểm bắt đầu, có `setup()` (khởi tạo một lần) và `loop()` (lặp mãi).
- `include/`: file `.h` khai báo hằng số, cấu trúc, hàm dùng chung. Một số `.h` chứa luôn thân hàm nhỏ.
- `platformio.ini`: chọn chip, framework, thư viện và cờ biên dịch. Muốn biết bo dùng thư viện gì thì xem file này.

| Muốn tìm | Mở file |
|---|---|
| **1-vong-tay** (ESP32-C3, đo HR/SpO2) | |
| Luồng chính: đọc cảm biến, hiện OLED, phát BLE | `1-vong-tay/src/main.cpp` |
| Tính SpO2/HR từ một cửa sổ 8 s, các cổng loại tín hiệu xấu | `1-vong-tay/src/spo2_measurement.c` (+ `.h`: ngưỡng, mã lý do) |
| Thuật toán gốc tự tương quan + công thức SpO2 (bên thứ ba, MIT) | `1-vong-tay/src/algorithm_by_RF.c` |
| Bám nhịp tim bằng phổ tần (Goertzel) | `1-vong-tay/include/hr_tracker_donor.c`, `src/hr_tracker_shared.c` |
| Bộ lọc thông dải 0,9–3 Hz | `1-vong-tay/src/ppg_bandpass.c` (dùng CMSIS `arm_biquad_cascade_df2T_f32.c`) |
| Tổng hợp 1 phút (trung vị, MAD) | `1-vong-tay/include/minute_summary.h` |
| Bố cục 25 byte gói BLE | `1-vong-tay/include/wrist_ble.h` |
| **2-bo-nguc** (nRF52840, trung tâm xử lý) | |
| Luồng chính: IMU, ML ngã, nút SOS, còi, BLE nhận vòng tay, LoRa gửi | `2-bo-nguc/src/main.cpp` |
| Đóng gói khung 70/20 byte, CRC, đặc trưng IMU, chống dội nút | `2-bo-nguc/src/node_core.c` (+ `include/node_core.h`) |
| Mô hình Random Forest 15 cây (sinh tự động) | `2-bo-nguc/include/fall_model.h` |
| **3-relay** (STM32 Blue Pill) | |
| Vòng lặp nhận/phát LoRa, watchdog | `3-relay/src/main.c` |
| Logic chuyển tiếp: kiểm khung, lọc trùng, hàng đợi | `3-relay/src/relay_core.c` |
| Driver Ra-02 (bên thứ ba, MIT) | `3-relay/src/lora_sx1276.c` |
| `node_core.c/.h` | bản sao y hệt của bo ngực, để relay kiểm CRC |
| **4-gateway** (ESP32) | |
| Nhận LoRa, đẩy JSON qua USB, còi, nhận lệnh ACK | `4-gateway/src/main.cpp` |
| Giải mã khung, sổ cảnh báo đang mở | `4-gateway/include/gateway_core.h` |
| **server/safewear** (Python FastAPI) | |
| Khởi động app, các đường dẫn API/WebSocket, bảo mật | `app.py` |
| Giải mã khung nhị phân, CRC | `protocol.py` |
| Xử lý từng khung, trạng thái người đeo, cảnh báo | `service.py` |
| Lưu SQLite | `storage.py` |
| Đăng nhập web | `access.py`, `login.py` |
| Nhận qua HTTP (gateway Wi-Fi, không dùng khi demo) | `http_ingest.py` |
| Phân loại vận động, huyết áp (thử nghiệm) | `ml.py`, `bp.py` |
| Dữ liệu mô phỏng (`--demo`) | `demo.py` |
| **web** | |
| Giao diện, logic hiển thị | `web/index.html`, `web/app.js`, `style.css`, `sentinel.css` |
| **Tài liệu** | |
| Đặc tả khung dữ liệu (byte nào là gì) | `tai-lieu/protocol-v1.md` |
| Giấy phép mã bên thứ ba | `tai-lieu/giay-phep/` |
| **5-huan-luyen** (Python, chạy trên laptop) | |
| Web thu dữ liệu có nhãn (cổng 8772) | `5-huan-luyen/chest_fall_collect.py` |
| Dùng chung: tư thế, đọc CSV, cửa sổ, đặc trưng, phương đứng | `5-huan-luyen/chest_fall_ml.py` |
| Train mô hình ngã 15 cây + xuất mã C cho bo | `5-huan-luyen/export_fall_model_c.py` |
| Đánh giá mô hình ngã, so với luật ngưỡng cũ | `5-huan-luyen/train_chest_fall.py` |
| Train mô hình vận động cho server | `5-huan-luyen/train_model.py` |
| **du-lieu** (dữ liệu đã thu) | |
| IMU tư thế có nhãn, nhịp tim so với LK87, tầm xa LoRa, báo cáo mô hình | `du-lieu/README.md` |

Mẹo tìm: trong VS Code bấm **Ctrl+Shift+F** để tìm trong toàn bộ thư mục (ví dụ `FALL_SUSPECT`, `VITAL_ALERT`); **Ctrl+P** gõ tên file để mở nhanh; trong một file bấm **Ctrl+Shift+O** để nhảy tới hàm.

## Lộ trình đọc code (theo đường đi của dữ liệu)

### 1. Vòng tay: [1-vong-tay/src/main.cpp](1-vong-tay/src/main.cpp)

| Bước | Hàm | Việc làm |
|---|---|---|
| Cấu hình cảm biến | `maxConfigure` (dòng 162) | MAX30102: dòng LED, trung bình 16 mẫu, 25 cặp đỏ/IR mỗi giây |
| Đọc FIFO | `ppgPoll` (234) | Đọc mẫu, phát hiện mất mẫu |
| Tính HR/SpO2 | `ppgCalculate` (411) → `sw_bench_spo2_poll` ([spo2_measurement.c:154](1-vong-tay/src/spo2_measurement.c)) | Cửa sổ 200 mẫu (8 s), lọc thông dải 0,9–3 Hz, thuật toán RF ([algorithm_by_RF.c](1-vong-tay/src/algorithm_by_RF.c)), cổng chất lượng |
| Tổng hợp 1 phút | `minuteService` (360), [minute_summary.h](1-vong-tay/include/minute_summary.h) | Median/MAD loại ngoại lai, ra số trung bình phút |
| Gửi BLE | `advertise` (533) | Gói 25 byte (định dạng ở [wrist_ble.h](1-vong-tay/include/wrist_ble.h)), đúng số đang hiện trên OLED kèm tuổi của số |
| Màn hình | `oledService` (705) | Vẽ từng trang để không chặn việc đọc FIFO |
| Vòng chính | `loop` (801) | Mỗi 20 ms đọc và tính; mỗi 1 s quảng bá BLE |

### 2. Bo ngực: [2-bo-nguc/src/main.cpp](2-bo-nguc/src/main.cpp) (trung tâm xử lý)

| Bước | Hàm | Việc làm |
|---|---|---|
| Đọc IMU 50 Hz | `imuRead` (186) | I²C mềm, thang ±8 g |
| Nhận số từ vòng tay | `scanCallback` (255) | Quét BLE, lấy gói của vòng tay |
| Phát hiện ngã bằng ML | `mlEvaluate` (719), `mlFallService` (759), [fall_model.h](2-bo-nguc/include/fall_model.h) | Mỗi 1 s lấy 5 s gần nhất, tính 9 đặc trưng rồi cho qua rừng ngẫu nhiên 15 cây. Báo ngã khi ≥10/15 phiếu trong 2 cửa sổ liên tiếp **và** người nghiêng ≥70° |
| Hợp nhất sinh hiệu | `vitalService` (530) | SpO2 <90 % hoặc HR <50 / >120 khi nằm yên 2 phút liền (SpO2 <85 % thì báo ngay), hoặc SpO2 <92 % / HR bất thường trong 3 phút sau ngã → `VITAL_ALERT` |
| Nút bấm | `sw_button_update` ([node_core.c:138](2-bo-nguc/src/node_core.c)), `demoFallButton` (432) | Giữ 1 s → SOS. Khi đang báo ngã: giữ 5 s → hủy, nhả trong 1–5 s → nâng lên SOS |
| Chuyển trạng thái | `eventTransition` (468) | Lưu flash (còn sau khi reset), kêu còi, đưa EVENT vào hàng gửi |
| Còi | `feedback` (298) | Kêu liên tục 0,5 s / 0,5 s đến khi giữ nút hủy |
| Đóng gói 5 s | `makeSnapshot` (567), `sw_encode_snapshot` ([node_core.c:45](2-bo-nguc/src/node_core.c)) | Khung SNAPSHOT 70 byte |
| Gửi LoRa | `transportService` (387), cấu hình `radio.begin` (334) | EVENT ưu tiên, phát tối đa 3 lần; tuân thủ thời gian nghỉ giữa các lần phát |
| Vòng chính | `loop` (834) | |

### 3. Relay: [3-relay/src/relay_core.c](3-relay/src/relay_core.c)

- `relay_receive` (dòng 68): kiểm CRC, độ dài, mã sự kiện; bỏ khung trùng.
- `relay_next` (100): chọn khung để phát lại, EVENT trước SNAPSHOT, cộng thời gian trễ vào tuổi dữ liệu.
- Phần cứng và watchdog nằm trong [main.c](3-relay/src/main.c), hàm `main` ở dòng 193.

### 4. Gateway: [4-gateway/src/main.cpp](4-gateway/src/main.cpp)

- `receiveRadio` (dòng 254): nhận khung LoRa, đo RSSI/SNR.
- `forwardFrame` (171): chuyển khung thành JSON và gửi qua USB.
- `handleCommand` (132): nhận lệnh tiếp nhận/xử lý cảnh báo từ server để tắt còi.
- Sổ cảnh báo (`AlarmBook`, lọc trùng): [gateway_core.h:232](4-gateway/include/gateway_core.h).

### 5. Server: [server/safewear](server/safewear)

| File | Vai trò |
|---|---|
| [protocol.py](server/safewear/protocol.py) | Giải mã khung, kiểm CRC (`decode_frame`, dòng 83) |
| [service.py](server/safewear/service.py) | `SerialSource` (346) đọc cổng COM của gateway; `ingest` (134) xử lý từng dòng; `_snapshot` (201) cập nhật trạng thái; `state` (263) dữ liệu cho web |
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

- **Ô "Mô hình nhận diện" trên web là gì?** Đây là mô hình phân loại vận động chạy trên server (`ml.py`), khác với mô hình ngã chạy trên bo ngực. Mô hình được huấn luyện ngày 2026-12-12 bằng dữ liệu IMU ở ngực đã gán nhãn: 3 người, 536 cửa sổ 5 s, nhãn rest/walking/running/fall/other. Kết quả trên người P04 (để riêng, không dùng khi huấn luyện, 57 cửa sổ): đúng 88 %. Khi kiểm tra chéo giữa P01 và P03 chỉ đúng 60-67 %, chạy và đi hay bị nhầm. Vì vậy web ghi "RF thử nghiệm", mô hình chỉ để hiển thị, **không** tạo hay đóng cảnh báo. File mô hình (`data/models/activity-v1-real.joblib`) không nằm trong thư mục này. Không có nó, web hiện "Chưa huấn luyện".
- **Huyết áp?** Đã bỏ khỏi web: chưa có số đo đối chiếu bằng máy có vòng bít để hiệu chuẩn cho từng người, nên không ước lượng. `bp.py` vẫn còn trong server nhưng luôn trả "chưa có mô hình".

## Chạy thử server + web từ thư mục này

```powershell
cd F:\SafeWear\code-bao-ve\server
F:\SafeWear\.venv\Scripts\python.exe -m safewear.app --demo --port 8000
```

Sau đó mở `http://127.0.0.1:8000`. Với `--demo` web hiện nhãn dữ liệu giả lập. Dùng phần cứng thật thì thay `--demo` bằng `--serial COM7`.
