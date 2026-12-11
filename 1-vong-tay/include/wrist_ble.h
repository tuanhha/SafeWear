// ========================================================================
// TỔNG QUAN: gói BLE vòng tay gửi cho bo ngực (25 byte)
// Vòng tay KHÔNG kết nối BLE, chỉ "phát quảng bá" (advertise) mỗi 1 s; bo ngực quét và đọc.
// File này là "hợp đồng" chung giữa hai bên: tên các cờ trạng thái và vị trí từng byte.
// Vòng tay ghi theo bố cục này (advertise() trong 1-vong-tay/src/main.cpp),
// bo ngực đọc theo bố cục này (scanCallback() trong 2-bo-nguc/src/main.cpp).
// ========================================================================
#pragma once
#include <stdint.h>
enum : uint8_t {
  WRIST_HR_VALID = 1u << 0,
  WRIST_SPO2_VALID = 1u << 1,
  WRIST_PPG_FAULT = 1u << 2,  // MAX30102 không phản hồi
  WRIST_SENSOR_GAP = 1u << 3, // tràn FIFO / mẫu cũ / không có ngón tay
};
// Bố cục gói (byte): [0..1] FF FF, [2] 'H', [3] phiên bản, [4..5] số thứ tự gói, [6..7] HR x10,
// [8..9] SpO2 x100, [10..11] tuổi HR (ms), [12..13] tuổi SpO2 (ms), [14] cờ,
// [15..16] số mẫu PPG bị mất từ lúc khởi động (bão hòa), [17..18] mức DC của IR / 16.
// Mở rộng (2026-12-11), byte phiên bản vẫn là 1 để bộ nhận cũ (len >= 19) vẫn chạy;
// gói 25 byte có thêm bản tổng hợp 1 phút của vòng tay:
// [19..20] HR phút x10, [21..22] SpO2 phút x100 (65535 = không có),
// [23] tuổi HR phút (giây), [24] tuổi SpO2 phút (giây kể từ khi phút đó đóng, 255 = không có/quá cũ).
// Bộ nhận nhận biết bản tổng hợp qua độ dài gói.
static const uint8_t WRIST_ADV_LEN_V1 = 19;
static const uint8_t WRIST_ADV_LEN = 25;
static const uint8_t WRIST_ADV_VERSION = 1;
