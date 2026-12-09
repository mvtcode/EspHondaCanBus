# EspHondaCanBus

Thư viện Arduino / PlatformIO chuyên dụng cho **ESP32 / ESP32-C3 / ESP32-S3** để giao tiếp với **CAN Bus** thông qua bộ điều khiển **TWAI** tích hợp và IC thu phát **SN65HVD230 (3.3V)**, kết hợp truyền dữ liệu RAW không dây qua **ESP-NOW (Channel 2)**.

Thư viện áp dụng mô hình **Wireless CAN RAW Bridge** (đồng bộ kiến trúc với `EspHondaKLine`): Node đọc (ESP32-C3 Super Mini) chạy ở xung nhịp 80MHz, đóng gói nguyên vẹn từng khung tin CAN thô (`CanPacket`) phát broadcast qua ESP-NOW sang Node Dashboard để ghi log, phân tích CAN ID và giải mã hiển thị.

---

## Tính năng nổi bật

- **ESP-IDF TWAI Driver (Hardware CAN 2.0A / 2.0B):**
  - Hỗ trợ cả Standard ID (11-bit) và Extended ID (29-bit), cấu hình bitrate linh hoạt (`125 / 250 / 500 / 1000 kbps`, mặc định **500 kbps**).
  - Hỗ trợ chế độ **`LISTEN_ONLY`** (nghe lén thụ động không chèn ACK/gây nhiễu bus xe — mặc định an toàn) và **`NORMAL`** (cho phép gửi khung CAN 2 chiều).
- **Chịu lỗi & Tự phục hồi không chặn (Non-blocking Self-Healing):**
  - Giám sát liên tục TWAI alerts và bộ đếm lỗi (`TX/RX Error Counter`, `RX Missed`, `Bus Error`).
  - Khi rơi vào trạng thái `BUS_OFF`, tự động kích hoạt `twai_initiate_recovery()` và `twai_start()` lại theo chu kỳ non-blocking mà không làm treo ESP32.
- **ESP-NOW Channel 2 (Tách biệt khỏi K-Line Channel 1):**
  - Khóa mặc định ở **Channel 2** (`CAN_ESPNOW_DEFAULT_CHANNEL = 2`), không xung đột kênh với hệ thống K-Line chạy ở Channel 1.
  - Queue-safe RX: callback nhận ESP-NOW đẩy gói vào FreeRTOS Queue (32 slot), xử lý an toàn qua `espNow.update()` trong vòng lặp chính.
- **Quản lý tài nguyên RAII:**
  - Tự động giải phóng TWAI driver (`twai_driver_uninstall()`) và ESP-NOW/FreeRTOS Queue trong destructor.

---

## Sơ đồ kết nối phần cứng (ESP32-C3 Super Mini + SN65HVD230)

| Chân SN65HVD230 | Tín hiệu | Kết nối ESP32-C3 / Xe | Ghi chú kỹ thuật |
| :--- | :--- | :--- | :--- |
| **Pin 1 (D / CTX)** | TXD Input | **GPIO 5** (`PIN_CAN_TX`) | Nối từ chân TX TWAI của ESP32-C3 |
| **Pin 4 (R / CRX)** | RXD Output | **GPIO 4** (`PIN_CAN_RX`) | Nối tới chân RX TWAI của ESP32-C3 |
| **Pin 3 (VCC)** | Nguồn 3.3V | **ESP32 3V3** | SN65HVD230 chạy chuẩn 3.3V (không cấp 5V) |
| **Pin 2 (GND)** | Mass | **GND chung** | Nối chung Mass |
| **Pin 8 (Rs)** | Slope Control | **GND** (hoặc 10kΩ -> GND) | High-speed mode |
| **Pin 7 / 6 (CANH/L)** | Đường Bus | **CAN_H / CAN_L** | Chỉ gắn trở 120Ω nếu bus test chưa có trở đầu cuối |

---

## Cấu trúc gói tin ESP-NOW (`CanPacket` - 25 bytes)

```cpp
struct CanPacket {
    uint8_t  magic;          // 0xC5 (CAN_PACKET_MAGIC)
    uint8_t  type;           // HEARTBEAT_STATUS (0x01), RAW_CAN_FRAME (0x02), SEND_RAW_CAN (0x10), CMD_ACK (0x11)
    uint8_t  busState;       // STOPPED, RUNNING, BUS_OFF, RECOVERING, ERROR
    uint8_t  flags;          // Bitmask: CAN_FLAG_EXTD, CAN_FLAG_RTR, CAN_FLAG_LISTEN
    uint32_t canId;          // CAN ID (11-bit hoặc 29-bit)
    uint8_t  dlc;            // Chiều dài payload (0 - 8 bytes)
    uint8_t  data[8];        // Payload RAW
    uint32_t seq;            // Số thứ tự gói tin
    uint32_t timestampMs;    // Timestamp (millis) tại Reader
};
```

---

## Hướng dẫn sử dụng nhanh

Xem thư mục [examples/](examples/) để biết các ví dụ đầy đủ:
- `01_CanBusHardwareTest`: Test phần cứng ESP32-C3 + SN65HVD230 đọc CAN RAW ra Serial.
- `02_CanReaderEspNow`: Node Reader đọc CAN Bus và phát ESP-NOW RAW trên Channel 2.
- `03_CanDashboardReceiver`: Node Dashboard nhận gói RAW từ ESP-NOW Channel 2 và in ra Serial.

---

## Tác giả & Giấy phép

- **Tác giả:** [mvtcode](https://github.com/mvtcode)
- **Repository:** https://github.com/mvtcode/EspHondaCanBus
- **Giấy phép:** MIT License
