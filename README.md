# Hệ thống Hỗ trợ An toàn, Điều hướng & Giám sát Thông minh cho Xe máy (`ESP32-S3`)

Đồ án mô hình phần cứng sinh viên năm 2 xây dựng trên **`ESP32-S3-DevKitC-1 (N16R8)`**, kết hợp **Sensor Fusion** (gộp dữ liệu đa cảm biến) gồm: khóa/mở NFC, chống trộm 2 cấp xác nhận kép, phát hiện té ngã & đếm ngược SOS, đèn pha tự động theo độ sáng / sương mù và cảnh báo vào cua đường trơn.

---

## Cấu trúc thư mục

| Đường dẫn | Nội dung |
| --- | --- |
| [`firmware/Smart_2Wheeler_ESP32S3_Real/`](firmware/Smart_2Wheeler_ESP32S3_Real/) | Code nạp mạch thật **`SMART 2-WHEELER V5`** (`.ino`) & [hướng dẫn nối dây / nạp code](firmware/Smart_2Wheeler_ESP32S3_Real/Huong_Dan_Nap_Code_Mach_That.md) |
| [`formex/`](formex/) | Thiết kế mô hình xe máy bìa Formex 5mm (2 tấm A3, rập in 1:1 SVG, viewer 3D HTML & [hướng dẫn cắt dán](formex/Huong_Dan_Lam_Mo_Hinh_Xe_May_Formex.md)) |
| [`wokwi/`](wokwi/) | Dự án mô phỏng trên Wokwi (`diagram.json`, `sketch.ino`, `libraries.txt`, `README_Wokwi.md`, ảnh chạy thử) |
| [`schematic/`](schematic/) | Sơ đồ nguyên lý kiểu Proteus (bản cơ bản 10 linh kiện: `.png` & `.svg`) |
| [`docs/`](docs/) | [Cấu hình đề tài & danh sách linh kiện](docs/Cau_Hinh_De_Tai_Xe_May_Thong_Minh.md) & [Hướng dẫn vẽ mạch Proteus 8](docs/Huong_Dan_Ve_Mach_Proteus_ESP32S3.md) |

---

## Liên kết mô phỏng Wokwi

- **Bản nâng cấp `xe máy final` (V5 — `MFRC522` + `PIR` + `MPU-6050` + `DHT22` + `LDR`):** https://wokwi.com/projects/484094825916212225
- **Bản cơ bản màn hình ngang (`ILI9341` + `MPU-6050` + `DHT22` + `LDR`):** https://wokwi.com/projects/484093406757471233

![Mô phỏng Wokwi](wokwi/Wokwi_Demo_Screenshot.png)

---

## Bảng phân chân bản mạch thật (`SMART 2-WHEELER V5` — Sơ đồ mạch nhóm)

> **An toàn phần cứng:** Đã tránh `GPIO 35–37` (Octal PSRAM), `GPIO 19–20` (USB), `GPIO 43–44` (UART0) và `GPIO 48` (LED RGB onboard).

| Nhóm / Linh kiện | Chân trên module | Chân `ESP32-S3` | Ghi chú kỹ thuật |
| --- | --- | --- | --- |
| **TFT `ILI9341` (`HSPI 4 MHz`, ngang `320×240`)** | `CS` / `MOSI` / `SCK` / `DC` / `RST` | `10` / `11` / `12` / `13` / `15` | `MISO` không nối (`-1`); `TFT_ROTATION = 1` (2 Tab `LAI XE` & `THONG SO`, đồng hồ độ nghiêng + thông số Lux `BH1750`); `VCC / LED / GND` nối `3.3V / GND` |
| **Bus I2C (`100 kHz`, timeout `50 ms`)** | `SDA` / `SCL` | `GPIO 8` / `GPIO 9` | Nối song song `MPU6050/6500` (`0x68` đọc thanh ghi trực tiếp), `BH1750` (`0x23`/`0x5C`), `AHT20` (`0x38`), `BMP280` (`0x76`/`0x77`) |
| **Đèn pha tự động** | `LED_YELLOW (+)` | `GPIO 4` | Điện trở `220Ω–330Ω` về `GND`; tắt cứng khi khóa xe / tắt máy |
| **Đèn cảnh báo** | `LED_RED (+)` | `GPIO 5` | Điện trở `220Ω–330Ω` về `GND`; báo chống trộm & SOS |
| **Còi báo động** | `BUZZER_PIN (+)` | `GPIO 6` | `USE_ACTIVE_BUZZER = false` (`tone()`/`noTone()`) |
| **Nút Đen (`BTN_PAGE`)** | 1 chân ↔ `GND` | `GPIO 16` | Bấm ngắn: đổi 2 Tab (`LAI XE` ↔ `THONG SO`) \| Giữ `1s`: Khóa/Mở & tắt báo động \| Giữ `3s` (`2.5s` bật): Bật/Tắt xe |
| **Nút Đỏ (`BTN_CANCEL`)** | 1 chân ↔ `GND` | `GPIO 17` | **CHỈ hủy / tắt SOS** (né `GPIO 48` LED RGB onboard) |
| **Nút `BOOT` onboard** | Có sẵn trên bo | `GPIO 0` | Điều khiển song song với Nút Đen để test/dự phòng |
| **Dự phòng `PIR / MH-B`** | `OUT` | `GPIO 7` | Đang tắt (`ENABLE_PIR = false`); tránh `GPIO 6` của còi |

---

## 4 thư viện Arduino IDE cần cài

1. `Adafruit GFX Library` *(by Adafruit)*
2. `Adafruit ILI9341` *(by Adafruit)*
3. `Adafruit AHTX0` *(by Adafruit)*
4. `Adafruit BMP280 Library` *(by Adafruit)*

*(MPU6050/MPU6500 và BH1750 đọc thanh ghi I2C trực tiếp trong code — không cần cài thêm thư viện ngoài và không kén `WHO_AM_I`.)*

**Cấu hình Board (`ESP32-S3-DevKitC-1 N16R8`):** `ESP32S3 Dev Module` · `Flash Size: 16MB (128Mb)` · `PSRAM: OPI PSRAM` · cắm cổng USB-C **`UART`**.

Chi tiết kiểm tra **I2C Scanner**, cách dùng 2 nút nhấn và tùy chọn bật **Telegram SOS** (`ENABLE_TELEGRAM_SOS 1`): xem [`firmware/Smart_2Wheeler_ESP32S3_Real/Huong_Dan_Nap_Code_Mach_That.md`](firmware/Smart_2Wheeler_ESP32S3_Real/Huong_Dan_Nap_Code_Mach_That.md).

---

## Thiết kế mô hình xe máy bìa Formex 5mm (2 tấm A3)

![Thiết kế mô hình Formex 5mm](formex/Ban_Ve_Thiet_Ke_Xe_May_Formex.png)

Chi tiết bản trải cắt 2 tấm A3, 2 file rập tỉ lệ thật `1:1` (`Tam_A3_1_Khung_Than_1to1.svg`, `Tam_A3_2_San_Banh_PhuKien_1to1.svg`), trình xem 3D tương tác (`Xem_Mo_Hinh_3D_Xe_May_Formex.html`) và hướng dẫn lắp ghép 6 bước: xem [`formex/Huong_Dan_Lam_Mo_Hinh_Xe_May_Formex.md`](formex/Huong_Dan_Lam_Mo_Hinh_Xe_May_Formex.md).

---

## Sơ đồ nguyên lý (bản cơ bản 10 linh kiện — kiểu Proteus)

![Sơ đồ nguyên lý](schematic/So_Do_Nguyen_Ly_Xe_May_ESP32S3.png)
