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

## Bảng phân chân bản mạch thật (`SMART 2-WHEELER V5`)

> **An toàn phần cứng:** Đã tránh `GPIO 35–37` (Octal PSRAM), `GPIO 19–20` (USB), `GPIO 0/3/45/46` (Strapping), `GPIO 43–44` (UART0) và `GPIO 48` (LED RGB onboard).

| Module / Linh kiện | Chân trên module | Nối vào `ESP32-S3` | Nguồn cấp | Ghi chú |
| --- | --- | --- | --- | --- |
| **TFT `ILI9341` 2.4"/2.8"** *(SPI3)* | `CS` / `SDI(MOSI)` / `SCK` / `DC` / `RESET` / `LED` | `GPIO 10` / `11` / `12` / `13` / `14` / `4` | **`5V`** (hoặc `3V3` nếu nối tắt `J1`), `GND` | Dashboard 3 Tab RGB565 |
| **NFC `MFRC522`** *(SPI2)* | `SDA(SS)` / `SCK` / `MOSI` / `MISO` / `RST` | `GPIO 15` / `7` / `16` / `17` / `18` | **CHỈ `3V3`** + `GND` | Tuyệt đối không cấp `5V` |
| **`MPU-6050` (GY-521)** *(I2C)* | `SDA` / `SCL` / `AD0` | `GPIO 8` / `9` / `GND` | **`3V3`** + `GND` | Địa chỉ `0x68` (đọc 50 Hz) |
| **`AHT20 + BMP280`** *(I2C)* | `SDA` / `SCL` | `GPIO 8` / `9` | **`3V3`** + `GND` | `0x38` & `0x76`/`0x77` |
| **`BH1750` (GY-302)** *(I2C)* | `SDA` / `SCL` / `ADDR` | `GPIO 8` / `9` / `GND` | **`3V3`** + `GND` | Địa chỉ `0x23` |
| **`PIR HC-SR501`** | `OUT` | `GPIO 6` | **`5V`** + `GND` | `OUT` xuất mức `3.3V`, warm-up 45s |
| **LED Đỏ cảnh báo** | Anode (`+`) qua `R 220Ω` | `GPIO 1` | Cathode → `GND` | SOS / chống trộm / thẻ lạ |
| **LED Đèn pha 1 & 2** | Anode (`+`) qua `R 220Ω` | `GPIO 2` & `GPIO 5` | Cathode → `GND` | Tự bật khi tối / sương mù |
| **Còi Buzzer** | Chân điều khiển | `GPIO 21` | Qua `R 1kΩ` + `NPN 2N2222/S8050` + `1N4148` | Chỉnh `USE_ACTIVE_BUZZER` |
| **Nút Đen (Tab + Bật/Tắt xe)** | 1 chân → GPIO, 1 chân → GND | `GPIO 47` | `GND` | Bấm nhanh: đổi 3 Tab \| Giữ 2.5s: Bật/Tắt xe |
| **Nút Đỏ (Hủy SOS)** | 1 chân → GPIO, 1 chân → GND | `GPIO 38` | `GND` | Chỉ hủy/tắt SOS xe ngã (`INPUT_PULLUP`) |

---

## 7 thư viện Arduino IDE cần cài

1. `Adafruit GFX Library` *(by Adafruit)*
2. `Adafruit ILI9341` *(by Adafruit)*
3. `Adafruit MPU6050` *(by Adafruit)*
4. `Adafruit AHTX0` *(by Adafruit)*
5. `Adafruit BMP280 Library` *(by Adafruit)*
6. `BH1750` *(by Christopher Laws)*
7. `MFRC522` *(by GithubCommunity)*

**Cấu hình Board (`ESP32-S3-DevKitC-1 N16R8`):** `ESP32S3 Dev Module` · `Flash Size: 16MB (128Mb)` · `PSRAM: OPI PSRAM` · cắm cổng USB-C **`UART`**.

Chi tiết kiểm tra **I2C Scanner**, cách copy **UID thẻ NFC thật** và tùy chọn bật **Telegram SOS** (`ENABLE_TELEGRAM_SOS 1`): xem [`firmware/Smart_2Wheeler_ESP32S3_Real/Huong_Dan_Nap_Code_Mach_That.md`](firmware/Smart_2Wheeler_ESP32S3_Real/Huong_Dan_Nap_Code_Mach_That.md).

---

## Thiết kế mô hình xe máy bìa Formex 5mm (2 tấm A3)

![Thiết kế mô hình Formex 5mm](formex/Ban_Ve_Thiet_Ke_Xe_May_Formex.png)

Chi tiết bản trải cắt 2 tấm A3, 2 file rập tỉ lệ thật `1:1` (`Tam_A3_1_Khung_Than_1to1.svg`, `Tam_A3_2_San_Banh_PhuKien_1to1.svg`), trình xem 3D tương tác (`Xem_Mo_Hinh_3D_Xe_May_Formex.html`) và hướng dẫn lắp ghép 6 bước: xem [`formex/Huong_Dan_Lam_Mo_Hinh_Xe_May_Formex.md`](formex/Huong_Dan_Lam_Mo_Hinh_Xe_May_Formex.md).

---

## Sơ đồ nguyên lý (bản cơ bản 10 linh kiện — kiểu Proteus)

![Sơ đồ nguyên lý](schematic/So_Do_Nguyen_Ly_Xe_May_ESP32S3.png)
