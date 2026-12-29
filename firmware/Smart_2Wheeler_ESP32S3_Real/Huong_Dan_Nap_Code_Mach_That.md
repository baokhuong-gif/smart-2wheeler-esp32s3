# Hướng dẫn nối dây & nạp code mạch thật — `Smart_2Wheeler_ESP32S3_Real`

File code chính (mở bằng Arduino IDE): [Smart_2Wheeler_ESP32S3_Real.ino](Smart_2Wheeler_ESP32S3_Real.ino)

---

## 1. Bảng nối chân thực tế (`ESP32-S3-DevKitC-1 N16R8`)

> **An toàn phần cứng:** Đã dời Nút Đỏ `BTN_CANCEL` từ `GPIO 48` (dính LED RGB onboard) sang **`GPIO 38`** và né toàn bộ chân `GPIO 35–37` (PSRAM), `19–20` (USB), `0/3/45/46` (Strapping), `43–44` (UART0).

| Module / Linh kiện | Chân trên module | Nối vào `ESP32-S3` | Nguồn cấp | Ghi chú |
| --- | --- | --- | --- | --- |
| **TFT `ILI9341` 2.4"/2.8"** *(SPI3)* | `CS` / `SDI(MOSI)` / `SCK` / `DC` / `RESET` / `LED` | `GPIO 10` / `11` / `12` / `13` / `14` / `4` | **`5V`** (hoặc `3V3` nếu đã nối tắt `J1`), `GND` | `SDO(MISO)` không cần nối |
| **NFC `MFRC522`** *(SPI2)* | `SDA(SS)` / `SCK` / `MOSI` / `MISO` / `RST` | `GPIO 15` / `7` / `16` / `17` / `18` | **CHỈ `3V3`** + `GND` | **Tuyệt đối không cấp 5V!** |
| **`MPU-6050` (GY-521)** *(I2C)* | `SDA` / `SCL` / `AD0` | `GPIO 8` / `9` / `GND` | **`3V3`** + `GND` | Địa chỉ `0x68` |
| **`AHT20 + BMP280`** *(I2C)* | `SDA` / `SCL` | `GPIO 8` / `9` | **`3V3`** + `GND` | Địa chỉ `0x38` & `0x76`/`0x77` |
| **`BH1750` (GY-302)** *(I2C)* | `SDA` / `SCL` / `ADDR` | `GPIO 8` / `9` / `GND` | **`3V3`** + `GND` | Địa chỉ `0x23` |
| **`PIR HC-SR501`** | `OUT` | `GPIO 6` | **`5V`** + `GND` | `OUT` xuất mức 3.3V an toàn |
| **LED Đỏ cảnh báo** | Anode (`+`) qua `R 220Ω` | `GPIO 1` | Cathode → `GND` | Báo SOS / chống trộm / thẻ lạ |
| **LED Đèn pha 1 & 2** | Anode (`+`) qua `R 220Ω` mỗi bóng | `GPIO 2` & `GPIO 5` | Cathode → `GND` | Tự bật khi tối / sương mù |
| **Còi Buzzer** | Chân điều khiển | `GPIO 21` | Qua `R 1kΩ` + `NPN 2N2222/S8050` + `1N4148` | Chỉnh `USE_ACTIVE_BUZZER` trong code |
| **Nút Đen (Tab + Bật/Tắt xe)** | 1 chân → GPIO, 1 chân → GND | `GPIO 47` | `GND` | **Bấm nhanh:** đổi 3 Tab \| **Nhấn giữ 2.5s:** Bật/Tắt xe (`INPUT_PULLUP`) |
| **Nút Đỏ (Hủy SOS)** | 1 chân → GPIO, 1 chân → GND | `GPIO 38` | `GND` | Chỉ hủy/tắt SOS xe ngã (`INPUT_PULLUP`) |

---

## 2. Cài đặt Arduino IDE & 7 thư viện cần thiết

### Bước 1: Cài gói board ESP32
- Trong Arduino IDE → `File → Preferences` → dán vào *Additional Boards Manager URLs*:
  `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
- Mở **Boards Manager** → tìm **`esp32`** (by *Espressif Systems*) → **Install**.

### Bước 2: Cài đúng 7 thư viện trong Library Manager (`Ctrl + Shift + I`)
1. **`Adafruit GFX Library`** *(by Adafruit)*
2. **`Adafruit ILI9341`** *(by Adafruit)*
3. **`Adafruit MPU6050`** *(by Adafruit)*
4. **`Adafruit AHTX0`** *(by Adafruit)*
5. **`Adafruit BMP280 Library`** *(by Adafruit)*
6. **`BH1750`** *(by Christopher Laws)*
7. **`MFRC522`** *(by GithubCommunity)*

*(Khi hỏi cài thư viện phụ thuộc như `Adafruit BusIO` / `Adafruit Unified Sensor`, chọn **Install All**.)*

### Bước 3: Chọn cấu hình Board chuẩn cho `ESP32-S3-DevKitC-1 (N16R8)`
Cắm **cáp USB Type-C truyền dữ liệu** vào cổng ghi chữ **`UART` / `COM`** trên bo, rồi chọn trong menu **Tools**:
- **Board:** `ESP32S3 Dev Module`
- **Flash Size:** `16MB (128Mb)`
- **PSRAM:** `OPI PSRAM`
- **Partition Scheme:** `Default 4MB with spiffs` (hoặc `16M Flash (3MB APP/9.9MB FATFS)`)
- **Port:** chọn đúng cổng `COMx` mới xuất hiện (nếu không hiện COM, cài driver `CH340` / `CP210x`).

---

## 3. Các bước kiểm tra lần nạp đầu tiên (rất quan trọng!)

1. **Mở Serial Monitor (`115200 baud`) ngay sau khi nạp:**
   - Code tích hợp sẵn **I2C Scanner**, sẽ in ngay danh sách 4 địa chỉ I2C tìm thấy:
     - `0x23` (`BH1750`)
     - `0x38` (`AHT20`)
     - `0x68` (`MPU-6050`)
     - `0x76` hoặc `0x77` (`BMP280`)
   - Nếu thiếu địa chỉ nào → kiểm tra lại mối hàn header hoặc dây `SDA (8)` / `SCL (9)` / `3V3` của đúng module đó.
2. **Đăng ký thẻ NFC chủ xe thật của bạn:**
   - Quẹt thẻ trắng / móc khóa xanh của bạn vào `MFRC522` → Serial Monitor sẽ in sẵn dòng dạng:
     `[NFC] Dong copy-paste lam OWNER_UID_1: {0xA3, 0x1F, 0x92, 0x0B};`
   - Copy cụm `{...}` đó dán thay vào mảng `OWNER_UID_1[]` trong file `.ino` rồi bấm **Upload** lại là thẻ của bạn thành thẻ chủ xe!
3. **Kiểm tra loại còi chíp:**
   - Nếu cấp nguồn thấy còi chỉ kêu *tạch tạch* thay vì hú to → đổi dòng `USE_ACTIVE_BUZZER = true;` thành **`false`** (vì bạn mua còi xung thụ động).
4. **Mẹo test nhanh trên bàn (không phải đợi lâu):**
   - Tạm đổi `PIR_WARMUP_MS = 5000;` (thay vì `45000`) và `SOS_DURATION_SEC = 10;` (thay vì `60`). Khi xong báo cáo nhớ trả lại giá trị gốc!
5. **Bật gửi cảnh báo SOS qua Telegram (tùy chọn sau này):**
   - Đổi `#define ENABLE_TELEGRAM_SOS 0` → `1` và điền `WIFI_SSID`, `WIFI_PASS`, `TG_BOT_TOKEN`, `TG_CHAT_ID` (không cần cài thêm thư viện ngoài).
