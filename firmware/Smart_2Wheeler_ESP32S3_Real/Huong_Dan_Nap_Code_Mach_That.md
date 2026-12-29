# Hướng dẫn nối dây & nạp code mạch thật — `Smart_2Wheeler_ESP32S3_Real`

File code chính (mở bằng Arduino IDE): [Smart_2Wheeler_ESP32S3_Real.ino](Smart_2Wheeler_ESP32S3_Real.ino)

---

## 1. Bảng nối chân thực tế của nhóm (`ESP32-S3-DevKitC-1 N16R8`)

| Nhóm / Linh kiện | Chân trên module | Chân `ESP32-S3` | Ghi chú kỹ thuật |
| --- | --- | --- | --- |
| **TFT `ILI9341` (`HSPI 4 MHz`, ngang `320×240`)** | `CS` / `MOSI(SDI)` / `SCK` / `DC(RS)` / `RST` | `GPIO 10` / `11` / `12` / `13` / `15` | `MISO (SDO)` không nối (`-1`); `TFT_ROTATION = 1` (đổi `3` nếu lắp ngược 180°); `VCC / LED / GND` nối nguồn `3.3V / GND` *(kiểm tra jumper `3.3V/5V` trên mạch TFT)* |
| **Bus I2C chung (`100 kHz`, timeout `50 ms`)** | `SDA` / `SCL` | `GPIO 8` / `GPIO 9` | Nối song song cả 4 cảm biến I2C, nguồn `3.3V` / `GND` |
| ↳ **`MPU6050 / MPU6500`** | `VCC, GND, SDA, SCL` | `3.3V, GND, 8, 9` | Địa chỉ `0x68` (đọc thanh ghi trực tiếp, không kén `WHO_AM_I`) |
| ↳ **`BH1750` (Lux)** | `VCC, GND, SDA, SCL` | `3.3V, GND, 8, 9` | Tự quét `0x23` hoặc `0x5C` (đọc I2C trực tiếp) |
| ↳ **`AHT20` (Nhiệt / Ẩm)** | `VCC, GND, SDA, SCL` | `3.3V, GND, 8, 9` | Thư viện `Adafruit_AHTX0` (`Wire`) |
| ↳ **`BMP280` (Áp suất / Nhiệt)** | `VCC, GND, SDA, SCL` | `3.3V, GND, 8, 9` | Tự quét `0x76` hoặc `0x77` |
| **Đèn pha tự động** | `LED_YELLOW (+)` | `GPIO 4` | Nối tiếp điện trở `220Ω–330Ω` về `GND`; tắt cứng khi khóa xe / tắt máy |
| **Đèn cảnh báo** | `LED_RED (+)` | `GPIO 5` | Nối tiếp điện trở `220Ω–330Ω` về `GND`; báo chống trộm & SOS |
| **Còi báo động** | `BUZZER_PIN (+)` | `GPIO 6` | `USE_ACTIVE_BUZZER = false` (`tone()`/`noTone()`, an toàn cho còi thụ động, còi chủ động vẫn kêu) |
| **Nút Đen (`BTN_PAGE`)** | 1 chân / chéo góc ↔ `GND` | `GPIO 16` | `INPUT_PULLUP` nội: **Bấm ngắn (`<1s`):** đổi 2 Tab (`LAI XE` ↔ `THONG SO`) \| **Giữ `1s–3s` (thả):** Khóa/Mở & tắt báo động \| **Giữ `≥3s` (`2.5s` khi tắt):** Bật/Tắt xe |
| **Nút Đỏ (`BTN_CANCEL`)** | 1 chân / chéo góc ↔ `GND` | `GPIO 17` | `INPUT_PULLUP` nội: **CHỈ hủy / tắt SOS** (né `GPIO 48` LED RGB onboard) |
| **Nút `BOOT` onboard** | Có sẵn trên bo | `GPIO 0` | Điều khiển song song y hệt **Nút Đen** để test / dự phòng |
| **Dự phòng `PIR / MH-B`** | `OUT` | `GPIO 7` | Đang tắt (`ENABLE_PIR = false`); tránh `GPIO 6` của còi |

---

## 2. Cài đặt Arduino IDE & 4 thư viện cần thiết

*(Nhờ `MPU6050/MPU6500` và `BH1750` đọc thanh ghi I2C trực tiếp trong code, bạn chỉ cần cài đúng **4 thư viện** trong Library Manager `Ctrl + Shift + I`!)*

1. **`Adafruit GFX Library`** *(by Adafruit)*
2. **`Adafruit ILI9341`** *(by Adafruit)*
3. **`Adafruit AHTX0`** *(by Adafruit)*
4. **`Adafruit BMP280 Library`** *(by Adafruit)*

*(Khi hỏi cài thư viện phụ thuộc như `Adafruit BusIO` / `Adafruit Unified Sensor`, chọn **Install All**.)*

### Cấu hình Board trong menu `Tools` (`ESP32-S3-DevKitC-1 N16R8`)
Cắm **cáp USB Type-C truyền dữ liệu** vào cổng **`UART` / `COM`**, chọn:
- **Board:** `ESP32S3 Dev Module`
- **Flash Size:** `16MB (128Mb)`
- **PSRAM:** `OPI PSRAM`
- **USB CDC On Boot:** `Disabled` *(nếu cắm cổng `UART`)* hoặc `Enabled` *(nếu cắm cổng `USB` OTG)*
- **Port:** chọn cổng `COMx` tương ứng.

---

## 3. Cách sử dụng 2 nút (và nút `BOOT` dự phòng)

- **Nút Đen (`GPIO 16`) / Nút `BOOT` (`GPIO 0`):**
  - **Bấm nhanh (`< 1s`):** Chuyển đổi **2 Tab ngang `320×240`**:
    1. **`LAI XE`:** Đồng hồ đo độ nghiêng bán nguyệt **`-90°` đến `+90°`** (cập nhật mượt `10 Hz`, vùng đỏ cảnh báo ngã `55°–90°`, lưu góc nghiêng cực đại `MAX`, hiển thị độ dốc `DOC`), thẻ **cảm biến ánh sáng `BH1750` (Lux + thanh mức + trạng thái đèn pha)**, thẻ Nhiệt/Ẩm và trạng thái Khóa/SOS.
    2. **`THONG SO`:** Hàng trên gồm 3 thẻ **Nhiệt/Ẩm/Điểm sương**, **Ánh sáng `BH1750` (Lux + Đèn pha)**, **Áp suất/Độ cao tương đối**; hàng dưới là thẻ **Chống trộm** toàn chiều ngang (trạng thái khóa, lệch góc, thanh rung `0/4` và tình trạng 4 cảm biến I2C).
  - **Nhấn giữ `1s` (nghe 1 tiếng bíp nhỏ rồi thả ra trước `3s`):** **Khóa / Mở khóa chống trộm** (hoặc **tắt còi chống trộm** nếu đang hú).
  - **Nhấn giữ `3s` (không cần đợi thả, đang mở khóa & không SOS):** **Tắt xe (Standby)** — tắt đèn pha, tắt SOS, hiện `XE DA TAT MAY` trong 2.2s rồi tắt hiển thị màn hình (`ILI9341_DISPOFF`).
  - **Khi xe đang TẮT:** Nhấn giữ **`2.5s`** để **Bật lại xe** (`DA BAT XE!`).
- **Nút Đỏ (`GPIO 17`):** **CHỈ dùng để hủy đếm ngược / tắt còi SOS** khi xe ngã (không tắt được báo động chống trộm).

---

## 4. Kiểm tra lần nạp đầu tiên
1. Mở **Serial Monitor (`115200 baud`)** sau khi nạp → kiểm tra **I2C Scanner** báo đủ 4 thiết bị: `0x68` (`MPU6050/6500` kèm mã `WHO_AM_I`), `0x23`/`0x5C` (`BH1750`), `0x38` (`AHT20`), `0x76`/`0x77` (`BMP280`).
2. Nếu muốn test nhanh SOS không phải chờ 60 giây: đổi `SOS_DURATION_SEC = 10;`, test xong trả về `60`.
3. Khi nhóm gắn thêm `PIR` vào `GPIO 7`: chỉ cần đổi `ENABLE_PIR = true;` là tự chuyển sang chống trộm xác nhận kép `PIR + MPU`.
4. Muốn bật gửi cảnh báo SOS qua Telegram: đổi `#define ENABLE_TELEGRAM_SOS 0` → `1` và điền thông tin Wi-Fi / Bot.
