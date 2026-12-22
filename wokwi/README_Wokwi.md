# Mô phỏng trên Wokwi — Xe máy thông minh (`ESP32-S3-DevKitC-1`)

Thư mục này chứa trọn bộ file dự án Wokwi chạy được ngay cho mạch **ESP32-S3**:
- `diagram.json` — sơ đồ mạch & nối dây trên Wokwi
- `sketch.ino` — chương trình Arduino hoàn chỉnh
- `libraries.txt` — danh sách thư viện Wokwi tự tải

## Lưu ý khác biệt giữa Wokwi và mạch thật (Proteus)
- **Giữ nguyên 100% chân cốt lõi như sơ đồ Proteus:**
  - `TFT ILI9341` (SPI): `CS=10`, `MOSI=11`, `SCK=12`, `MISO=13`, `DC=5`, `RST=4`, `BL=6`
  - `MPU-6050` (I2C): `SDA=8`, `SCL=9`
  - `LED1/LED2` (đèn pha trắng): `GPIO1`, `GPIO2` (qua `220Ω`); `LED3` (đỏ SOS): `GPIO42` (qua `220Ω`)
  - `Buzzer`: `GPIO41` *(trên Wokwi nối trực tiếp để mô phỏng tiếng; trên mạch thật kích qua transistor `Q1 2N2222/S8050` + `R4 1kΩ` + `D1 1N4148` như sơ đồ Proteus)*
  - `Nút CANCEL`: `GPIO40`, `Nút MODE`: `GPIO39` (`INPUT_PULLUP`)
- **2 cảm biến thay thế tạm trên Wokwi** (do Wokwi không có sẵn `AHT20+BMP280` và `BH1750` trong thư viện mặc định):
  - `DHT22` (`GPIO15`) thay cho `AHT20 + BMP280` (để kéo thanh trượt test nhiệt độ/độ ẩm).
  - `Photoresistor LDR` (`GPIO7`) thay cho `BH1750` (để kéo thanh trượt test độ sáng Lux).
  - Cả 2 dùng chân riêng (`GPIO7`, `GPIO15`) nên không đụng bất kỳ chân nào của sơ đồ Proteus.

## Cách chạy trên Wokwi (`wokwi.com`)
1. Mở https://wokwi.com/projects/new/esp32-s3
2. Copy nội dung `diagram.json` dán vào tab **`diagram.json`**.
3. Chuyển sang tab **Library Manager** → thêm 5 thư viện trong `libraries.txt` (hoặc tạo tab `libraries.txt` và dán vào).
4. Copy nội dung `sketch.ino` dán vào tab **`sketch.ino`**, rồi bấm nút **Play (màu xanh)** để biên dịch & chạy mô phỏng.

## 4 kịch bản test trực tiếp khi mô phỏng đang chạy
1. **Test đèn pha tự động:** Bấm vào cảm biến ánh sáng (`ldr1`) → kéo thanh `Lux` xuống dưới `100` → 2 LED trắng (`PHA_L`, `PHA_R`) tự sáng và màn hình TFT báo `BAT (TOI)`.
2. **Test cảnh báo quá nhiệt:** Bấm vào cảm biến `dht1` → kéo `Temperature` lên trên `45°C` → LED đỏ nhấp nháy, còi kêu bíp, TFT hiện thanh cam `CANH BAO: QUA NHIET!`.
3. **Test phát hiện té ngã & hủy SOS:** Bấm vào `imu1` (`MPU-6050`) → kéo thanh gia tốc `Y` hoặc `X` lệch mạnh (góc nghiêng > 60°) → màn hình đếm ngược `TE NGA! SOS 10s`, còi hú, LED đỏ nháy. Bấm nút đỏ **`CANCEL`** để hủy, hoặc chờ hết 10 giây để xem `DA GUI CANH BAO SOS!`.
4. **Test chuyển trang màn hình:** Bấm nút xanh **`MODE`** để xem chi tiết trục `Ax/Ay/Az` và `Gx/Gy/Gz` của `MPU-6050`.
