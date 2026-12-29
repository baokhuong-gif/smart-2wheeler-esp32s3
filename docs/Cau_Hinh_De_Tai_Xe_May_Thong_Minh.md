# Cấu hình Đề tài: Hệ thống hỗ trợ an toàn, điều hướng và giám sát thông minh cho xe máy

- **Cập nhật lần cuối:** 2026-12-22
- **Đối tượng / quy mô:** Mô hình phần cứng sinh viên năm 2 (dạng mô hình để bàn bằng tấm Formex 5mm, khoang mạch hở dễ trình diễn)
- **Nguồn đoạn chat gốc (Gemini):** [Đề tài điện tử thông minh](https://share.gemini.google/0WUl2NNH4h37) (link canonical trên trang: https://share.gemini.google/uqX58lJtoYSF — tạo 15/12/2026, đăng 22/12/2026)

---

## 0. Sơ đồ, hướng dẫn Proteus, Mô phỏng Wokwi & Code nạp mạch thật

- Sơ đồ nguyên lý (bản cơ bản 10 linh kiện): [PNG](../schematic/So_Do_Nguyen_Ly_Xe_May_ESP32S3.png) | [SVG](../schematic/So_Do_Nguyen_Ly_Xe_May_ESP32S3.svg)
- Hướng dẫn vẽ trên Proteus (bản cơ bản 10 linh kiện): [Huong_Dan_Ve_Mach_Proteus_ESP32S3.md](Huong_Dan_Ve_Mach_Proteus_ESP32S3.md)
- Dự án mô phỏng Wokwi (bản cơ bản, đã biên dịch & chạy thử thành công trên `wokwi.com`): [README_Wokwi.md](../wokwi/README_Wokwi.md) | [diagram.json](../wokwi/diagram.json) | [sketch.ino](../wokwi/sketch.ino) | [libraries.txt](../wokwi/libraries.txt) | [Ảnh chạy thử](../wokwi/Wokwi_Demo_Screenshot.png)
- **Code nạp mạch thật (bản nâng cấp `SMART 2-WHEELER V5`: `ILI9341` + `MFRC522` + `PIR HC-SR501` + `MPU-6050` + `AHT20+BMP280` + `BH1750`, chạy Offline + tùy chọn bật Telegram SOS):** [Smart_2Wheeler_ESP32S3_Real.ino](../firmware/Smart_2Wheeler_ESP32S3_Real/Smart_2Wheeler_ESP32S3_Real.ino) | [Hướng dẫn nối dây & nạp code](../firmware/Smart_2Wheeler_ESP32S3_Real/Huong_Dan_Nap_Code_Mach_That.md)
- **Thiết kế mô hình xe máy bằng bìa Formex 5mm (2 tấm A3, `320×86×225 mm`):** [Bản vẽ tổng thể PNG](../formex/Ban_Ve_Thiet_Ke_Xe_May_Formex.png) | [Bản cắt 2 tấm A3 PNG](../formex/Ban_Cat_Formex_5mm_2_Tam_A3.png) | [Rập 1:1 Tấm 1 SVG](../formex/Tam_A3_1_Khung_Than_1to1.svg) | [Rập 1:1 Tấm 2 SVG](../formex/Tam_A3_2_San_Banh_PhuKien_1to1.svg) | [Xem 3D tương tác HTML](../formex/Xem_Mo_Hinh_3D_Xe_May_Formex.html) | [Hướng dẫn làm mô hình](../formex/Huong_Dan_Lam_Mo_Hinh_Xe_May_Formex.md)
- **Phân chân bản mạch thật V5 (`ESP32-S3-DevKitC-1 N16R8`):** TFT `ILI9341` (SPI3): `CS=10`, `MOSI=11`, `SCK=12`, `DC=13`, `RST=14`, `BL=4` | NFC `MFRC522` (SPI2, **3.3V**): `SS=15`, `SCK=7`, `MOSI=16`, `MISO=17`, `RST=18` | I2C (`MPU-6050` + `AHT20+BMP280` + `BH1750`, **3.3V**): `SDA=8`, `SCL=9` | `PIR HC-SR501` (**5V**): `OUT=6` | `LED Đỏ=1`, `LED Pha=2, 5`, `Buzzer=21` | Nút Đen `MODE/PAGE=47`, Nút Đỏ `CANCEL SOS=38` (đã dời khỏi `GPIO 48` LED RGB).

## 1. Danh sách linh kiện đã chốt (theo 10 ảnh đã gửi)

| STT | Phân loại | Tên linh kiện / Vật tư | Thông số / Ghi chú từ ảnh | Shop | Giá thấy trên ảnh |
| --- | --- | --- | --- | --- | --- |
| 1 | **XLTT** | **ESP32-S3-DevKitC-1** | `ESP32-S3-WROOM-1`, **16MB Flash / 8MB PSRAM** (N16R8), Wi-Fi 2.4GHz, ghi chú *"Add antenna interface"*, 2 cổng USB-C. 2 phân loại có sẵn | SAMIORB | *(không hiện)* |
| 2 | **Hiển thị (CH)** | **Màn hình TFT SPI 2.4 / 2.8 inch** | `240×320`, giao tiếp **SPI**, `5V / 3.3V`, driver **`ILI9341` / `ST7789V`** (6 phân loại có sẵn) | FEIYANG | *(không hiện)* |
| 3 | **Cảm biến** | **MPU-6050 (GY-521)** | Gia tốc kế 3 trục + con quay hồi chuyển 3 trục, **I2C** (`SCL`, `SDA`), `3.3–5V`, kèm header rời chưa hàn | Mô Hình STEM | *(không hiện)* |
| 4 | **Cảm biến** | **AHT20 + BMP280** | Nhiệt độ, độ ẩm & áp suất không khí, **I2C** (`SCL`, `GND`, `SDA`, `VDD`), kèm header 4 chân rời chưa hàn | Mô Hình STEM | *(không hiện)* |
| 5 | **Cảm biến** | **BH1750 (GY-302)** | Cảm biến cường độ ánh sáng (Lux), **I2C**, kèm header 5 chân rời chưa hàn | Lập Trình Nhúng A-Z `[G60]` | *(không hiện)* |
| 6 | **Chấp hành (CH)** | **Còi chíp / Buzzer Còi Xung 12×9.5 mm** | 3 phân loại: **`3V` / `5V` / `12V`** | *(không rõ tên shop)* | `11.900đ` |
| 7 | **Điều khiển** | **Nút nhấn 2 chân 6×6×5 mm** | Túi 10 cái, nút nhấn nhả / reset | Bán Buôn Linh Kiện (META) | `12.214đ` |
| 8 | **Chấp hành (CH)** | **Combo 20 LED phủ màu 3mm / 5mm** | Đỏ, Xanh lá, Xanh dương, Vàng, Trắng, Cam | Điện Tử MTU | `12.469đ` |
| 9 | **Lắp ráp** | **Test Board MB-102** | Breadboard 830 lỗ | Mô Hình STEM | *(không hiện)* |
| 10 | **Lắp ráp** | **Combo dây Dupont 20 cm** | Tép 40 sợi, đủ 3 loại: Đực–Đực, Cái–Cái, Đực–Cái | Mô Hình STEM | *(không hiện)* |

---

## 2. Chức năng cốt lõi & logic hoạt động

- **Giám sát góc nghiêng & phát hiện té ngã (`MPU-6050`):** Đo góc nghiêng thân xe và chấn động va chạm; khi vượt ngưỡng té ngã (ví dụ góc nghiêng > 60° kèm gia tốc đột ngột), kích hoạt đếm ngược **10 giây** kèm còi cảnh báo.
- **Hủy báo động giả (`Nút nhấn`):** Nếu chỉ vô tình đổ xe nhẹ, người dùng bấm nút hủy trong 10 giây; quá 10 giây chưa hủy thì gửi cảnh báo SOS qua Wi-Fi (`Telegram` / `Blynk`).
- **Tự động đèn pha (`BH1750` + `LED`):** Đo cường độ ánh sáng môi trường (Lux), trời tối/che cảm biến thì tự bật LED mô phỏng đèn pha. *(Lưu ý: `BH1750` chỉ đo ánh sáng, KHÔNG có chức năng GPS hay đo tốc độ.)*
- **Giám sát môi trường & độ cao (`AHT20 + BMP280`):** Đo nhiệt độ, độ ẩm không khí và áp suất khí quyển (có thể ước lượng thay đổi độ cao khi lên dốc/đèo).
- **Hiển thị trực quan (`TFT SPI 2.4"/2.8"`):** Hiển thị thông số tốc độ (nếu có GPS), góc nghiêng, nhiệt độ/độ ẩm/áp suất, cường độ sáng và trạng thái cảnh báo SOS.
- **Định vị & tốc độ (`GPS NEO-6M` — chưa có trong 10 ảnh):** Nếu bổ sung module này qua UART thì có thể lấy tọa độ gửi link Google Maps khi té ngã và hiển thị tốc độ km/h.

---

## 3. Thay đổi so với bản cũ trong đoạn chat Gemini

| Hạng mục | Bản cũ (chat Gemini lượt 12) | Bản mới (theo 10 ảnh) |
| --- | --- | --- |
| Vi điều khiển (XLTT) | `ESP32-WROOM-32 DevKit V1` | **`ESP32-S3-DevKitC-1` (16MB Flash, 8MB PSRAM)** |
| Màn hình hiển thị | `OLED 0.96" SSD1306` (I2C) | **`TFT SPI 2.4"/2.8" 240×320` (`ILI9341` / `ST7789V`, SPI)** |
| Cảm biến nhiệt độ | `DS18B20` đầu dò inox (1-Wire, tới 125°C) | **`AHT20 + BMP280` (I2C, môi trường, tối đa 85°C)** |
| GPS NEO-6M | Có trong bảng cũ (`155.000đ`) | **Chưa có trong 10 ảnh** — cần xác nhận có mua thêm không |

> **Lưu ý:** Bảng phân chân cũ (`GPIO 21/22` I2C, `GPIO 4` 1-Wire, `GPIO 16/17` UART, `GPIO 25/26/27`) chỉ dành cho **`ESP32-WROOM-32`**, **KHÔNG dùng nguyên xi** cho **`ESP32-S3-DevKitC-1 (N16R8)`**.

---

## 4. Lưu ý kỹ thuật quan trọng khi thi công

1. **Chân GPIO của `ESP32-S3-DevKitC-1 (N16R8)`:**
   - Tránh **`GPIO 35, 36, 37`** (dành cho bộ nhớ Octal PSRAM 8MB).
   - Tránh **`GPIO 19, 20`** (dành cho USB D-/D+ của cổng Native USB).
   - Cẩn thận khi dùng `GPIO 0, 3, 45, 46` (strapping pins) và `GPIO 43, 44` (UART0 nạp/Serial log).
   - LED RGB tích hợp trên bo thường nối ở `GPIO 48` (hoặc `GPIO 38` tùy lô).
   - `ESP32-S3` hỗ trợ map lại chân cho I2C, SPI, UART khá linh hoạt.
   - Kiểm tra xem bản `"Add antenna interface"` có cần gắn anten ngoài IPEX hay dùng sẵn anten PCB.
2. **Bus I2C dùng chung 3 cảm biến (không trùng địa chỉ mặc định):**
   - `MPU-6050`: `0x68` (khi `AD0` nối GND)
   - `AHT20`: `0x38`
   - `BMP280`: `0x76` hoặc `0x77`
   - `BH1750`: `0x23` (khi `ADDR` nối GND hoặc để hở tùy bo)
3. **Giới hạn nhiệt của `AHT20 + BMP280`:**
   - Chỉ đo tối đa **85°C**, phù hợp đo môi trường / thử hơ ấm nhẹ; **không** ốp trực tiếp lên lốc máy nóng như `DS18B20`.
4. **Cắm `ESP32-S3` lên breadboard `MB-102`:**
   - Bo `ESP32-S3-DevKitC-1` khá rộng, có thể che hết lỗ cắm một bên trên breadboard đơn — nên dùng dây Dupont **Đực–Cái** nối trực tiếp từ chân bo ra testboard hoặc ghép 2 testboard.
5. **Còi chíp (Buzzer):**
   - Tên trên ảnh ghi *"Buzzer Còi Xung"* — cần kiểm tra là còi chủ động (Active, cấp DC kêu ngay) hay thụ động (Passive, cần phát xung PWM/`tone()`).
   - Nếu chọn bản **`5V`** nên kích qua transistor NPN (`S8050`/`2N2222`) + điện trở chân B; **không** nối trực tiếp còi **`12V`** vào chân GPIO `3.3V` của ESP32-S3.
6. **Phụ kiện cần kiểm tra bổ sung:**
   - Điện trở **`220Ω–330Ω`** hạn dòng cho LED.
   - Transistor NPN (nếu dùng còi `5V`).
   - **Cáp USB Type-C truyền dữ liệu** (không phải cáp chỉ sạc) để nạp code cho `ESP32-S3`.
   - **Tấm Formex 5mm** (khổ A3) + keo nến / dao rọc giấy để dựng mô hình.
   - **Mỏ hàn & thiếc hàn** cho 3 module cảm biến kèm header rời (`MPU-6050`, `AHT20 + BMP280`, `BH1750`).
   - **Module `GPS NEO-6M`** (nếu muốn giữ tính năng định vị GPS gửi Google Maps & đo tốc độ).

---

## 5. Thông tin còn cần chốt trước khi vẽ sơ đồ chân & viết code

- [ ] **Màn hình TFT:** Kích thước `2.4"` hay `2.8"`? Driver **`ILI9341`** hay **`ST7789V`**? Có cảm ứng (Touch `XPT2046`) không?
- [ ] **Còi chíp:** Đã chọn bản **`3V`**, **`5V`** hay **`12V`**? (Active hay Passive?)
- [ ] **`GPS NEO-6M`:** Có mua bổ sung không, hay tạm triển khai không GPS?
- [ ] **ESP32-S3-DevKitC-1:** Bản hàn sẵn chân hay tự hàn? Có gắn anten IPEX ngoài không?

---

## 6. Ghi chú lịch sử đề xuất từ đoạn chat Gemini

- Trong đoạn chat ban đầu, đã khảo sát 15 đề tài điện tử thông minh kinh phí dưới 1.000.000đ (≥ 3 cảm biến), lọc ra 5 đề tài ổn định nhất, sau đó chốt hướng **Hệ thống hỗ trợ an toàn, điều hướng và giám sát thông minh cho xe máy**.
- Dự trù mô hình dựng bằng Formex 5mm (~25×18×18 cm):
  - Mặt trước: 2 LED trắng làm đèn pha tự động.
  - Mặt đồng hồ: Màn hình (bản cũ OLED 0.96", bản mới nâng cấp thành TFT 2.4"/2.8").
  - Cụm tay lái: Nút nhấn `CANCEL` + còi Buzzer.
  - Khoang mạch hở phía sau: Testboard + ESP32-S3 + các cảm biến (`MPU-6050` dán phẳng tuyệt đối trùng trục dọc xe; `BH1750` hướng lên trên để dễ che tay test; `AHT20+BMP280` đặt thoáng đo môi trường; `GPS NEO-6M` nếu có thì đặt cao nhất hướng anten gốm lên trên).
