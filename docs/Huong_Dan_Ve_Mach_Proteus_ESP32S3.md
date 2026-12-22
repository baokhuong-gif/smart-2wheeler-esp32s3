# Hướng dẫn vẽ mạch trên Proteus 8 - Xe máy thông minh (ESP32-S3)

Sơ đồ tham chiếu: [So_Do_Nguyen_Ly_Xe_May_ESP32S3.png](../schematic/So_Do_Nguyen_Ly_Xe_May_ESP32S3.png) ([.svg](../schematic/So_Do_Nguyen_Ly_Xe_May_ESP32S3.svg))

> **Lưu ý:** Proteus không có sẵn `ESP32-S3`, `MPU-6050 (GY-521)`, `AHT20+BMP280`, `BH1750` và TFT SPI dạng module. Trên Proteus bạn chỉ **vẽ sơ đồ nguyên lý / PCB**, không mô phỏng chạy code ESP32-S3. Muốn chạy thử code thì dùng Wokwi.

## 1. Bảng nối chân (pin-to-pin)

| Từ (ESP32-S3) | Đến | Ghi chú |
| --- | --- | --- |
| `3V3` | `VCC` MPU-6050, `VDD` AHT20+BMP280, `VCC` BH1750, `VCC` GPS (tùy chọn) | Cấp 3.3V cho cảm biến I2C |
| `5V` | `VCC` TFT, (+) Buzzer 5V | Còi 3V thì nối `3V3` |
| `GND` | GND tất cả module, `AD0` MPU-6050, `ADDR` BH1750, cực âm LED, E của Q1, SW1/SW2 | GND chung |
| `GPIO8` | `SDA` của MPU-6050, AHT20+BMP280, BH1750 | I2C SDA |
| `GPIO9` | `SCL` của MPU-6050, AHT20+BMP280, BH1750 | I2C SCL |
| `GPIO10` | TFT `CS` | SPI |
| `GPIO11` | TFT `SDI (MOSI)` | SPI |
| `GPIO12` | TFT `SCK` | SPI |
| `GPIO13` | TFT `SDO (MISO)` | SPI |
| `GPIO5` | TFT `DC/RS` | SPI |
| `GPIO4` | TFT `RESET` | SPI |
| `GPIO6` | TFT `LED (BL)` | Đèn nền |
| `GPIO1` | `R1 220Ω` → `LED1` (trắng) → GND | Đèn pha trái |
| `GPIO2` | `R2 220Ω` → `LED2` (trắng) → GND | Đèn pha phải |
| `GPIO42` | `R3 220Ω` → `LED3` (đỏ) → GND | Cảnh báo SOS |
| `GPIO41` | `R4 1kΩ` → B của `Q1` (2N2222/S8050) | Kích còi |
| (Q1) | E → GND; C → cực (-) `LS1`; (+) `LS1` → `5V`; `D1 1N4148` song song LS1 (catot về +5V, anot về C) | |
| `GPIO40` | `SW1` (CANCEL SOS) → GND | `INPUT_PULLUP` |
| `GPIO39` | `SW2` (MODE) → GND | `INPUT_PULLUP`, tùy chọn |
| `GPIO17` (TX1) | GPS `RX` | Tùy chọn |
| `GPIO18` (RX1) | GPS `TX` | Tùy chọn |

Chân **không dùng**: `GPIO35-37` (PSRAM), `GPIO19-20` (USB), `GPIO0/3/45/46` (strapping), `GPIO43-44` (UART0), `GPIO48` (LED RGB).

## 2. Linh kiện có sẵn trong thư viện Proteus (nhấn `P` để chọn)

| Linh kiện | Từ khóa tìm | SL | Chi tiết theo sơ đồ |
| --- | --- | --- | --- |
| Điện trở | `RES` | **4** | `R1`, `R2`, `R3` = 220Ω (3 cái); `R4` = 1kΩ (1 cái) |
| LED trắng | `LED-WHITE` | **2** | `LED1`, `LED2` (đèn pha trái/phải) |
| LED đỏ | `LED-RED` | **1** | `LED3` (cảnh báo SOS / quá nhiệt) |
| Nút nhấn | `BUTTON` | **2** | `SW1` (CANCEL SOS), `SW2` (MODE, tùy chọn; nếu bỏ thì chỉ cần 1) |
| Còi | `BUZZER` hoặc `SOUNDER` | **1** | `LS1` |
| Transistor NPN | `2N2222` (hoặc `BC547`) | **1** | `Q1` |
| Diode | `1N4148` | **1** | `D1` |
| Nguồn (Terminal Mode) | `POWER` | **9** | `+3V3` x5 (U1, U2, U3, U4, GPS); `+5V` x4 (U1 trái, U1 phải, TFT, LS1) |
| Đất (Terminal Mode) | `GROUND` | **15** | U1 x2, U2 x2 (GND + AD0), U3 x1, U4 x2 (GND + ADDR), TFT x1, GPS x1, LED x3, Q1 x1, SW x2 |
| Header chân (tùy chọn, thay `Make Device`) | `CONN-SIL4` | 1 (2 nếu vẽ GPS) | `AHT20+BMP280` (+ `J_GPS`) |
| | `CONN-SIL5` | 1 | `BH1750` |
| | `CONN-SIL8` | 1 | `MPU-6050` |
| | `CONN-SIL10` | 1 | `TFT SPI` |

## 3. Tạo 5 module tùy chỉnh (không có sẵn)

Cách nhanh nhất: dùng khối **Generic IC** hoặc **CONN-SIL** làm "module", rồi đặt tên chân đúng như dưới.

1. Vẽ hình chữ nhật bằng **2D Graphics Box Mode**, thêm chân bằng **Device Pins Mode** (đặt tên, chọn loại `Passive`/`Input`/`Output`/`Bidirectional`).
2. Chọn tất cả (khối + chân) → `Tools → Make Device` → đặt tên → `Next` → bỏ qua PCB package (chỉ vẽ sơ đồ) → `Finish`.
3. Dùng lại từ `P` bằng tên đã đặt.

| Module | Tên Device | SL | Chân (tên chính xác) |
| --- | --- | --- | --- |
| ESP32-S3-DevKitC-1 | `ESP32-S3-DevKitC-1` | 1 | `3V3`, `5V`, `GND`, `GPIO1`, `GPIO2`, `GPIO4`, `GPIO5`, `GPIO6`, `GPIO8`, `GPIO9`, `GPIO10`, `GPIO11`, `GPIO12`, `GPIO13`, `GPIO17`, `GPIO18`, `GPIO39`, `GPIO40`, `GPIO41`, `GPIO42` |
| TFT SPI 2.4"/2.8" | `TFT_SPI_240x320` | 1 | `VCC`, `GND`, `CS`, `RESET`, `DC`, `SDI`, `SCK`, `LED`, `SDO` |
| MPU-6050 | `GY-521_MPU6050` | 1 | `VCC`, `GND`, `SCL`, `SDA`, `AD0` (thêm `XDA`, `XCL`, `INT` nếu muốn) |
| AHT20 + BMP280 | `AHT20_BMP280` | 1 | `VDD`, `GND`, `SCL`, `SDA` |
| BH1750 | `GY-302_BH1750` | 1 | `VCC`, `GND`, `SCL`, `SDA`, `ADDR` |
| GPS NEO-6M (tùy chọn) | `GPS_NEO6M` | 0 hoặc 1 | `VCC`, `GND`, `RX`, `TX` |

## 4. Các bước vẽ

1. Tạo project mới → Schematic Capture. Chọn khổ giấy A3 (`System → Set Sheet Sizes`).
2. Đặt `U1` ở giữa, các module cảm biến/TFT bên trái, LED/còi/nút bên phải (giống hình tham chiếu).
3. Nối dây theo bảng mục 1. Bấm đúp vào dây hoặc dùng **Net Label** (phím `A`) đặt tên `SDA`, `SCL`, `MOSI`, `SCK`... cho gọn.
4. Đặt nhãn nguồn: `POWER` (`+3V3`, `+5V`) và `GROUND`.
5. Chạy `Tools → Electrical Rule Check` (ERC).

## 5. Checklist an toàn & ERC

- [ ] Cảm biến I2C cấp **3V3**, không cấp 5V.
- [ ] `AD0` (MPU-6050) và `ADDR` (BH1750) nối GND để địa chỉ là `0x68` và `0x23`.
- [ ] Mỗi LED có điện trở **220Ω**.
- [ ] Còi nối qua **Q1 + R4 1kΩ**, diode `D1` đúng chiều (catot về +5V).
- [ ] Không dùng các chân cấm ở mục 1.
- [ ] Tất cả GND nối chung.
- [ ] Không còn chân nào báo "unconnected" trong ERC (trừ chân `INT`, `XDA`, `XCL` không dùng).
- [ ] Khi lắp thật trên breadboard `MB-102`: `ESP32-S3` rộng, nên dùng dây Dupont đực-cái từ chân bo ra testboard; hàn header cho 3 module cảm biến trước khi cắm.
