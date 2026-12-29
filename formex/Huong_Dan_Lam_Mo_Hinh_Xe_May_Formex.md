# Hướng dẫn làm mô hình xe máy bằng bìa Formex 5mm (`SMART 2-WHEELER V5`)

Bộ thiết kế này được tính toán đúng kích thước thật để chứa trọn bộ phần cứng của code [`Smart_2Wheeler_ESP32S3_Real.ino`](../firmware/Smart_2Wheeler_ESP32S3_Real/Smart_2Wheeler_ESP32S3_Real.ino): **`ESP32-S3-DevKitC-1`**, **Breadboard `MB-102` (`165×55 mm`)**, **TFT `ILI9341` `2.4"`/`2.8"` đặt dọc**, **NFC `MFRC522`**, **`PIR HC-SR501`**, **`MPU-6050`**, **`AHT20 + BMP280`**, **`BH1750`**, **3 LED**, **Còi Buzzer** và **2 nút nhấn**.

---

## 1. Các file thiết kế trong thư mục này

- **Bản vẽ tổng thể 4 hình chiếu (Cạnh, Trước, Đồng hồ, 3D):** [Ban_Ve_Thiet_Ke_Xe_May_Formex.png](Ban_Ve_Thiet_Ke_Xe_May_Formex.png) | [.svg](Ban_Ve_Thiet_Ke_Xe_May_Formex.svg)
- **Bản trải cắt trên 2 tấm Formex 5mm khổ A3:** [Ban_Cat_Formex_5mm_2_Tam_A3.png](Ban_Cat_Formex_5mm_2_Tam_A3.png) | [.svg](Ban_Cat_Formex_5mm_2_Tam_A3.svg)
- **2 file in rập tỉ lệ thật `1:1` khổ A3 (`420 × 297 mm`):**
  - [Tam_A3_1_Khung_Than_1to1.svg](Tam_A3_1_Khung_Than_1to1.svg) (`M1`, `M2`, `M3`, `M4`)
  - [Tam_A3_2_San_Banh_PhuKien_1to1.svg](Tam_A3_2_San_Banh_PhuKien_1to1.svg) (`M5`–`M13`)
- **Mô hình 3D tương tác (mở bằng Chrome/Edge — xoay 360°, mở yên xe, test nghiêng 0°/30°/60°):** [Xem_Mo_Hinh_3D_Xe_May_Formex.html](Xem_Mo_Hinh_3D_Xe_May_Formex.html)

---

## 2. Kích thước tổng thể & Vật tư cần chuẩn bị (~70k – 95k)

- **Kích thước xe hoàn thiện:** Dài **`320 mm`** × Rộng thân **`86 mm`** (lọt lòng khoang mạch `190 × 76 × 75 mm`) × Rộng tay lái **`180 mm`** × Cao **`225 mm`**.
- **Vật tư & dụng cụ:**
  - **2 tấm Formex trắng dày `5 mm` khổ A3 (`420 × 297 mm`)** *(~30k–35k/tấm)*
  - **Dao rọc giấy lưỡi mới + thước sắt 30 cm** *(cắt thẳng không bị lẹm)*
  - **Keo 502** *(dán ghép góc vuông Formex cực nhanh, chắc)* **+ súng/que keo nến** *(cố định cảm biến & đi dây)*
  - **Băng keo 2 mặt xốp** *(cố định `MB-102`)* + **băng keo 2 mặt mỏng cứng** *(dán phẳng `MPU-6050`)* + **băng keo vải/trong** *(làm bản lề mở yên `M6`)*
  - **Giấy nhám mịn P400** *(chà nhẵn mép cắt)*

---

## 3. Cách in rập tỉ lệ thật `1:1` (không bị lệch mm)

1. Mở lần lượt [Tam_A3_1_Khung_Than_1to1.svg](Tam_A3_1_Khung_Than_1to1.svg) và [Tam_A3_2_San_Banh_PhuKien_1to1.svg](Tam_A3_2_San_Banh_PhuKien_1to1.svg) bằng **Chrome hoặc Edge**.
2. Nhấn `Ctrl + P` → chọn khổ giấy **A3 ngang (Landscape)** → mục **Scale / Tỉ lệ** chọn **`100%` (Actual Size)** — **tuyệt đối tắt *Fit to page***!
3. Sau khi in ra giấy A3, dùng thước kẻ đo thanh **Thước chuẩn `100 mm`** ở góc tờ giấy: đúng `10.0 cm` là chuẩn 100%.
4. Dán nhẹ tờ rập lên tấm Formex 5mm (hoặc dùng kim chấm đỉnh góc) rồi rọc nhẹ **3 lần theo 1 đường** bằng dao rọc giấy sắc + thước sắt (không đè mạnh 1 nhát kẻo xơ mép).

---

## 4. Bảng kê 13 nhóm mảnh cắt (18 chi tiết trên 2 tấm A3)

| Mã | Tên chi tiết | Kích thước (mm) | SL | Lỗ khoét & Ghi chú |
| --- | --- | --- | --- | --- |
| `M1` | Vách sườn trái | `275 × 132` | 1 | Khoét 3 khe gió `18×3 mm` cho `AHT20+BMP280` |
| `M2` | Vách sườn phải | `275 × 132` | 1 | Đối xứng `M1` |
| `M3` | Mặt nạ trước | `76 × 125` | 1 | Lỗ `PIR Ø24 mm` ở giữa + 2 lỗ `LED Pha Ø5 mm` (cách `44 mm`) |
| `M4` | Bảng đồng hồ TFT | `76 × 105` | 1 | Cửa sổ `TFT 2.8"` (`46×62`) hoặc `2.4"` (`40×54`) + `LED Đỏ Ø5` + `Còi Ø12` |
| `M5` | Sàn đỡ mạch | `190 × 76` | 1 | Dán `MB-102` (`165×55`) + `MPU-6050` phẳng ở mũi sàn |
| `M6` | Nắp yên mở bản lề | `175 × 86` | 1 | Dán bản lề băng keo vải mép sau để mở lên xem mạch |
| `M7` | Yếm ổ khóa NFC | `76 × 75` | 1 | Dán `MFRC522` (`60×40`) mặt sau — sóng đọc xuyên tốt Formex 5mm |
| `M8` | Vách đuôi sau | `76 × 58` | 1 | Khoét khe `18×12 mm` thẳng cổng USB-C `UART` của `ESP32-S3` |
| `M9` | Mái che đồng hồ | `76 × 45` | 1 | Khoét lỗ `12×10 mm` cho mắt nhận sáng `BH1750` hướng lên trời |
| `M10` | Cụm tay lái | `180 × 32` | 1 | Khoét 2 lỗ `6×6 mm` cho **Nút Đen** (`PAGE` trái) & **Nút Đỏ** (`SOS` phải) |
| `M11` | Đĩa bánh xe | `Ø95` | 4 | Dán chập 2 đĩa thành 1 bánh dày `10 mm` (2 bánh trước/sau) |
| `M12` | Chân đế đứng thẳng | `90 × 35` | 2 | Rãnh gài `76×8 mm` kẹp đáy xe → đứng thẳng `0°` vững trên bàn |
| `M13` | Thanh phuộc trước | `86 × 17` | 2 | Gắn 2 bên bánh trước |

---

## 5. Thứ tự lắp ghép 6 bước chuẩn kỹ thuật

1. **Dựng khung sàn (`M5` + `M1` + `M2` + `M8`):**
   - Dán sàn `M5` vuông góc vào đường xanh đứt trên vách trái `M1` và vách phải `M2` (lọt lòng đúng `76 mm`).
   - Dán vách đuôi `M8` phía sau (kiểm tra khe `18×12 mm` khớp cổng USB-C khi đặt `ESP32-S3` lên `MB-102`).
2. **Gắn cố định mạch chính & `MPU-6050` (QUAN TRỌNG):**
   - Dán `MB-102` + `ESP32-S3` lên sàn `M5` (chừa `25 mm` phía đuôi cho đầu cáp USB-C).
   - **Dán `MPU-6050 (GY-521)` phẳng tuyệt đối** bằng băng keo 2 mặt mỏng lên sàn `M5` ngay trước `MB-102`: **căn mũi tên trục `X` in trên bo hướng ra MŨI XE, trục `Y` hướng sang ngang** → khớp 100% công thức `rollDeg` (nghiêng trái/phải) và `pitchDeg` (bốc đầu/chúi mũi) trong code.
   - Dán `AHT20 + BMP280` sát mặt trong 3 khe gió của vách trái `M1` (cách xa nguồn nhiệt của `ESP32-S3`).
3. **Gắn cụm ổ khóa NFC (`M7`) & Mặt đồng hồ (`M4` + `M9`):**
   - Dán `MFRC522` sát mặt sau tấm `M7`, dán thêm nhãn/icon **NFC Smartkey** ở mặt trước rồi gắn `M7` vào khung.
   - Lắp màn hình `ILI9341` (dọc, mặt hiển thị lọt cửa sổ `M4`), gắn `LED Đỏ Ø5`, `Còi Ø12` vào `M4`; gắn `BH1750` ngửa dưới lỗ `12×10 mm` của mái che `M9`.
   - Cắm sẵn bó dây Dupont từ cụm đầu xuống `MB-102` và **test bật nguồn kiểm tra I2C Scanner + TFT trước khi dán kín mặt nạ!**
4. **Gắn mặt nạ trước (`M3`) & Tay lái (`M10`):**
   - Lắp chỏm trắng `PIR HC-SR501` lọt lỗ `Ø24 mm` và 2 bóng `LED Đèn pha` vào `M3`, cắm dây rồi dán `M3` khép kín đầu xe.
   - Lắp **Nút Đen (`GPIO 47`)** bên trái và **Nút Đỏ (`GPIO 38`)** bên phải của thanh tay lái `M10`, luồn dây vào thân xe rồi dán cố định `M10`.
5. **Lắp 2 bánh xe (`M11` + `M13`) & Nắp yên bản lề (`M6`):**
   - Dán chập đôi 4 đĩa `M11` thành 2 bánh dày `10 mm` (tô viền lốp đen bằng bút lông dầu cho đẹp). Gắn bánh sau vào khe đuôi, bánh trước kẹp giữa 2 thanh phuộc `M13`.
   - Dán mép sau của nắp yên `M6` vào đuôi xe bằng băng keo vải làm bản lề lật mở.
6. **Lắp chân đế tháo rời (`M12`) & Chạy thử demo:**
   - Kẹp 2 chân đế `M12` dưới gầm để xe đứng thẳng `0°` vững trên bàn.
   - **Kịch bản trình diễn trước hội đồng (2 phút):**
     1. **Đèn pha tự động:** Che tay lên mái `M9` (`BH1750`) 1 giây → 2 đèn pha trước tự sáng.
     2. **Sương mù & Vào cua trơn:** Hà hơi ẩm vào 3 khe gió hông trái `M1` (`AHT20` lên `RH ≥ 90%`) + nhấc xe khỏi đế nghiêng `35°` → TFT báo `TRON:GIAM NGHIENG` + còi bíp ngắn.
     3. **Khóa NFC & Chống trộm 2 cấp:** Quẹt thẻ chủ xe vào yếm `M7` → khóa xe (đèn pha tắt, sang Tab 3). Quẹt thẻ lạ 3 lần hoặc khua tay trước `PIR` mặt nạ + nghiêng xe `> 10°` → còi hú Cấp 2; quẹt lại thẻ chủ xe để tắt.
     4. **Phát hiện té ngã & SOS:** Để xe mở khóa, đặt nghiêng nằm ngang trên bàn (`> 55°`) → xác nhận ngã & đếm ngược SOS; bấm **Nút Đỏ** trên tay lái phải để hủy.
     5. **Mở nắp yên `M6`** cho hội đồng xem toàn bộ phần cứng gọn gàng bên trong!
