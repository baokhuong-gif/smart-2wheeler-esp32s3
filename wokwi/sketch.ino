/*
 * He thong Ho tro An toan, Dieu huong & Giam sat Thong minh cho Xe may
 * MCU: ESP32-S3-DevKitC-1 (N16R8) - Khop 100% bang phan chan Proteus
 *
 * Luu y mo phong Wokwi:
 * - Wokwi khong co san AHT20+BMP280 va BH1750 trong danh sach mac dinh,
 *   nen mo phong thay tam bang DHT22 (GPIO15) va LDR Photoresistor (GPIO7).
 * - Khi nap mach that, thay DHT22+LDR bang thu vien Adafruit_AHTX0,
 *   Adafruit_BMP280 va BH1750 tren cung bus I2C (SDA=GPIO8, SCL=GPIO9).
 */

#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <DHT.h>

// ===== PHAN CHAN ESP32-S3-DevKitC-1 (KHOP SO DO PROTEUS) =====
// Bus I2C (MPU-6050; mach that dung chung cho AHT20+BMP280 va BH1750)
#define PIN_I2C_SDA   8
#define PIN_I2C_SCL   9

// Bus SPI - Man hinh TFT 2.4"/2.8" ILI9341
#define PIN_TFT_CS    10
#define PIN_TFT_MOSI  11
#define PIN_TFT_SCK   12
#define PIN_TFT_MISO  13
#define PIN_TFT_DC    5
#define PIN_TFT_RST   4
#define PIN_TFT_BL    6

// Chap hanh & Nut nhan
#define PIN_LED_PHA_L 1
#define PIN_LED_PHA_R 2
#define PIN_LED_SOS   42
#define PIN_BUZZER    41
#define PIN_BTN_CANCEL 40
#define PIN_BTN_MODE   39

// Cam bien thay the tren Wokwi (khong trung chan Proteus)
#define PIN_DHT22     15
#define PIN_LDR_AO    7

// ===== NGUONG CANH BAO =====
#define FALL_ANGLE_DEG    60.0f   // Goc nghieng > 60 do -> nghi ngo te nga
#define SOS_COUNTDOWN_SEC 10      // Dem nguoc 10 giay truoc khi gui SOS
#define LIGHT_ON_LUX      100.0f  // Duoi 100 Lux -> tu bat den pha
#define OVERHEAT_TEMP_C   45.0f   // Tren 45 C -> canh bao qua nhiet (demo)

// ===== DOI TUONG PHAN CUNG =====
Adafruit_ILI9341 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
Adafruit_MPU6050 mpu;
DHT dht(PIN_DHT22, DHT22);

// ===== TRANG THAI HE THONG =====
enum SafetyState { STATE_NORMAL, STATE_SOS_COUNTDOWN, STATE_SOS_SENT };
SafetyState safetyState = STATE_NORMAL;

bool mpuOk = false;
int uiPage = 0;            // 0 = Dashboard, 1 = Chi tiet MPU6050
bool needFullRedraw = true;

unsigned long sosStartMs = 0;
unsigned long lastReadMs = 0;
unsigned long lastUiMs = 0;
unsigned long lastBlinkMs = 0;
unsigned long lastModePressMs = 0;
unsigned long lastCancelPressMs = 0;
bool blinkFlag = false;

float rollDeg = 0.0f;
float pitchDeg = 0.0f;
float maxTiltDeg = 0.0f;
float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;
float tempC = 0.0f;
float humPct = 0.0f;
float lightLux = 0.0f;
bool headlightOn = false;
bool overheat = false;

float readWokwiLux() {
  int raw = analogRead(PIN_LDR_AO);
  if (raw < 1) raw = 1;
  if (raw > 4094) raw = 4094;
  float voltage = (raw / 4095.0f) * 3.3f;
  float resistance = 10000.0f * voltage / (3.3f - voltage);
  float lux = powf((50000.0f * powf(10.0f, 0.7f)) / resistance, 1.0f / 0.7f);
  if (lux > 100000.0f) lux = 100000.0f;
  return lux;
}

void drawStaticLayout() {
  tft.fillScreen(ILI9341_BLACK);

  // Thanh tieu de
  tft.fillRect(0, 0, 320, 32, ILI9341_NAVY);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(10, 8);
  if (uiPage == 0) {
    tft.print("SMART MOTO MONITOR");
  } else {
    tft.print("MPU-6050 CHI TIET");
  }

  if (uiPage == 0) {
    // Khung 4 o thong so
    tft.drawRect(6, 40, 150, 74, ILI9341_CYAN);
    tft.drawRect(164, 40, 150, 74, ILI9341_YELLOW);
    tft.drawRect(6, 122, 150, 62, ILI9341_GREEN);
    tft.drawRect(164, 122, 150, 62, ILI9341_MAGENTA);

    tft.setTextSize(1);
    tft.setTextColor(ILI9341_CYAN);
    tft.setCursor(14, 48); tft.print("GOC NGHIENG (MPU6050)");
    tft.setTextColor(ILI9341_YELLOW);
    tft.setCursor(172, 48); tft.print("NHIET DO / DO AM");
    tft.setTextColor(ILI9341_GREEN);
    tft.setCursor(14, 130); tft.print("ANH SANG (LUX)");
    tft.setTextColor(ILI9341_MAGENTA);
    tft.setCursor(172, 130); tft.print("DEN PHA TU DONG");
  } else {
    tft.drawRect(6, 42, 308, 140, ILI9341_CYAN);
    tft.setTextSize(1);
    tft.setTextColor(ILI9341_CYAN);
    tft.setCursor(14, 52); tft.print("GIA TOC (m/s^2) & CON QUAY (rad/s)");
  }

  needFullRedraw = false;
}

void drawDynamicValues() {
  char buf[32];

  if (uiPage == 0) {
    // O 1: Goc nghieng
    tft.setTextSize(3);
    tft.setTextColor(maxTiltDeg > FALL_ANGLE_DEG ? ILI9341_RED : ILI9341_WHITE, ILI9341_BLACK);
    snprintf(buf, sizeof(buf), "%5.1f%c", maxTiltDeg, 247); // 247 ~ ky hieu do
    tft.setCursor(14, 68);
    tft.print(buf);
    tft.setTextSize(1);
    tft.setTextColor(ILI9341_LIGHTGREY, ILI9341_BLACK);
    snprintf(buf, sizeof(buf), "R:%+5.1f P:%+5.1f  ", rollDeg, pitchDeg);
    tft.setCursor(14, 100);
    tft.print(buf);

    // O 2: Nhiet do / Do am
    tft.setTextSize(2);
    tft.setTextColor(overheat ? ILI9341_RED : ILI9341_WHITE, ILI9341_BLACK);
    snprintf(buf, sizeof(buf), "%5.1f C  ", tempC);
    tft.setCursor(174, 66);
    tft.print(buf);
    tft.setTextColor(ILI9341_CYAN, ILI9341_BLACK);
    snprintf(buf, sizeof(buf), "RH: %4.1f%% ", humPct);
    tft.setCursor(174, 92);
    tft.print(buf);

    // O 3: Anh sang Lux
    tft.setTextSize(2);
    tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
    snprintf(buf, sizeof(buf), "%6.0f lx ", lightLux);
    tft.setCursor(14, 150);
    tft.print(buf);

    // O 4: Den pha
    tft.setTextSize(2);
    tft.setTextColor(headlightOn ? ILI9341_YELLOW : ILI9341_DARKGREY, ILI9341_BLACK);
    tft.setCursor(174, 150);
    tft.print(headlightOn ? "BAT (TOI) " : "TAT (SANG)");
  } else {
    tft.setTextSize(2);
    tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
    snprintf(buf, sizeof(buf), "Ax:%+6.2f  Gx:%+5.2f ", ax, gx);
    tft.setCursor(16, 74); tft.print(buf);
    snprintf(buf, sizeof(buf), "Ay:%+6.2f  Gy:%+5.2f ", ay, gy);
    tft.setCursor(16, 106); tft.print(buf);
    snprintf(buf, sizeof(buf), "Az:%+6.2f  Gz:%+5.2f ", az, gz);
    tft.setCursor(16, 138); tft.print(buf);
    tft.setTextSize(1);
    tft.setTextColor(ILI9341_YELLOW, ILI9341_BLACK);
    snprintf(buf, sizeof(buf), "MPU:%s | Nut MODE: doi trang | Nut CANCEL: huy SOS ", mpuOk ? "OK" : "ERR");
    tft.setCursor(14, 166); tft.print(buf);
  }

  // Thanh trang thai duoi cung (y = 192..236)
  if (safetyState == STATE_SOS_COUNTDOWN) {
    int rem = SOS_COUNTDOWN_SEC - (int)((millis() - sosStartMs) / 1000);
    if (rem < 0) rem = 0;
    tft.fillRect(6, 192, 308, 42, ILI9341_RED);
    tft.setTextColor(ILI9341_WHITE);
    tft.setTextSize(2);
    snprintf(buf, sizeof(buf), "TE NGA! SOS %2ds", rem);
    tft.setCursor(16, 198); tft.print(buf);
    tft.setTextSize(1);
    tft.setCursor(16, 220); tft.print("Bam nut DO (CANCEL) de huy bao dong gia");
  } else if (safetyState == STATE_SOS_SENT) {
    tft.fillRect(6, 192, 308, 42, ILI9341_MAROON);
    tft.setTextColor(ILI9341_YELLOW);
    tft.setTextSize(2);
    tft.setCursor(16, 198); tft.print("DA GUI CANH BAO SOS!");
    tft.setTextSize(1);
    tft.setCursor(16, 220); tft.print("Bam nut DO (CANCEL) de dat lai trang thai");
  } else if (overheat) {
    tft.fillRect(6, 192, 308, 42, ILI9341_ORANGE);
    tft.setTextColor(ILI9341_BLACK);
    tft.setTextSize(2);
    tft.setCursor(16, 204); tft.print("CANH BAO: QUA NHIET!");
  } else {
    tft.fillRect(6, 192, 308, 42, ILI9341_DARKGREEN);
    tft.setTextColor(ILI9341_WHITE);
    tft.setTextSize(2);
    tft.setCursor(16, 204); tft.print("TRANG THAI: AN TOAN");
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("=== SMART MOTO MONITOR (ESP32-S3) ===");

  pinMode(PIN_LED_PHA_L, OUTPUT);
  pinMode(PIN_LED_PHA_R, OUTPUT);
  pinMode(PIN_LED_SOS, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_TFT_BL, OUTPUT);
  pinMode(PIN_BTN_CANCEL, INPUT_PULLUP);
  pinMode(PIN_BTN_MODE, INPUT_PULLUP);

  digitalWrite(PIN_TFT_BL, HIGH);
  digitalWrite(PIN_LED_PHA_L, LOW);
  digitalWrite(PIN_LED_PHA_R, LOW);
  digitalWrite(PIN_LED_SOS, LOW);

  // Khoi tao SPI va TFT theo dung chan Proteus
  SPI.begin(PIN_TFT_SCK, PIN_TFT_MISO, PIN_TFT_MOSI, PIN_TFT_CS);
  tft.begin();
  tft.setRotation(3); // 320x240 ngang (khop lcd1 rotate=270 tren Wokwi)

  // Khoi tao I2C theo dung chan Proteus (GPIO8/9)
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  mpuOk = mpu.begin();
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Serial.println("[OK] MPU-6050 ket noi tai I2C GPIO8/9 (0x68)");
  } else {
    Serial.println("[WARN] Khong tim thay MPU-6050!");
  }

  dht.begin();
  analogReadResolution(12);

  drawStaticLayout();
}

void loop() {
  unsigned long now = millis();

  // 1. Nut MODE (GPIO39) - doi trang TFT
  if (digitalRead(PIN_BTN_MODE) == LOW && (now - lastModePressMs > 300)) {
    lastModePressMs = now;
    uiPage = (uiPage + 1) % 2;
    needFullRedraw = true;
    Serial.printf("[BTN] Chuyen sang trang TFT %d\n", uiPage);
  }

  // 2. Nut CANCEL (GPIO40) - huy dem nguoc hoac reset SOS
  if (digitalRead(PIN_BTN_CANCEL) == LOW && (now - lastCancelPressMs > 300)) {
    lastCancelPressMs = now;
    if (safetyState != STATE_NORMAL) {
      safetyState = STATE_NORMAL;
      noTone(PIN_BUZZER);
      digitalWrite(PIN_LED_SOS, LOW);
      Serial.println("[SOS] Da huy / dat lai canh bao SOS.");
    }
  }

  // 3. Doc cam bien moi 250ms
  if (now - lastReadMs >= 250) {
    lastReadMs = now;

    if (mpuOk) {
      sensors_event_t a, g, tempMpu;
      mpu.getEvent(&a, &g, &tempMpu);
      ax = a.acceleration.x;
      ay = a.acceleration.y;
      az = a.acceleration.z;
      gx = g.gyro.x;
      gy = g.gyro.y;
      gz = g.gyro.z;

      rollDeg  = atan2f(ay, az) * 180.0f / PI;
      pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
      maxTiltDeg = fmaxf(fabsf(rollDeg), fabsf(pitchDeg));

      if (safetyState == STATE_NORMAL && maxTiltDeg > FALL_ANGLE_DEG) {
        safetyState = STATE_SOS_COUNTDOWN;
        sosStartMs = now;
        Serial.printf("[ALERT] Phat hien xe nghieng %.1f deg! Dem nguoc 10s...\n", maxTiltDeg);
      }
    }

    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) tempC = t;
    if (!isnan(h)) humPct = h;
    overheat = (tempC > OVERHEAT_TEMP_C);

    lightLux = readWokwiLux();
    headlightOn = (lightLux < LIGHT_ON_LUX);
    digitalWrite(PIN_LED_PHA_L, headlightOn ? HIGH : LOW);
    digitalWrite(PIN_LED_PHA_R, headlightOn ? HIGH : LOW);
  }

  // 4. Xu ly dem nguoc SOS & canh bao den/coi
  if (safetyState == STATE_SOS_COUNTDOWN) {
    if (now - sosStartMs >= (unsigned long)SOS_COUNTDOWN_SEC * 1000UL) {
      safetyState = STATE_SOS_SENT;
      Serial.println("!!! [SOS SENT] XE BI TE NGA - CAN CAP CUU KHAN CAP !!!");
    }
  }

  if (now - lastBlinkMs >= 300) {
    lastBlinkMs = now;
    blinkFlag = !blinkFlag;

    if (safetyState == STATE_SOS_COUNTDOWN) {
      digitalWrite(PIN_LED_SOS, blinkFlag ? HIGH : LOW);
      if (blinkFlag) tone(PIN_BUZZER, 2000);
      else noTone(PIN_BUZZER);
    } else if (safetyState == STATE_SOS_SENT) {
      digitalWrite(PIN_LED_SOS, HIGH);
      tone(PIN_BUZZER, blinkFlag ? 2400 : 1600);
    } else if (overheat) {
      digitalWrite(PIN_LED_SOS, blinkFlag ? HIGH : LOW);
      if (blinkFlag) tone(PIN_BUZZER, 1200, 120);
    } else {
      digitalWrite(PIN_LED_SOS, LOW);
      noTone(PIN_BUZZER);
    }
  }

  // 5. Cap nhat man hinh TFT moi 300ms
  if (needFullRedraw) {
    drawStaticLayout();
    drawDynamicValues();
    lastUiMs = now;
  } else if (now - lastUiMs >= 300) {
    lastUiMs = now;
    drawDynamicValues();
  }
}
