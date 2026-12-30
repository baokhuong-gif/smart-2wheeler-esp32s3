/*
 * ============================================================================
 * SMART 2-WHEELER V6 OEM — PHIEN BAN NAP MACH THAT (ESP32-S3-DevKitC-1 N16R8)
 * Giao dien ngang 320x240 FreeSans phang khong vien (dong bo Preview_UI_OEM_V6)
 *   - Tab 1 (BAT XE)  : Dong ho nghieng +-90 do (Sprite muot) + Thanh Anh sang
 *                       co vach nguong 40 BAT / 120 TAT / 250 SUONG / 400+
 *   - Tab 2 (CHI TIET): Nhiet do / Do am / Kho-Am + Ap suat / Do cao +
 *                       Nghieng MAX (T/P) + Den bao He thong (Bao nga / Den pha)
 *   - Tat xe (Standby): Man hinh DA TAT XE toi gian -> ngu man hinh sau 3s
 *   - Khoa xe / SOS   : Chong trom 2 cap + Dem nguoc SOS 60s + Coi bao dong
 * ============================================================================
 * So do chan phan cung nhom (GIU NGUYEN 100%):
 *   - TFT ILI9341 (HSPI 4 MHz): CS=10, MOSI=11, SCK=12, DC=13, RST=15, MISO=-1
 *   - Bus I2C (100 kHz, 50 ms): SDA=8, SCL=9
 *       + MPU6050 / MPU6500 : 0x68 (doc thanh ghi truc tiep, khong ken WHO_AM_I)
 *       + BH1750 (Lux)      : tu quet 0x23 / 0x5C (doc I2C truc tiep)
 *       + AHT20 (Nhiet/Am)  : 0x38 (Adafruit_AHTX0)
 *       + BMP280 (Ap suat)  : tu quet 0x76 / 0x77 (Adafruit_BMP280)
 *   - LED_YELLOW = GPIO 4 (Den pha tu dong) | LED_RED = GPIO 5 (Canh bao)
 *   - BUZZER_PIN = GPIO 6 (tone/noTone)     | PIR_PIN = GPIO 7 (ENABLE_PIR=false)
 *   - BTN_PAGE   = GPIO 16 (Nut Den) + BTN_BOOT = GPIO 0 (song song):
 *       + Bam ngan (<1s)    : Doi Tab 1 <-> Tab 2
 *       + Giu 1s..3s (tha)  : Khoa / Mo chong trom & Tat bao dong
 *       + Giu >=3s (2.5s)   : Tat xe (Standby) <-> Bat xe
 *   - BTN_CANCEL = GPIO 17 (Nut Do): CHI huy / tat SOS xe nga
 *
 * Chi can cai dung 4 thu vien trong Arduino IDE (FreeSans co san trong GFX):
 *   1. Adafruit GFX Library      2. Adafruit ILI9341
 *   3. Adafruit AHTX0            4. Adafruit BMP280 Library
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>

// Font khong chan muot co san trong Adafruit GFX Library
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <Fonts/FreeSansBold24pt7b.h>

// ===================== TUY CHON GUI SOS QUA WI-FI TELEGRAM =====================
#define ENABLE_TELEGRAM_SOS 0
#if ENABLE_TELEGRAM_SOS
  #include <WiFi.h>
  #include <WiFiClientSecure.h>
  #include <HTTPClient.h>
  const char* WIFI_SSID    = "TEN_WIFI_CUA_BAN";
  const char* WIFI_PASS    = "MAT_KHAU_WIFI";
  const char* TG_BOT_TOKEN = "123456789:ABCDEF_TOKEN_BOT";
  const char* TG_CHAT_ID   = "123456789";
#endif

// ===================== 1. CAU HINH CHAN (SO DO NHOM) =====================
#define TFT_CS       10
#define TFT_MOSI     11
#define TFT_SCK      12
#define TFT_DC       13
#define TFT_RST      15
#define TFT_MISO     -1

#define I2C_SDA       8
#define I2C_SCL       9

#define LED_YELLOW    4  // Den pha tu dong (tat cung khi khoa xe / tat may)
#define LED_RED       5  // Den canh bao chong trom & SOS
#define BUZZER_PIN    6  // Coi bao dong (tone/noTone)

#define BTN_PAGE     16  // Nut Den: Ngan=Doi Tab | Giu 1s=Khoa/Mo | Giu 3s=Bat/Tat xe
#define BTN_CANCEL   17  // Nut Do : CHI huy / tat SOS xe nga
#define BTN_BOOT      0  // Nut BOOT onboard: song song voi Nut Den
#define PIR_PIN       7  // Du phong PIR / MH-B (ENABLE_PIR = false)

// ===================== 2. TUY CHINH PHAN CUNG & NGUONG =====================
const bool          USE_ACTIVE_BUZZER = false;
const bool          ENABLE_PIR        = false;
const unsigned long PIR_WARMUP_MS     = 45000;

const uint8_t       TFT_ROTATION      = 1;         // 1 = ngang 320x240 (doi 3 neu lap nguoc 180 do)
const uint32_t      TFT_SPI_HZ        = 4000000UL; // HSPI 4 MHz on dinh breadboard
const uint8_t       MPU_ADDR          = 0x68;

// Bang mau cum dong ho xe may OEM do tuong phan cao (RGB565)
#define C_BG          0x0000  // Den obsidian
#define C_SURFACE     0x18C3  // Than chi dam (#181818)
#define C_SURFACE2    0x2124  // Than chi sang (#202420) - tab / nut noi bat
#define C_BORDER      0x2965  // Vien manh dong bo moi the (#282C28)
#define C_LINE        0x4228  // Duong chia sang nhe (#424442)
#define C_TRACK       0x2965  // Xam nen thanh do / vong dong ho
#define C_TEXT        0xFFFF  // Trang titan
#define C_SUBTEXT     0xBDF7  // Bac sang de doc (#BCBDBE)
#define C_DIM         0x8430  // Xam trung tinh (#848684)
#define C_OK          0x268A  // Xanh la cluster (#24D050)
#define C_OK_DARK     0x0A42  // Xanh la dam
#define C_AMBER       0xF522  // Ho phach xe may (#F4A410)
#define C_AMBER_DARK  0x3160  // Ho phach dam
#define C_HEADLIGHT   0xFEC8  // Vang den pha (#FFD840)
#define C_RED         0xE9A5  // Do tin hieu (#E83428)
#define C_RED_DARK    0x3841  // Do dam

// Sprite dong ho goc nghieng +-90 do (Tab 1) — ~44 KB heap
#define LEAN_CANVAS_X  6
#define LEAN_CANVAS_Y  33
#define LEAN_W         184
#define LEAN_H         120

// Nguong phat hien te nga & SOS
const byte          LVL2_TAMPER            = 0;
const byte          LVL2_EXTREME_TILT      = 1;
const int           SOS_DURATION_SEC       = 60;    // Doi tam 10 de test nhanh, xong tra ve 60
const float         FALL_ANGLE_DEG         = 55.0f;
const float         UPRIGHT_DEG            = 40.0f;
const unsigned long FALL_CONFIRM_IMPACT_MS = 2000;  // Nga co va cham -> 2s
const unsigned long FALL_CONFIRM_STATIC_MS = 5000;  // Nga tinh -> 5s
const unsigned long IMPACT_MEMORY_MS       = 5000;
const float         IMPACT_DYN_ACCEL       = 6.0f;
const float         IMPACT_GYRO_DPS        = 120.0f;

// Chong trom 2 cap & chu ky hu coi
const unsigned long ARM_SETTLE_MS          = 3000;
const unsigned long PIR_RECENT_MS          = 8000;
const unsigned long PIR_PREWARN_MS         = 5000;
const unsigned long MPU_PREWARN_HOLD_MS    = 4000;
const float         TAMPER_ANGLE_DEG       = 10.0f;
const unsigned long TAMPER_HOLD_MS         = 1500;
const float         EXTREME_ANGLE_DEG      = 25.0f;
const unsigned long EXTREME_HOLD_MS        = 2500;
const float         VIB_DYN_ACCEL          = 4.0f;
const float         VIB_GYRO_DPS           = 100.0f;
const int           VIB_PULSES_TRIGGER     = 4;
const unsigned long VIB_WINDOW_MS          = 3000;
const unsigned long VIB_DEBOUNCE_MS        = 300;
const unsigned long ALARM_CYCLE_MS         = 30000;
const unsigned long ALARM_COOLDOWN_MS      = 10000;
const int           MAX_ALARM_CYCLES       = 3;

// Den pha tu dong theo BH1750 (vach chia tren Tab 1 tu dong dong bo theo 4 so nay)
const float         LUX_DARK_ON            = 40.0f;   // < 40 lx (troi toi/ham)   -> Tu BAT den pha
const float         LUX_DARK_OFF           = 120.0f;  // > 120 lx (kho, sang lai) -> Tu TAT den
const float         LUX_FOG_ON             = 250.0f;  // <= 250 lx + suong mu     -> BAT den suong
const float         LUX_BRIGHT_OFF         = 400.0f;  // > 400 lx (sang han)      -> TAT han
const float         LUX_BAR_MAX            = LUX_BRIGHT_OFF;
const unsigned long LIGHT_ON_DEBOUNCE_MS   = 1000;    // Bat nhanh sau 1s
const unsigned long LIGHT_OFF_DEBOUNCE_MS  = 5000;    // Tat cham sau 5s chong nhay

// Chu ky doc cam bien, giao dien & nut nhan
const unsigned long MPU_INTERVAL_MS        = 20;      // 50 Hz
const unsigned long UI_INTERVAL_MS         = 65;      // ~15 FPS muot
const unsigned long FUSION_INTERVAL_MS     = 250;     // 4 Hz
const unsigned long ENV_INTERVAL_MS        = 1500;    // AHT20 + BMP280
const unsigned long ENV_STALE_MS           = 15000;
const unsigned long SENSOR_RETRY_MS        = 10000;

const unsigned long BTN_DEBOUNCE_MS        = 40;
const unsigned long BTN_ARM_HOLD_MS        = 1000;    // Giu 1s..3s (tha): Khoa/Mo & Tat bao dong
const unsigned long BTN_POWER_OFF_HOLD_MS  = 3000;    // Giu >=3s khi bat: Tat xe (Standby)
const unsigned long BTN_POWER_ON_HOLD_MS   = 2500;    // Giu >=2.5s khi tat: Bat lai xe
const unsigned long POWER_MSG_MS           = 3000;    // Hien DA TAT XE 3s roi ngu man hinh

// ===================== 3. DOI TUONG & BIEN TRANG THAI =====================
enum ScreenMode : uint8_t {
  UI_OFF = 0,
  UI_SOS_COUNTDOWN,
  UI_SOS_SENT,
  UI_THEFT_ALARM,
  UI_ARMED,
  UI_TAB1,
  UI_TAB2
};

SPIClass         tftSPI(HSPI);
Adafruit_ILI9341 tft(&tftSPI, TFT_DC, TFT_CS, TFT_RST);
GFXcanvas16     *leanCanvas = nullptr;
Adafruit_AHTX0   aht;
Adafruit_BMP280  bmp(&Wire);

// Trang thai he thong
int  currentPage         = 0;     // 0 = Tab 1 (BAT XE), 1 = Tab 2 (CHI TIET)
bool bikeOn              = true;
bool standbyScreenOn     = false;
unsigned long standbyMsgUntilMs = 0;

bool btnPageDown         = false;
bool btnPageArmNotified  = false;
bool btnPagePowerHandled = false;
unsigned long btnPageDownMs = 0;

bool isArmed             = false;
unsigned long armStartMs = 0;

// SOS xe nga
bool sosActive           = false;
bool sosSent             = false;
bool telegramSentFlag    = false;
int  sosCountdown        = SOS_DURATION_SEC;
bool fallPending         = false;
bool fallHadImpact       = false;
bool fallLatch           = false;
unsigned long fallStartMs = 0;
bool impactValid         = false;
unsigned long lastImpactMs = 0;

// Chong trom 2 cap
int  theftLevel          = 0;
byte prewarnSource       = 0;
byte level2Source        = LVL2_TAMPER;
bool alarmCooldown       = false;
bool alarmExhausted      = false;
int  alarmCycleCount     = 0;
unsigned long alarmPhaseStartMs = 0;
unsigned long alarmWaitMs       = 200;

bool pirEverHigh         = false;
unsigned long pirLastHighMs = 0;
bool mpuDisturbEver      = false;
unsigned long lastMpuDisturbMs = 0;
bool tamperPending       = false;
unsigned long tamperStartMs = 0;
bool extremeTiltPending  = false;
unsigned long extremeTiltStartMs = 0;

unsigned long vibTimes[VIB_PULSES_TRIGGER];
bool          vibValid[VIB_PULSES_TRIGGER];
int           vibIdx         = 0;
unsigned long lastVibPulseMs = 0;

// Cam bien MPU6050 / MPU6500
bool    mpuOk         = false;
uint8_t mpuWhoAmI     = 0x00;
int     mpuFailCount  = 0;
bool    baselineValid = false;
bool    accelEmaInit  = false;
float   accelMag      = 9.81f;
float   accelEma      = 9.81f;
float   dynAccel      = 0.0f;
float   gyroMag       = 0.0f;
float   rollDeg       = 0.0f, pitchDeg     = 0.0f;
float   peakLeftDeg   = 0.0f, peakRightDeg = 0.0f;
float   baseRoll      = 0.0f, basePitch    = 0.0f;
float   angleDelta    = 0.0f;

// Cam bien moi truong AHT20 + BMP280 + BH1750
bool    ahtOk            = false;
bool    bmpOk            = false;
uint8_t bmpAddr          = 0x00;
bool    bhOk             = false;
uint8_t bhAddr           = 0x00;
unsigned long lastEnvSuccessMs = 0;
float   tempC            = 0.0f;
float   humPct           = 0.0f;
float   dewPointC        = 0.0f;
float   pressHpa         = 1013.25f;
float   basePressHpa     = 1013.25f;
bool    fogOrWetRoad     = false;
bool    slipperyTurnWarn = false;

float   luxVal             = 500.0f;
int     headlightMode      = 0;  // 0=TAT, 1=TOI, 2=SUONG
int     targetLightMode    = 0;
bool    lightChangePending = false;
unsigned long lightPendingSinceMs = 0;
int     pirState           = 0;

// Bo dem thoi gian & coi khong chan
unsigned long lastMpuMs       = 0;
unsigned long lastUiMs        = 0;
unsigned long lastSensorMs    = 0;
unsigned long lastEnvMs       = 0;
unsigned long lastSosTickMs   = 0;
unsigned long lastAlarmTickMs = 0;
unsigned long lastCancelBtnMs = 0;
unsigned long lastToastMs     = 0;
unsigned long lastRetryMs     = 0;

bool          feedbackBeepActive  = false;
unsigned long feedbackBeepStartMs = 0;
unsigned long feedbackBeepDurMs   = 0;
bool          slipBeepOn          = false;
unsigned long lastSlipBeepMs      = 0;
bool          alarmPulseOn        = false;
char          toastMsg[34]        = "";

// Cache UI chong nhap nhay
int      lastDrawnMode = -1;
bool     needRedraw    = true;
char     prevStr[8][36];
int      prevInt[14];
bool     holdBarOn     = false;
int      prevHoldPx    = -1;
uint16_t prevHoldCol   = 0;

// ===================== 4. DIEU KHIEN DEN PHA, COI & TELEGRAM =====================
void setHeadlight(bool on) {
  digitalWrite(LED_YELLOW, on ? HIGH : LOW);
}

void buzzerOn(unsigned int freqHz) {
  if (USE_ACTIVE_BUZZER) digitalWrite(BUZZER_PIN, HIGH);
  else tone(BUZZER_PIN, freqHz);
}

void buzzerOff() {
  if (USE_ACTIVE_BUZZER) digitalWrite(BUZZER_PIN, LOW);
  else noTone(BUZZER_PIN);
}

void startFeedbackBeep(unsigned int freqHz, unsigned long durationMs, unsigned long now) {
  if ((sosActive && sosSent) || (theftLevel == 2 && !alarmCooldown && !alarmExhausted)) return;
  slipBeepOn          = false;
  feedbackBeepActive  = true;
  feedbackBeepStartMs = now;
  feedbackBeepDurMs   = durationMs;
  buzzerOn(freqHz);
}

#if ENABLE_TELEGRAM_SOS
void sendTelegramSos() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[TG] Chua ket noi Wi-Fi, bo qua gui Telegram.");
    return;
  }
  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  String msg = "CANH BAO SOS! Phat hien xe may bi te nga > " + String(SOS_DURATION_SEC) +
               "s! Nhiet do: " + String(tempC, 1) + "C, Do am: " + String(humPct, 0) + "%";
  String url = "https://api.telegram.org/bot" + String(TG_BOT_TOKEN) +
               "/sendMessage?chat_id=" + String(TG_CHAT_ID) + "&text=" + msg;
  url.replace(" ", "%20");
  http.begin(client, url);
  int code = http.GET();
  Serial.printf("[TG] HTTP response: %d\n", code);
  http.end();
}
#endif

// ===================== 5. DRIVER I2C TRUC TIEP & KHOI TAO CAM BIEN =====================
bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool mpuReadReg(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

bool mpuReadBurst(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write((uint8_t)0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;

  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();

  int16_t rawAx = (int16_t)((b[0] << 8) | b[1]);
  int16_t rawAy = (int16_t)((b[2] << 8) | b[3]);
  int16_t rawAz = (int16_t)((b[4] << 8) | b[5]);
  int16_t rawGx = (int16_t)((b[8] << 8) | b[9]);
  int16_t rawGy = (int16_t)((b[10] << 8) | b[11]);
  int16_t rawGz = (int16_t)((b[12] << 8) | b[13]);

  const float ACC_SCALE = 9.80665f / 4096.0f; // +/-8g
  const float GYR_SCALE = 1.0f / 65.5f;       // +/-500 dps
  ax = rawAx * ACC_SCALE; ay = rawAy * ACC_SCALE; az = rawAz * ACC_SCALE;
  gx = rawGx * GYR_SCALE; gy = rawGy * GYR_SCALE; gz = rawGz * GYR_SCALE;
  return true;
}

bool initBh1750At(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)0x01); // Power On
  if (Wire.endTransmission() != 0) return false;
  delay(10);
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)0x10); // Continuous High-Res 1 lx
  return (Wire.endTransmission() == 0);
}

bool initBh1750() {
  if (initBh1750At(0x23)) { bhAddr = 0x23; bhOk = true; return true; }
  if (initBh1750At(0x5C)) { bhAddr = 0x5C; bhOk = true; return true; }
  bhAddr = 0x00; bhOk = false;
  return false;
}

bool readBh1750Lux(float &outLux) {
  if (!bhOk || bhAddr == 0x00) return false;
  if (Wire.requestFrom(bhAddr, (uint8_t)2) != 2) return false;
  uint16_t raw = ((uint16_t)Wire.read() << 8) | Wire.read();
  outLux = raw / 1.2f;
  return true;
}

void resetVibHistory() {
  for (int i = 0; i < VIB_PULSES_TRIGGER; i++) { vibTimes[i] = 0; vibValid[i] = false; }
  vibIdx = 0;
  lastVibPulseMs = 0;
}

int getVibPulseCount(unsigned long now) {
  int cnt = 0;
  for (int i = 0; i < VIB_PULSES_TRIGGER; i++) {
    if (vibValid[i] && (now - vibTimes[i] <= VIB_WINDOW_MS)) cnt++;
  }
  return cnt;
}

void recordVibPulse(unsigned long now) {
  if (lastVibPulseMs != 0 && (now - lastVibPulseMs < VIB_DEBOUNCE_MS)) return;
  lastVibPulseMs   = now;
  vibTimes[vibIdx] = now;
  vibValid[vibIdx] = true;
  vibIdx = (vibIdx + 1) % VIB_PULSES_TRIGGER;
  Serial.printf("[RUNG] Xung %d/%d (dA=%.1f, G=%.0f)\n",
                getVibPulseCount(now), VIB_PULSES_TRIGGER, dynAccel, gyroMag);
}

float calcDewPoint(float T, float RH) {
  if (RH <= 1.0f) return -50.0f;
  const float a = 17.625f, b = 243.04f;
  float alpha = logf(RH / 100.0f) + (a * T) / (b + T);
  return (b * alpha) / (a - alpha);
}

void captureBaseline() {
  if (mpuOk) {
    baseRoll      = rollDeg;
    basePitch     = pitchDeg;
    angleDelta    = 0.0f;
    accelEma      = accelMag;
    dynAccel      = 0.0f;
    accelEmaInit  = true;
    baselineValid = true;
  }
  Serial.printf("[KHOA] Luu baseline: Roll=%.1f | Pitch=%.1f\n", baseRoll, basePitch);
}

void clearSosState() {
  sosActive        = false;
  sosSent          = false;
  telegramSentFlag = false;
  sosCountdown     = SOS_DURATION_SEC;
  fallPending      = false;
  fallHadImpact    = false;
  alarmPulseOn     = false;
  digitalWrite(LED_RED, LOW);
  buzzerOff();
}

void clearTheftState() {
  theftLevel         = 0;
  prewarnSource      = 0;
  level2Source       = LVL2_TAMPER;
  mpuDisturbEver     = false;
  resetVibHistory();
  tamperPending      = false;
  extremeTiltPending = false;
  alarmCycleCount    = 0;
  alarmCooldown      = false;
  alarmExhausted     = false;
  alarmPulseOn       = false;
  digitalWrite(LED_RED, LOW);
  buzzerOff();
}

void triggerTheftLevel2(unsigned long now, byte src, const char* reason) {
  theftLevel         = 2;
  level2Source       = src;
  feedbackBeepActive = false;
  slipBeepOn         = false;
  alarmCycleCount    = 1;
  alarmCooldown      = false;
  alarmExhausted     = false;
  alarmPhaseStartMs  = now;
  lastAlarmTickMs    = now;
  alarmWaitMs        = 200;
  alarmPulseOn       = true;
  digitalWrite(LED_RED, HIGH);
  buzzerOn(2400);
  needRedraw = true;
  Serial.printf("[CHONG TROM CAP 2] %s -> Chu ky 1/%d\n", reason, MAX_ALARM_CYCLES);
}

void showToast(const char* msg, unsigned long now) {
  strncpy(toastMsg, msg, sizeof(toastMsg) - 1);
  toastMsg[sizeof(toastMsg) - 1] = '\0';
  lastToastMs = now;
  prevStr[7][0] = '\0';
}

void scanI2CBus() {
  Serial.println("--- QUET BUS I2C (SDA=8, SCL=9, 100kHz, 50ms) ---");
  int found = 0;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      found++;
      const char* tag = "Khac";
      if (addr == 0x23 || addr == 0x5C)      tag = "BH1750 (Lux)";
      else if (addr == 0x38)                 tag = "AHT20 (Nhiet/Am)";
      else if (addr == 0x68 || addr == 0x69) tag = "MPU6050 / MPU6500";
      else if (addr == 0x76 || addr == 0x77) tag = "BMP280 (Ap suat)";
      Serial.printf("  [OK] 0x%02X -> %s\n", addr, tag);
    }
  }
  if (found == 0) Serial.println("  [CANH BAO] Khong thay thiet bi I2C nao!");
  Serial.println("-------------------------------------------------");
}

bool initMpu(bool captureBase) {
  if (!mpuWriteReg(0x6B, 0x00)) { mpuOk = false; return false; }
  delay(20);
  mpuReadReg(0x75, mpuWhoAmI); // Khong ken WHO_AM_I
  if (!mpuWriteReg(0x1A, 0x04) || !mpuWriteReg(0x1B, 0x08) || !mpuWriteReg(0x1C, 0x10)) {
    mpuOk = false; return false;
  }
  float ax, ay, az, gx, gy, gz;
  if (!mpuReadBurst(ax, ay, az, gx, gy, gz)) { mpuOk = false; return false; }
  mpuOk        = true;
  mpuFailCount = 0;
  accelMag     = sqrtf(ax * ax + ay * ay + az * az);
  accelEma     = accelMag;
  dynAccel     = 0.0f;
  gyroMag      = sqrtf(gx * gx + gy * gy + gz * gz);
  accelEmaInit = true;
  rollDeg      = atan2f(ay, az) * 180.0f / PI;
  pitchDeg     = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
  if (captureBase || !baselineValid) captureBaseline();
  return true;
}

bool initAht() {
  ahtOk = aht.begin(&Wire);
  return ahtOk;
}

bool initBmp() {
  if (bmp.begin(0x76))      { bmpAddr = 0x76; bmpOk = true; }
  else if (bmp.begin(0x77)) { bmpAddr = 0x77; bmpOk = true; }
  else                      { bmpAddr = 0x00; bmpOk = false; }
  if (bmpOk) {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16, Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_500);
    float p = bmp.readPressure() / 100.0f;
    if (p > 800.0f && p < 1100.0f) { pressHpa = p; basePressHpa = p; }
  }
  return bmpOk;
}

// ===================== 6. TIEN ICH DO HOA FREESANS OEM =====================
void resetUiCaches() {
  for (int i = 0; i < 8; i++)  prevStr[i][0] = '\0';
  for (int i = 0; i < 14; i++) prevInt[i] = -9999;
  holdBarOn  = false;
  prevHoldPx = -1;
}

void drawTile(int x, int y, int w, int h, uint16_t bg = C_SURFACE, int r = 6) {
  tft.fillRoundRect(x, y, w, h, r, bg);
}

int getFontWidth(const GFXfont* f, const char* s) {
  int16_t x1, y1; uint16_t w, h;
  tft.setFont(f);
  tft.setTextSize(1);
  tft.getTextBounds(s, 0, 50, &x1, &y1, &w, &h);
  return (int)w;
}

int drawFontLeft(const GFXfont* f, const char* s, int x, int baseY, uint16_t col) {
  int16_t x1, y1; uint16_t w, h;
  tft.setFont(f);
  tft.setTextSize(1);
  tft.setTextColor(col);
  tft.getTextBounds(s, 0, baseY, &x1, &y1, &w, &h);
  tft.setCursor(x - x1, baseY);
  tft.print(s);
  return (int)w;
}

void drawFontCenter(const GFXfont* f, const char* s, int cx, int baseY, uint16_t col) {
  int16_t x1, y1; uint16_t w, h;
  tft.setFont(f);
  tft.setTextSize(1);
  tft.setTextColor(col);
  tft.getTextBounds(s, 0, baseY, &x1, &y1, &w, &h);
  tft.setCursor(cx - (int)w / 2 - x1, baseY);
  tft.print(s);
}

void drawFontRight(const GFXfont* f, const char* s, int rx, int baseY, uint16_t col) {
  int16_t x1, y1; uint16_t w, h;
  tft.setFont(f);
  tft.setTextSize(1);
  tft.setTextColor(col);
  tft.getTextBounds(s, 0, baseY, &x1, &y1, &w, &h);
  tft.setCursor(rx - (int)w - x1, baseY);
  tft.print(s);
}

void drawMicroLeft(const char* s, int x, int y, uint16_t col) {
  tft.setFont(NULL); tft.setTextSize(1); tft.setTextColor(col);
  tft.setCursor(x, y); tft.print(s);
}

void drawMicroCenter(const char* s, int cx, int y, uint16_t col) {
  int w = (int)strlen(s) * 6;
  drawMicroLeft(s, cx - w / 2, y, col);
}

void drawMicroRight(const char* s, int rx, int y, uint16_t col) {
  int w = (int)strlen(s) * 6;
  drawMicroLeft(s, rx - w, y, col);
}

void drawDegreeDot(int x, int y, int r, uint16_t col) {
  tft.drawCircle(x, y, r, col);
  if (r >= 4) tft.drawCircle(x, y, r - 1, col);
}

// The OEM chuan dong bo toan he thong (nen phang + vien manh + vach nhan tren)
void drawOemCard(int x, int y, int w, int h, uint16_t accentCol = C_BORDER, bool fullBorder = false, bool centerAccent = false) {
  tft.fillRoundRect(x, y, w, h, 6, C_SURFACE);
  tft.drawRoundRect(x, y, w, h, 6, fullBorder ? accentCol : C_BORDER);
  if (accentCol != C_BORDER) {
    if (centerAccent) tft.fillRect(x + w / 2 - 36, y, 72, 2, accentCol);
    else              tft.fillRect(x + 12, y, 28, 2, accentCol);
  }
}

// Den bao tron OEM dung chung cho Bao nga & Den pha (Tab 2)
void drawStatusLamp(int cx, int cy, uint16_t bgCol, uint16_t halo, uint16_t ring, uint16_t core, int coreR) {
  tft.fillRect(cx - 7, cy - 7, 15, 15, bgCol);
  tft.fillCircle(cx, cy, 6, halo);
  if (ring != halo) tft.drawCircle(cx, cy, 6, ring);
  tft.fillCircle(cx, cy, coreR, core);
}

// Bo icon vector mini dong bo (12x12) cho Header & The
void drawMiniPowerIcon(int x, int y, uint16_t col) {
  int cx = x + 6, cy = y + 6;
  for (int deg = -140; deg <= 140; deg += 10) {
    if (deg > -35 && deg < 35) continue;
    float rad = deg * DEG_TO_RAD;
    int px = cx + (int)roundf(sinf(rad) * 4.5f);
    int py = cy - (int)roundf(cosf(rad) * 4.5f);
    tft.drawPixel(px, py, col);
    tft.drawPixel(px, py + 1, col);
  }
  tft.fillRect(cx - 1, cy - 5, 2, 6, col);
}

void drawMiniLockIcon(int x, int y, uint16_t col) {
  tft.drawRoundRect(x + 3, y + 1, 6, 5, 2, col);
  tft.fillRoundRect(x + 1, y + 5, 10, 7, 2, col);
  tft.fillRect(x + 5, y + 7, 2, 3, C_BG);
}

void drawMiniSunIcon(int x, int y, uint16_t col) {
  int cx = x + 6, cy = y + 6;
  tft.fillCircle(cx, cy, 3, col);
  const int8_t pts[8][2] = { {0,-6},{0,6},{-6,0},{6,0},{-4,-4},{4,-4},{-4,4},{4,4} };
  for (int i = 0; i < 8; i++) {
    tft.drawPixel(cx + pts[i][0], cy + pts[i][1], col);
    if (pts[i][0] == 0 || pts[i][1] == 0)
      tft.drawPixel(cx + (pts[i][0] * 5 / 6), cy + (pts[i][1] * 5 / 6), col);
  }
}

void drawMiniShieldIcon(int x, int y, uint16_t col) {
  tft.fillRect(x + 2, y + 1, 7, 5, col);
  tft.fillTriangle(x + 2, y + 6, x + 8, y + 6, x + 5, y + 10, col);
  tft.fillRect(x + 5, y + 3, 1, 3, C_BG);
  tft.drawPixel(x + 5, y + 7, C_BG);
}

void drawBigPowerIcon(int cx, int cy, int r, uint16_t ringCol, uint16_t stemCol) {
  tft.fillCircle(cx, cy, r + 11, C_SURFACE2);
  for (int deg = -146; deg <= 146; deg += 2) {
    if (deg > -32 && deg < 32) continue;
    float rad = deg * DEG_TO_RAD;
    tft.fillCircle(cx + (int)roundf(sinf(rad) * r), cy - (int)roundf(cosf(rad) * r), 2, ringCol);
  }
  tft.fillRoundRect(cx - 3, cy - r - 5, 6, r + 5, 2, stemCol);
}

void drawBigPadlockIcon(int cx, int cy, bool alertMode, bool pulseOn) {
  uint16_t bd   = alertMode ? C_RED : C_AMBER;
  uint16_t core = alertMode ? C_RED_DARK : C_AMBER_DARK;
  uint16_t ring = alertMode ? (pulseOn ? C_RED : C_RED_DARK) : (pulseOn ? C_AMBER : C_LINE);
  uint16_t key  = alertMode ? C_TEXT : C_HEADLIGHT;

  for (int side = -1; side <= 1; side += 2) {
    for (int rr = 30; rr <= 38; rr += 8) {
      uint16_t wc = (rr == 30) ? bd : ring;
      for (int deg = -26; deg <= 26; deg += 4) {
        float rad = deg * DEG_TO_RAD;
        int px = cx + side * (int)roundf(cosf(rad) * rr);
        int py = cy + 3 + (int)roundf(sinf(rad) * rr);
        tft.drawPixel(px, py, wc);
        tft.drawPixel(px + side, py, wc);
      }
    }
  }
  for (int deg = -90; deg <= 90; deg += 3) {
    float rad = deg * DEG_TO_RAD;
    tft.fillCircle(cx + (int)roundf(sinf(rad) * 11), (cy - 10) - (int)roundf(cosf(rad) * 11), 2, C_SUBTEXT);
  }
  tft.fillRect(cx - 13, cy - 10, 5, 10, C_SUBTEXT);
  tft.fillRect(cx + 9,  cy - 10, 5, 10, C_SUBTEXT);
  tft.fillRoundRect(cx - 21, cy - 2, 42, 30, 5, core);
  tft.drawRoundRect(cx - 21, cy - 2, 42, 30, 5, bd);
  tft.fillCircle(cx, cy + 10, 4, key);
  tft.fillTriangle(cx - 2, cy + 11, cx + 2, cy + 11, cx + 4, cy + 21, key);
  tft.fillTriangle(cx - 2, cy + 11, cx + 4, cy + 21, cx - 4, cy + 21, key);
}

void drawMiniHeadlight(int x, int y, int mode) {
  uint16_t col = (mode == 2) ? C_AMBER : ((mode == 1) ? C_HEADLIGHT : C_DIM);
  tft.fillRoundRect(x + 2, y + 2, 8, 9, 3, col);
  tft.fillRect(x + 6, y + 2, 4, 9, col);
  if (mode > 0) {
    tft.drawFastHLine(x + 12, y + 3, 5, col);
    tft.drawFastHLine(x + 12, y + 6, 6, col);
    tft.drawFastHLine(x + 12, y + 9, 5, col);
  } else {
    tft.drawFastHLine(x + 12, y + 6, 4, C_DIM);
  }
}

void drawHeader(int tabActive, const char* title, uint16_t accent, bool showTabs) {
  tft.fillRect(0, 0, 320, 27, C_SURFACE);
  tft.drawFastHLine(0, 27, 320, C_LINE);
  tft.fillRect(6, 6, 3, 16, accent);
  drawFontLeft(&FreeSansBold9pt7b, title, 15, 19, accent);

  if (showTabs) {
    for (int i = 0; i < 2; i++) {
      int tx = 122 + i * 34;
      char nb[2] = { (char)('1' + i), '\0' };
      if (i == tabActive) {
        tft.fillRoundRect(tx, 4, 28, 20, 5, C_SURFACE2);
        tft.fillRect(tx + 5, 22, 18, 2, C_TEXT);
        drawFontCenter(&FreeSansBold9pt7b, nb, tx + 14, 18, C_TEXT);
      } else {
        drawFontCenter(&FreeSansBold9pt7b, nb, tx + 14, 18, C_DIM);
      }
    }
  }
}

void updateHeaderBadge(ScreenMode mode) {
  int key = (int)mode * 100 + headlightMode * 10 + theftLevel * 2 + (alarmCooldown ? 1 : 0) + (alarmExhausted ? 4 : 0) + (bhOk ? 8 : 0);
  if (key == prevInt[0]) return;
  prevInt[0] = key;

  if (mode == UI_OFF) {
    drawTile(198, 4, 116, 20, C_SURFACE2, 5);
    drawMiniPowerIcon(204, 8, C_RED);
    drawFontCenter(&FreeSansBold9pt7b, "Nguon tat", 264, 18, C_SUBTEXT);
  } else if (mode == UI_SOS_COUNTDOWN || mode == UI_SOS_SENT) {
    drawTile(198, 4, 116, 20, C_RED, 5);
    drawMiniShieldIcon(204, 8, C_TEXT);
    drawFontCenter(&FreeSansBold9pt7b, mode == UI_SOS_SENT ? "SOS BAO!" : "Xe nga!", 264, 18, C_TEXT);
  } else if (mode == UI_THEFT_ALARM) {
    const char* txt = alarmExhausted ? "Da ngat" : (alarmCooldown ? "Tam nghi" : "Dang hu!");
    uint16_t bg = (alarmExhausted || alarmCooldown) ? C_AMBER_DARK : C_RED;
    uint16_t tc = (alarmExhausted || alarmCooldown) ? C_AMBER : C_TEXT;
    drawTile(198, 4, 116, 20, bg, 5);
    drawMiniLockIcon(204, 8, tc);
    drawFontCenter(&FreeSansBold9pt7b, txt, 264, 18, tc);
  } else if (mode == UI_ARMED) {
    bool warn = (theftLevel == 1);
    drawTile(198, 4, 116, 20, warn ? C_RED_DARK : C_AMBER_DARK, 5);
    drawMiniLockIcon(204, 8, warn ? C_RED : C_AMBER);
    drawFontCenter(&FreeSansBold9pt7b, warn ? "Canh bao!" : "Dang khoa", 264, 18, warn ? C_TEXT : C_AMBER);
  } else {
    uint16_t bg  = (!bhOk) ? C_RED_DARK : ((headlightMode > 0) ? C_AMBER_DARK : C_SURFACE2);
    const char* txt = (!bhOk) ? "Loi Lux" : ((headlightMode == 2) ? "Suong" : ((headlightMode == 1) ? "Den bat" : "Den tat"));
    uint16_t tc  = (!bhOk) ? C_RED : ((headlightMode == 0) ? C_SUBTEXT : ((headlightMode == 1) ? C_HEADLIGHT : C_AMBER));
    drawTile(198, 4, 116, 20, bg, 5);
    drawMiniHeadlight(204, 8, bhOk ? headlightMode : 0);
    drawFontCenter(&FreeSansBold9pt7b, txt, 266, 18, tc);
  }
}

void updateHoldBar(unsigned long now) {
  bool show = false;
  float ratio = 0.0f;
  uint16_t col = C_AMBER;

  if (btnPageDown && !btnPagePowerHandled) {
    unsigned long h = now - btnPageDownMs;
    if (!bikeOn) {
      if (h >= 120) {
        show  = true;
        ratio = constrain((float)h / (float)BTN_POWER_ON_HOLD_MS, 0.0f, 1.0f);
        col   = C_OK;
      }
    } else if (h >= 120 && h < BTN_ARM_HOLD_MS) {
      show  = true;
      ratio = constrain((float)h / (float)BTN_ARM_HOLD_MS, 0.0f, 1.0f);
      col   = isArmed ? C_OK : C_AMBER;
    } else if (h >= BTN_ARM_HOLD_MS && !isArmed && theftLevel == 0 && !sosActive) {
      show  = true;
      ratio = constrain((float)(h - BTN_ARM_HOLD_MS) / (float)(BTN_POWER_OFF_HOLD_MS - BTN_ARM_HOLD_MS), 0.0f, 1.0f);
      col   = C_RED;
    }
  }

  if (show) {
    int px = (int)roundf(ratio * 228.0f);
    if (!holdBarOn || col != prevHoldCol) {
      holdBarOn = true; prevHoldCol = col; prevHoldPx = 0;
      tft.fillRect(46, 235, 228, 2, C_TRACK);
    }
    if (px > prevHoldPx) {
      tft.fillRect(46 + prevHoldPx, 235, px - prevHoldPx, 2, col);
      prevHoldPx = px;
    }
  } else if (holdBarOn) {
    holdBarOn = false; prevHoldPx = -1; prevStr[7][0] = '\0';
  }
}

void updateFooter(unsigned long now, const char* defaultTxt, uint16_t defaultFg = C_SUBTEXT, bool allowAlerts = false) {
  if (allowAlerts && fallPending && !isArmed) {
    float targetSec = (fallHadImpact ? FALL_CONFIRM_IMPACT_MS : FALL_CONFIRM_STATIC_MS) / 1000.0f;
    float heldSec   = constrain((now - fallStartMs) / 1000.0f, 0.0f, targetSec);
    int fKey = 2000 + (int)roundf(heldSec * 10.0f);
    if (fKey != prevInt[13]) {
      prevInt[13] = fKey;
      prevStr[7][0] = '\0';
      drawTile(6, 217, 308, 20, C_RED_DARK, 5);
      tft.drawRoundRect(6, 217, 308, 20, 5, C_RED);
      char fb[28];
      snprintf(fb, sizeof(fb), "Bao nga: %.1f/%.1fs", heldSec, targetSec);
      drawFontLeft(&FreeSansBold9pt7b, fb, 14, 231, C_HEADLIGHT);
      int bw = 114;
      int fw = (int)roundf((targetSec > 0.0f ? heldSec / targetSec : 0.0f) * bw);
      tft.fillRoundRect(190, 224, bw, 6, 2, C_TRACK);
      if (fw > 0) tft.fillRoundRect(190, 224, fw, 6, 2, C_RED);
    }
    return;
  }

  prevInt[13] = -9999;
  char i2cBuf[36];
  const char* msg = defaultTxt;
  uint16_t tc = defaultFg;
  uint16_t bg = C_SURFACE;
  uint16_t bd = C_BORDER;

  bool hasToast = (toastMsg[0] != '\0' && (now - lastToastMs < 3000));
  if (allowAlerts && fallLatch && !isArmed) {
    msg = "Dung thang xe <=40 do de reset SOS"; tc = C_AMBER; bg = C_AMBER_DARK; bd = C_AMBER;
  } else if (allowAlerts && slipperyTurnWarn) {
    msg = "Duong tron - Giam goc nghieng!"; tc = C_AMBER; bg = C_AMBER_DARK; bd = C_AMBER;
  } else if (hasToast) {
    msg = toastMsg; tc = C_TEXT; bg = C_SURFACE2; bd = C_LINE;
  } else if (allowAlerts && (!mpuOk || !ahtOk || !bmpOk || !bhOk)) {
    snprintf(i2cBuf, sizeof(i2cBuf), "Loi I2C:%s%s%s%s",
             mpuOk ? "" : " MPU", ahtOk ? "" : " AHT",
             bmpOk ? "" : " BMP", bhOk  ? "" : " LUX");
    msg = i2cBuf; tc = C_RED; bg = C_RED_DARK; bd = C_RED;
  }

  if (strcmp(prevStr[7], msg) != 0) {
    strncpy(prevStr[7], msg, sizeof(prevStr[7]) - 1);
    prevStr[7][sizeof(prevStr[7]) - 1] = '\0';
    drawTile(6, 217, 308, 20, bg, 5);
    tft.drawRoundRect(6, 217, 308, 20, 5, bd);
    drawFontCenter(&FreeSans9pt7b, msg, 160, 231, tc);
    if (holdBarOn && prevHoldPx >= 0) {
      tft.fillRect(46, 235, 228, 2, C_TRACK);
      tft.fillRect(46, 235, prevHoldPx, 2, prevHoldCol);
    }
  }
}

// ===================== 7. SPRITE DONG HO GOC NGHIENG +-90 DO =====================
void rotPt(float lx, float ly, float s, float c, int cx, int cy, int &ox, int &oy) {
  ox = cx + (int)roundf(lx * c - ly * s);
  oy = cy + (int)roundf(lx * s + ly * c);
}

void updateLeanCanvas() {
  int lI = mpuOk ? (int)roundf(constrain(rollDeg, -90.0f, 90.0f)) : 999;
  int pL = (int)roundf(constrain(peakLeftDeg,  0.0f, 90.0f));
  int pR = (int)roundf(constrain(peakRightDeg, 0.0f, 90.0f));
  if (lI == prevInt[1] && pL == prevInt[2] && pR == prevInt[3]) return;
  prevInt[1] = lI; prevInt[2] = pL; prevInt[3] = pR;

  if (!leanCanvas || !leanCanvas->getBuffer()) return;

  const int cx = 92, cy = 92;
  const float rIn = 50.0f, rOut = 63.0f;

  int ab = mpuOk ? abs(lI) : 0;
  uint16_t activeCol = (!mpuOk) ? C_DIM : ((ab >= 55) ? C_RED : ((ab >= 35 || slipperyTurnWarn) ? C_AMBER : C_TEXT));
  uint16_t accentCol = (!mpuOk) ? C_RED : ((ab >= 55) ? C_RED : ((ab >= 35 || slipperyTurnWarn) ? C_AMBER : C_OK));

  leanCanvas->fillScreen(C_BG);
  leanCanvas->fillRoundRect(0, 0, LEAN_W, LEAN_H, 6, C_SURFACE);
  leanCanvas->drawRoundRect(0, 0, LEAN_W, LEAN_H, 6, C_BORDER);
  leanCanvas->fillRect(12, 0, 28, 2, accentCol);

  for (int i = 0; i < 36; i++) {
    float a0  = -90.0f + i * 5.0f;
    float a1  = a0 + 5.0f;
    float mid = (a0 + a1) * 0.5f;
    bool active = mpuOk && ((lI > 0 && mid >= 0.0f && a0 < (float)lI) ||
                            (lI < 0 && mid <= 0.0f && a1 > (float)lI));
    uint16_t col = active ? activeCol : ((fabsf(mid) > 55.0f) ? C_RED_DARK : C_TRACK);
    float rad0 = (a0 + 0.5f - 90.0f) * DEG_TO_RAD;
    float rad1 = (a1 - 0.5f - 90.0f) * DEG_TO_RAD;

    int x0i = cx + (int)roundf(rIn  * cosf(rad0)), y0i = cy + (int)roundf(rIn  * sinf(rad0));
    int x0o = cx + (int)roundf(rOut * cosf(rad0)), y0o = cy + (int)roundf(rOut * sinf(rad0));
    int x1i = cx + (int)roundf(rIn  * cosf(rad1)), y1i = cy + (int)roundf(rIn  * sinf(rad1));
    int x1o = cx + (int)roundf(rOut * cosf(rad1)), y1o = cy + (int)roundf(rOut * sinf(rad1));
    leanCanvas->fillTriangle(x0i, y0i, x0o, y0o, x1o, y1o, col);
    leanCanvas->fillTriangle(x0i, y0i, x1o, y1o, x1i, y1i, col);
  }

  for (int deg = -90; deg <= 90; deg += 5) {
    float rad = (deg - 90.0f) * DEG_TO_RAD;
    bool maj = (deg % 15 == 0);
    float t0 = rOut + 2.0f, t1 = rOut + (maj ? 8.0f : 5.0f);
    uint16_t tc = (abs(deg) >= 55) ? C_RED : (maj ? C_SUBTEXT : C_DIM);
    leanCanvas->drawLine(cx + (int)roundf(t0 * cosf(rad)), cy + (int)roundf(t0 * sinf(rad)),
                         cx + (int)roundf(t1 * cosf(rad)), cy + (int)roundf(t1 * sinf(rad)), tc);
  }

  const int lblDegs[7]  = { -90, -60, -30, 0, 30, 60, 90 };
  const char* lblTxt[7] = { "90", "60", "30", "0", "30", "60", "90" };
  leanCanvas->setFont(NULL);
  leanCanvas->setTextSize(1);
  for (int i = 0; i < 7; i++) {
    float rad = (lblDegs[i] - 90.0f) * DEG_TO_RAD;
    int tw = (int)strlen(lblTxt[i]) * 6;
    int lx = cx + (int)roundf(79.0f * cosf(rad)) - tw / 2;
    int ly = (lblDegs[i] == 0) ? 6 : (cy + (int)roundf(79.0f * sinf(rad)) - 4);
    if (lx < 4) lx = 4;
    if (lx > LEAN_W - 4 - tw) lx = LEAN_W - 4 - tw;
    leanCanvas->setTextColor((abs(lblDegs[i]) >= 60) ? C_RED : C_SUBTEXT);
    leanCanvas->setCursor(lx, ly);
    leanCanvas->print(lblTxt[i]);
  }

  const int pDegs[2] = { -pL, pR };
  for (int i = 0; i < 2; i++) {
    if (abs(pDegs[i]) >= 2) {
      float rad = (pDegs[i] - 90.0f) * DEG_TO_RAD;
      uint16_t pc = (abs(pDegs[i]) >= 55) ? C_RED : C_AMBER;
      leanCanvas->drawLine(cx + (int)roundf(48.0f * cosf(rad)), cy + (int)roundf(48.0f * sinf(rad)),
                           cx + (int)roundf(65.0f * cosf(rad)), cy + (int)roundf(65.0f * sinf(rad)), pc);
    }
  }

  leanCanvas->drawFastHLine(29, cy, 126, C_LINE);
  if (mpuOk) {
    float rad = (float)lI * DEG_TO_RAD;
    float s = sinf(rad), c = cosf(rad);
    int tipX, tipY, blX, blY, brX, brY;
    rotPt( 0.0f, -44.0f, s, c, cx, cy, tipX, tipY);
    rotPt(-2.2f,  -4.0f, s, c, cx, cy, blX, blY);
    rotPt( 2.2f,  -4.0f, s, c, cx, cy, brX, brY);
    leanCanvas->fillTriangle(tipX, tipY, blX, blY, brX, brY, activeCol);
  }
  leanCanvas->fillCircle(cx, cy, 5, C_SURFACE2);
  leanCanvas->drawCircle(cx, cy, 5, C_LINE);
  leanCanvas->fillCircle(cx, cy, 2, activeCol);

  char b[12];
  snprintf(b, sizeof(b), "T:%d", pL);
  leanCanvas->setTextColor(pL >= 55 ? C_RED : (pL >= 35 ? C_AMBER : C_OK));
  leanCanvas->setCursor(10, 105); leanCanvas->print(b);

  leanCanvas->setTextColor(C_SUBTEXT);
  leanCanvas->setCursor(71, 105); leanCanvas->print("NGHIENG");

  snprintf(b, sizeof(b), "P:%d", pR);
  leanCanvas->setTextColor(pR >= 55 ? C_RED : (pR >= 35 ? C_AMBER : C_OK));
  leanCanvas->setCursor(174 - (int)strlen(b) * 6, 105); leanCanvas->print(b);

  tft.drawRGBBitmap(LEAN_CANVAS_X, LEAN_CANVAS_Y, leanCanvas->getBuffer(), LEAN_W, LEAN_H);
}

// ===================== 8. GIAO DIEN 7 TRANG THAI OEM FREESANS =====================
ScreenMode getActiveScreenMode() {
  if (!bikeOn)                return UI_OFF;
  if (sosActive && !sosSent)  return UI_SOS_COUNTDOWN;
  if (sosActive && sosSent)   return UI_SOS_SENT;
  if (theftLevel == 2)        return UI_THEFT_ALARM;
  if (isArmed)                return UI_ARMED;
  return (currentPage == 0) ? UI_TAB1 : UI_TAB2;
}

void drawStaticScreen(ScreenMode mode) {
  tft.fillScreen(C_BG);
  resetUiCaches();

  if (mode == UI_OFF) {
    drawHeader(0, "TAT XE", C_SUBTEXT, false);
    drawOemCard(6, 33, 308, 179, C_RED, false, true);
    drawBigPowerIcon(160, 82, 21, C_SUBTEXT, C_RED);
    drawFontCenter(&FreeSansBold18pt7b, "DA TAT XE", 160, 142, C_TEXT);
    drawFontCenter(&FreeSans9pt7b, "Che do nghi - Den & Coi tat", 160, 165, C_SUBTEXT);
    drawTile(54, 178, 212, 24, C_SURFACE2, 5);
    drawFontCenter(&FreeSansBold9pt7b, "Giu Nut Den 2.5s de bat", 160, 194, C_TEXT);
  }
  else if (mode == UI_SOS_COUNTDOWN) {
    drawHeader(0, "CANH BAO SOS", C_RED, false);
    drawTile(6, 33, 168, 179, C_RED_DARK, 6);
    tft.drawRoundRect(6, 33, 168, 179, 6, C_RED);
    drawFontCenter(&FreeSansBold9pt7b, "Dem nguoc SOS", 90, 52, C_SUBTEXT);
    drawFontCenter(&FreeSans9pt7b, "Coi tat khi dem", 90, 200, C_SUBTEXT);

    drawOemCard(180, 33, 134, 82, C_RED);
    drawFontLeft(&FreeSansBold9pt7b, "Goc nghieng", 190, 50, C_SUBTEXT);
    drawFontLeft(&FreeSans9pt7b, "Het 0s: Hu coi", 190, 106, C_AMBER);

    drawTile(180, 121, 134, 91, C_RED, 6);
    drawFontCenter(&FreeSansBold12pt7b, "NUT DO", 247, 152, C_TEXT);
    drawFontCenter(&FreeSansBold12pt7b, "HUY SOS", 247, 178, C_HEADLIGHT);
    drawFontCenter(&FreeSans9pt7b, "Bam de huy", 247, 200, C_TEXT);
  }
  else if (mode == UI_SOS_SENT) {
    drawHeader(0, "DA KICH HOAT SOS", C_RED, false);
    drawTile(6, 33, 308, 179, C_RED_DARK, 6);
    tft.drawRoundRect(6, 33, 308, 179, 6, C_RED);
    drawFontCenter(&FreeSansBold18pt7b, "SOS KHAN CAP", 160, 74, C_HEADLIGHT);
    drawFontCenter(&FreeSans9pt7b,
                   ENABLE_TELEGRAM_SOS ? "Da gui canh bao Telegram" : "Phat hien xe nga qua thoi gian cho",
                   160, 102, C_TEXT);
    drawFontCenter(&FreeSansBold12pt7b, "COI DANG BAO DONG!", 160, 134, C_RED);
    drawTile(50, 154, 220, 40, C_RED, 6);
    drawFontCenter(&FreeSansBold12pt7b, "BAM NUT DO TAT COI", 160, 179, C_TEXT);
  }
  else if (mode == UI_THEFT_ALARM) {
    drawHeader(0, "BAO DONG", C_RED, false);
    drawTile(6, 33, 308, 114, C_RED_DARK, 6);
    tft.drawRoundRect(6, 33, 308, 114, 6, C_RED);
    drawFontCenter(&FreeSansBold12pt7b,
                   (level2Source == LVL2_EXTREME_TILT) ? "XE BI DI CHUYEN!" : "PHAT HIEN XAM NHAP!",
                   160, 58, C_HEADLIGHT);

    drawOemCard(6,   153, 151, 59, C_AMBER);
    drawOemCard(163, 153, 151, 59, C_RED);
    drawFontCenter(&FreeSansBold9pt7b, "Goc lech",   81, 171, C_SUBTEXT);
    drawFontCenter(&FreeSansBold9pt7b, "Rung dong", 238, 171, C_SUBTEXT);
  }
  else if (mode == UI_ARMED) {
    drawHeader(0, "KHOA XE", C_AMBER, false);
    drawOemCard(6, 33, 308, 118, C_AMBER, true, true);

    const int cx[3]  = { 6, 111, 215 };
    const int cw[3]  = { 99, 98, 99 };
    const char* lb[3] = { "Goc lech", "Rung dong", "Tinh trang" };
    for (int i = 0; i < 3; i++) {
      drawOemCard(cx[i], 157, cw[i], 55, (i == 2) ? C_OK : C_BORDER);
      drawFontCenter(&FreeSansBold9pt7b, lb[i], cx[i] + cw[i] / 2, 174, C_SUBTEXT);
    }
  }
  else if (mode == UI_TAB1) {
    drawHeader(0, "BAT XE", C_OK, true);

    drawOemCard(196, 33, 118, 120, C_OK);
    drawFontCenter(&FreeSansBold9pt7b, "Nghieng", 255, 51, C_SUBTEXT);

    drawOemCard(6, 159, 308, 53, C_OK);
    drawFontLeft(&FreeSansBold9pt7b, "Anh sang", 34, 178, C_SUBTEXT);
    const int bx = 16, bw = 288;
    int xOn  = bx + (int)roundf((LUX_DARK_ON  / LUX_BAR_MAX) * bw);
    int xOff = bx + (int)roundf((LUX_DARK_OFF / LUX_BAR_MAX) * bw);
    int xFog = bx + (int)roundf((LUX_FOG_ON   / LUX_BAR_MAX) * bw);
    char lb[16];
    snprintf(lb, sizeof(lb), "%.0f BAT", LUX_DARK_ON);
    drawMicroCenter(lb, xOn, 199, C_HEADLIGHT);
    snprintf(lb, sizeof(lb), "%.0f TAT", LUX_DARK_OFF);
    drawMicroCenter(lb, xOff, 199, C_OK);
    snprintf(lb, sizeof(lb), "%.0f SUONG", LUX_FOG_ON);
    drawMicroCenter(lb, xFog, 199, C_AMBER);
    snprintf(lb, sizeof(lb), "%.0f+", LUX_BAR_MAX);
    drawMicroRight(lb, bx + bw, 199, C_DIM);
  }
  else if (mode == UI_TAB2) {
    drawHeader(1, "CHI TIET", C_TEXT, true);

    drawOemCard(6, 33, 151, 90, C_OK);
    drawFontLeft(&FreeSansBold9pt7b, "Nhiet do", 16, 50, C_SUBTEXT);
    drawFontLeft(&FreeSans9pt7b, "Do am", 16, 107, C_SUBTEXT);

    drawOemCard(163, 33, 151, 90, C_OK);
    drawFontLeft(&FreeSansBold9pt7b, "Ap suat", 173, 50, C_SUBTEXT);
    drawFontLeft(&FreeSans9pt7b, "Do cao", 173, 107, C_SUBTEXT);

    drawOemCard(6, 129, 162, 83, C_OK);
    drawFontLeft(&FreeSansBold9pt7b, "Nghieng max", 16, 146, C_SUBTEXT);
    drawFontLeft(&FreeSansBold9pt7b, "T", 16, 177, C_SUBTEXT);
    drawFontRight(&FreeSansBold9pt7b, "P", 158, 177, C_SUBTEXT);

    drawOemCard(174, 129, 140, 83, C_OK);
    drawFontLeft(&FreeSansBold9pt7b, "He thong", 184, 146, C_SUBTEXT);
    drawTile(182, 154, 124, 24, C_SURFACE2, 5);
    drawFontLeft(&FreeSansBold9pt7b, "Bao nga", 205, 170, C_TEXT);
    drawTile(182, 182, 124, 24, C_SURFACE2, 5);
    drawFontLeft(&FreeSansBold9pt7b, "Den pha", 205, 198, C_TEXT);
  }
}

void drawDynamicScreen(ScreenMode mode, unsigned long now) {
  char buf[36];
  bool pulse = ((now / 450) % 2) == 0;
  int vibCnt = getVibPulseCount(now);

  updateHeaderBadge(mode);

  if (mode == UI_OFF) {
    updateFooter(now, "Giu Nut Den 2.5s de bat lai xe", C_SUBTEXT);
  }
  else if (mode == UI_SOS_COUNTDOWN) {
    if (sosCountdown != prevInt[4]) {
      prevInt[4] = sosCountdown;
      uint16_t nc = (sosCountdown <= 10) ? C_RED : ((sosCountdown <= 20) ? C_AMBER : C_HEADLIGHT);
      tft.fillRect(16, 66, 148, 114, C_RED_DARK);
      snprintf(buf, sizeof(buf), "%ds", sosCountdown);
      drawFontCenter(&FreeSansBold24pt7b, buf, 90, 124, nc);
      tft.fillRoundRect(22, 152, 136, 10, 3, C_TRACK);
      int fw = (int)roundf(((float)sosCountdown / (float)SOS_DURATION_SEC) * 136.0f);
      if (fw > 0) tft.fillRoundRect(22, 152, fw, 10, 3, nc);
    }
    int degI = mpuOk ? (int)roundf(fmaxf(fabsf(rollDeg), fabsf(pitchDeg))) : -1;
    if (degI != prevInt[5]) {
      prevInt[5] = degI;
      tft.fillRect(186, 56, 122, 36, C_SURFACE);
      if (mpuOk) {
        snprintf(buf, sizeof(buf), "%d", degI);
        int w = drawFontLeft(&FreeSansBold18pt7b, buf, 190, 86, C_RED);
        drawDegreeDot(190 + w + 5, 66, 3, C_RED);
      } else {
        drawFontLeft(&FreeSansBold12pt7b, "Loi MPU", 190, 82, C_RED);
      }
    }
    updateFooter(now, "Bam Nut Do (GPIO 17) de huy SOS", C_HEADLIGHT);
  }
  else if (mode == UI_SOS_SENT) {
    updateFooter(now, "Bam Nut Do (GPIO 17) de tat coi", C_HEADLIGHT);
  }
  else if (mode == UI_THEFT_ALARM) {
    unsigned long phaseDur = alarmCooldown ? ALARM_COOLDOWN_MS : ALARM_CYCLE_MS;
    unsigned long elapsed  = now - alarmPhaseStartMs;
    int remSec = alarmExhausted ? -1 : ((elapsed < phaseDur) ? (int)((phaseDur - elapsed + 999) / 1000) : 0);
    int aKey = (remSec + 2) * 16 + alarmCycleCount * 4 + (alarmCooldown ? 1 : 0) + (alarmExhausted ? 2 : 0);
    if (aKey != prevInt[4]) {
      prevInt[4] = aKey;
      tft.fillRect(16, 68, 288, 70, C_RED_DARK);
      uint16_t col = (alarmExhausted || alarmCooldown) ? C_AMBER : C_RED;
      if (alarmExhausted)     snprintf(buf, sizeof(buf), "Da ngat coi (het %d chu ky)", MAX_ALARM_CYCLES);
      else if (alarmCooldown) snprintf(buf, sizeof(buf), "Tam nghi - Chu ky %d/%d", alarmCycleCount, MAX_ALARM_CYCLES);
      else                    snprintf(buf, sizeof(buf), "Dang hu coi - Chu ky %d/%d", alarmCycleCount, MAX_ALARM_CYCLES);
      drawFontCenter(&FreeSans9pt7b, buf, 160, 84, C_TEXT);

      if (alarmExhausted) {
        drawFontCenter(&FreeSansBold18pt7b, "DA NGAT", 160, 118, C_AMBER);
      } else {
        snprintf(buf, sizeof(buf), "%ds", remSec);
        drawFontCenter(&FreeSansBold18pt7b, buf, 160, 118, col);
      }
      tft.fillRoundRect(24, 128, 272, 8, 3, C_TRACK);
      float ratio = (!alarmExhausted && phaseDur > 0 && elapsed < phaseDur) ? (float)(phaseDur - elapsed) / (float)phaseDur : 0.0f;
      int fw = (int)roundf(ratio * 272.0f);
      if (fw > 0) tft.fillRoundRect(24, 128, fw, 8, 3, col);
    }

    int d10 = (int)roundf(angleDelta * 10.0f);
    if (d10 != prevInt[5]) {
      prevInt[5] = d10;
      tft.fillRect(18, 179, 128, 28, C_SURFACE);
      snprintf(buf, sizeof(buf), "%.1f", angleDelta);
      int wd = getFontWidth(&FreeSansBold12pt7b, buf);
      int dx = 81 - (wd + 8) / 2;
      drawFontLeft(&FreeSansBold12pt7b, buf, dx, 200, C_AMBER);
      drawDegreeDot(dx + wd + 4, 188, 2, C_AMBER);
    }
    if (vibCnt != prevInt[6]) {
      prevInt[6] = vibCnt;
      tft.fillRect(174, 179, 128, 28, C_SURFACE);
      snprintf(buf, sizeof(buf), "%d / %d", vibCnt, VIB_PULSES_TRIGGER);
      drawFontCenter(&FreeSansBold12pt7b, buf, 238, 200, vibCnt > 0 ? C_RED : C_TEXT);
    }
    updateFooter(now, "Giu Nut Den 1s de tat & mo khoa", C_HEADLIGHT);
  }
  else if (mode == UI_ARMED) {
    bool warn     = (theftLevel == 1);
    bool inSettle = (now - armStartMs <= ARM_SETTLE_MS);
    int pk = (pulse ? 1 : 0) | (warn ? 2 : 0) | (inSettle ? 4 : 0) | ((int)prewarnSource << 3);
    if (pk != prevInt[4]) {
      prevInt[4] = pk;
      uint16_t ac = warn ? C_RED : C_AMBER;
      tft.drawRoundRect(6, 33, 308, 118, 6, ac);
      tft.fillRect(124, 33, 72, 2, ac);
      tft.fillRect(116, 40, 88, 58, C_SURFACE);
      drawBigPadlockIcon(160, 68, warn, pulse);
      tft.fillRect(24, 98, 272, 48, C_SURFACE);
      drawFontCenter(&FreeSansBold18pt7b, "CHONG TROM", 160, 122, ac);
      const char* sub = "Xe da khoa - Dang canh giac";
      if (inSettle) sub = "Dang on dinh cam bien (3s)...";
      else if (warn && prewarnSource == 1) sub = "Phat hien nguoi gan xe (PIR)";
      else if (warn) sub = "Co rung / nghieng xe nhe";
      drawFontCenter(&FreeSans9pt7b, sub, 160, 142, warn ? C_AMBER : C_SUBTEXT);
    }

    int d10 = mpuOk ? (int)roundf(angleDelta * 10.0f) : -1;
    if (d10 != prevInt[5]) {
      prevInt[5] = d10;
      tft.fillRect(14, 181, 83, 25, C_SURFACE);
      if (mpuOk) {
        snprintf(buf, sizeof(buf), "%.1f", angleDelta);
        uint16_t dc = (angleDelta > TAMPER_ANGLE_DEG) ? C_RED : C_TEXT;
        int wd = getFontWidth(&FreeSansBold12pt7b, buf);
        int dx = 55 - (wd + 8) / 2;
        drawFontLeft(&FreeSansBold12pt7b, buf, dx, 201, dc);
        drawDegreeDot(dx + wd + 4, 189, 2, dc);
      } else {
        drawFontCenter(&FreeSansBold9pt7b, "LOI", 55, 200, C_RED);
      }
    }

    if (vibCnt != prevInt[6]) {
      prevInt[6] = vibCnt;
      tft.fillRect(117, 183, 86, 22, C_SURFACE);
      for (int i = 0; i < 4; i++) {
        uint16_t fc = (i < vibCnt) ? (vibCnt >= 3 ? C_RED : C_AMBER) : C_TRACK;
        tft.fillRoundRect(126 + i * 17, 188, 13, 13, 2, fc);
      }
    }

    int stKey = warn ? (pulse ? 2 : 1) : 0;
    if (stKey != prevInt[7]) {
      prevInt[7] = stKey;
      tft.fillRect(227, 157, 28, 2, warn ? C_RED : C_OK);
      tft.fillRect(220, 183, 89, 24, C_SURFACE);
      if (warn) {
        drawTile(223, 186, 83, 20, pulse ? C_RED : C_RED_DARK, 4);
        drawFontCenter(&FreeSansBold9pt7b, "Canh bao!", 264, 200, C_TEXT);
      } else {
        tft.fillCircle(233, 196, 3, C_OK);
        drawFontCenter(&FreeSansBold9pt7b, "An toan", 269, 200, C_OK);
      }
    }
    updateFooter(now, "Giu Nut Den 1s de mo khoa xe", warn ? C_RED : C_AMBER);
  }
  else if (mode == UI_TAB1) {
    updateLeanCanvas();

    // 1. So goc nghieng lon + o huong + trang thai FreeSansBold9pt
    int lI = mpuOk ? (int)roundf(constrain(rollDeg, -90.0f, 90.0f)) : 999;
    int ab = mpuOk ? abs(lI) : 0;
    uint16_t nFg = (!mpuOk) ? C_RED : ((ab >= 55) ? C_RED : ((ab >= 35 || slipperyTurnWarn) ? C_AMBER : C_TEXT));
    snprintf(buf, sizeof(buf), "%d_%u_%d", ab, nFg, mpuOk ? 1 : 0);
    if (strcmp(prevStr[0], buf) != 0) {
      strncpy(prevStr[0], buf, 35); prevStr[0][35] = '\0';
      tft.fillRect(202, 58, 106, 42, C_SURFACE);
      if (mpuOk) {
        char nb[6]; snprintf(nb, sizeof(nb), "%d", ab);
        int wn = getFontWidth(&FreeSansBold24pt7b, nb);
        int nx = 255 - (wn + 10) / 2;
        drawFontLeft(&FreeSansBold24pt7b, nb, nx, 95, nFg);
        drawDegreeDot(nx + wn + 6, 68, 3, nFg);
      } else {
        drawFontCenter(&FreeSansBold18pt7b, "LOI", 255, 90, C_RED);
      }
    }

    int dirCode = (!mpuOk) ? 9 : ((lI <= -2) ? -1 : ((lI >= 2) ? 1 : 0));
    int tier    = (!mpuOk) ? 3 : ((ab >= 55) ? 2 : ((ab >= 35 || slipperyTurnWarn) ? 1 : 0));
    int dKey    = (dirCode + 2) * 16 + tier * 2 + (slipperyTurnWarn ? 1 : 0);
    if (dKey != prevInt[4]) {
      prevInt[4] = dKey;
      uint16_t sCol = (!mpuOk || tier == 2) ? C_RED : ((tier == 1) ? C_AMBER : C_OK);
      tft.fillRect(208, 33, 28, 2, sCol);

      uint16_t pBg = C_SURFACE2, pTxt = C_TEXT;
      if (tier >= 2)         { pBg = C_RED_DARK;   pTxt = C_RED;   }
      else if (tier == 1)    { pBg = C_AMBER_DARK; pTxt = C_AMBER; }
      else if (dirCode == 0) { pBg = C_OK_DARK;    pTxt = C_OK;    }

      drawTile(206, 105, 98, 22, pBg, 5);
      if (!mpuOk) {
        drawFontCenter(&FreeSansBold9pt7b, "MPU6050", 255, 120, C_RED);
      } else if (dirCode == -1) {
        tft.fillTriangle(216, 116, 223, 112, 223, 120, pTxt);
        drawFontCenter(&FreeSansBold9pt7b, "TRAI", 260, 120, pTxt);
      } else if (dirCode == 1) {
        drawFontCenter(&FreeSansBold9pt7b, "PHAI", 250, 120, pTxt);
        tft.fillTriangle(294, 116, 287, 112, 287, 120, pTxt);
      } else {
        drawFontCenter(&FreeSansBold9pt7b, "THANG", 255, 120, pTxt);
      }

      tft.fillRect(202, 130, 106, 20, C_SURFACE);
      const char* sTxt = (!mpuOk) ? "Mat I2C" : ((tier == 2) ? "Nguy hiem!" : (slipperyTurnWarn ? "Duong tron" : ((tier == 1) ? "Nghieng sau" : "An toan")));
      drawFontCenter(&FreeSansBold9pt7b, sTxt, 255, 144, sCol);
    }

    // 2. Thanh ANH SANG + Icon Mat troi + 3 vach nguong 40 / 120 / 250 / 400+
    int lxInt = bhOk ? (int)roundf(luxVal) : -1;
    int lKey  = lxInt * 16 + headlightMode * 4 + (fogOrWetRoad ? 2 : 0) + (bhOk ? 1 : 0);
    if (lKey != prevInt[5]) {
      prevInt[5] = lKey;
      uint16_t lAcc = (!bhOk) ? C_RED : ((headlightMode == 1) ? C_HEADLIGHT : ((headlightMode == 2) ? C_AMBER : C_OK));
      tft.fillRect(18, 159, 28, 2, lAcc);
      tft.fillRect(12, 165, 18, 16, C_SURFACE);
      drawMiniSunIcon(16, 167, lAcc);

      tft.fillRect(114, 164, 194, 18, C_SURFACE);
      const char* stTxt = (!bhOk) ? "Loi BH1750" : ((headlightMode == 1) ? "Toi - Bat den" : ((headlightMode == 2) ? "Mo - Den suong" : "Sang - Tat den"));
      drawFontCenter(&FreeSansBold9pt7b, stTxt, 180, 178, lAcc);

      if (!bhOk)              snprintf(buf, sizeof(buf), "-- lx");
      else if (luxVal >= 1000) snprintf(buf, sizeof(buf), "%.1fk lx", luxVal / 1000.0f);
      else                    snprintf(buf, sizeof(buf), "%d lx", lxInt);
      drawFontRight(&FreeSansBold9pt7b, buf, 304, 178, bhOk ? C_TEXT : C_RED);

      const int bx = 16, by = 187, bw = 288, bh = 6;
      tft.fillRoundRect(bx, by, bw, bh, 2, C_TRACK);
      int fw   = bhOk ? (int)roundf(constrain(luxVal / LUX_BAR_MAX, 0.0f, 1.0f) * bw) : 0;
      int xOn  = bx + (int)roundf((LUX_DARK_ON  / LUX_BAR_MAX) * bw);
      int xOff = bx + (int)roundf((LUX_DARK_OFF / LUX_BAR_MAX) * bw);
      int xFog = bx + (int)roundf((LUX_FOG_ON   / LUX_BAR_MAX) * bw);
      for (int px = 0; px < fw; px++) {
        int cur = bx + px;
        uint16_t fc = (cur < xOn) ? C_HEADLIGHT : ((cur < xOff) ? C_AMBER : ((cur < xFog) ? (fogOrWetRoad ? C_AMBER : C_OK) : C_OK));
        tft.drawFastVLine(cur, by, bh, fc);
      }

      const int tickX[3]      = { xOn, xOff, xFog };
      const uint16_t tickC[3] = { C_HEADLIGHT, C_OK, C_AMBER };
      for (int i = 0; i < 3; i++) {
        tft.drawFastVLine(tickX[i], by - 3, bh + 6, tickC[i]);
        if (tickX[i] < bx + fw) tft.drawFastVLine(tickX[i], by, bh, C_BG);
      }
    }

    updateFooter(now, "Den: Tab 2  |  1s: Khoa  |  3s: Tat", C_SUBTEXT, true);
  }
  else if (mode == UI_TAB2) {
    bool envOk = (ahtOk || bmpOk);

    // 1. O tren trai: Nhiet do / Do am / Kho-Am
    int tKey = envOk ? (int)roundf(tempC * 10.0f) : -999;
    int hKey = (ahtOk ? (int)roundf(humPct) : -1) * 8 + (fogOrWetRoad ? 4 : 0) + (ahtOk ? 2 : 0) + (bmpOk ? 1 : 0);
    if (tKey != prevInt[4] || hKey != prevInt[5]) {
      prevInt[4] = tKey; prevInt[5] = hKey;
      uint16_t acc = (!envOk) ? C_RED : ((ahtOk && fogOrWetRoad) ? C_AMBER : C_OK);
      tft.fillRect(18, 33, 28, 2, acc);

      tft.fillRect(88, 37, 64, 17, C_SURFACE);
      if (ahtOk)      drawFontRight(&FreeSansBold9pt7b, fogOrWetRoad ? "Am uot" : "Kho rao", 148, 50, fogOrWetRoad ? C_AMBER : C_OK);
      else if (bmpOk) drawFontRight(&FreeSansBold9pt7b, "BMP280", 148, 50, C_DIM);
      else            drawFontRight(&FreeSansBold9pt7b, "Loi I2C", 148, 50, C_RED);

      tft.fillRect(12, 57, 138, 32, C_SURFACE);
      if (envOk) {
        snprintf(buf, sizeof(buf), "%.1f", tempC);
        uint16_t tCol = (tempC >= 33.0f) ? C_AMBER : C_TEXT;
        int wt = drawFontLeft(&FreeSansBold18pt7b, buf, 16, 84, tCol);
        drawDegreeDot(16 + wt + 4, 74, 2, C_SUBTEXT);
        drawFontLeft(&FreeSansBold9pt7b, "C", 16 + wt + 8, 84, C_SUBTEXT);
      } else {
        drawFontLeft(&FreeSansBold18pt7b, "--.-", 16, 84, C_RED);
      }

      tft.fillRect(94, 94, 58, 16, C_SURFACE);
      if (ahtOk) {
        snprintf(buf, sizeof(buf), "%.0f%%", humPct);
        drawFontRight(&FreeSansBold9pt7b, buf, 148, 107, humPct >= 90.0f ? C_AMBER : C_TEXT);
      } else {
        drawFontRight(&FreeSansBold9pt7b, "--%", 148, 107, C_RED);
      }

      tft.fillRoundRect(16, 113, 132, 3, 1, C_TRACK);
      if (ahtOk) {
        int hw = (int)roundf(constrain(humPct, 0.0f, 100.0f) / 100.0f * 132.0f);
        if (hw > 0) tft.fillRoundRect(16, 113, hw, 3, 1, humPct >= 90.0f ? C_AMBER : C_OK);
      }
    }

    // 2. O tren phai: Ap suat & Do cao (doi xung 100% voi Nhiet do)
    int pKey = bmpOk ? (int)roundf(pressHpa * 10.0f) : -1;
    if (pKey != prevInt[6]) {
      prevInt[6] = pKey;
      bool pLow = (pressHpa < 1002.0f);
      tft.fillRect(175, 33, 28, 2, (!bmpOk) ? C_RED : (pLow ? C_AMBER : C_OK));
      tft.fillRect(240, 37, 68, 17, C_SURFACE);
      tft.fillRect(169, 57, 138, 32, C_SURFACE);
      tft.fillRect(240, 94, 68, 16, C_SURFACE);
      tft.fillRoundRect(173, 113, 132, 3, 1, C_TRACK);
      if (bmpOk) {
        drawFontRight(&FreeSansBold9pt7b, pLow ? "Sap mua" : "On dinh", 305, 50, pLow ? C_AMBER : C_OK);
        snprintf(buf, sizeof(buf), "%.0f", pressHpa);
        int wp = drawFontLeft(&FreeSansBold18pt7b, buf, 173, 84, C_TEXT);
        drawFontLeft(&FreeSansBold9pt7b, "hPa", 173 + wp + 5, 84, C_SUBTEXT);
        float dAlt = 44330.0f * (1.0f - powf(pressHpa / basePressHpa, 0.1903f));
        snprintf(buf, sizeof(buf), "%+.0f m", dAlt);
        drawFontRight(&FreeSansBold9pt7b, buf, 305, 107, C_TEXT);
        int pw = (int)roundf(constrain((pressHpa - 980.0f) / 60.0f, 0.0f, 1.0f) * 132.0f);
        if (pw > 0) tft.fillRoundRect(173, 113, pw, 3, 1, pLow ? C_AMBER : C_OK);
        tft.drawFastVLine(173 + (int)roundf((1013.0f - 980.0f) / 60.0f * 132.0f), 112, 5, C_SUBTEXT);
      } else {
        drawFontRight(&FreeSansBold9pt7b, "Loi I2C", 305, 50, C_RED);
        drawFontLeft(&FreeSansBold18pt7b, "---", 173, 84, C_RED);
        drawFontRight(&FreeSansBold9pt7b, "--", 305, 107, C_RED);
      }
    }

    // 3. O duoi phai: He thong (Icon + Nhan dam + Den bao tron)
    int fallSt = !mpuOk ? 0 : ((fabsf(rollDeg) >= FALL_ANGLE_DEG || fabsf(pitchDeg) >= FALL_ANGLE_DEG || fallPending) ? 2 : 1);
    int fKey   = fallSt * 2 + ((fallSt == 2 && pulse) ? 1 : 0);
    if (fKey != prevInt[10]) {
      prevInt[10] = fKey;
      uint16_t sIconCol = (fallSt == 0) ? C_DIM : ((fallSt == 1) ? C_OK : C_RED);
      tft.fillRect(186, 159, 12, 13, C_SURFACE2);
      drawMiniShieldIcon(188, 160, sIconCol);
      if (fallSt == 0)      drawStatusLamp(293, 166, C_SURFACE2, C_SURFACE,  C_LINE, C_DIM,  2);
      else if (fallSt == 1) drawStatusLamp(293, 166, C_SURFACE2, C_OK_DARK,  C_OK,   C_OK,   3);
      else if (pulse)       drawStatusLamp(293, 166, C_SURFACE2, C_RED,      C_RED,  C_TEXT, 2);
      else                  drawStatusLamp(293, 166, C_SURFACE2, C_RED_DARK, C_RED,  C_RED,  3);
    }

    int hLampKey = (bhOk ? headlightMode : 0) * 2 + (bhOk ? 1 : 0);
    if (hLampKey != prevInt[7]) {
      prevInt[7] = hLampKey;
      tft.fillRect(184, 187, 18, 13, C_SURFACE2);
      drawMiniHeadlight(184, 188, bhOk ? headlightMode : 0);
      if (!bhOk || headlightMode == 0) drawStatusLamp(293, 194, C_SURFACE2, C_SURFACE, C_LINE, C_DIM, 2);
      else                             drawStatusLamp(293, 194, C_SURFACE2, C_OK_DARK, C_OK,   C_OK,  3);
    }

    // 4. O duoi trai: Nghieng max +-90 do (Mau OEM Xanh / Ho phach / Do)
    int pL = (int)roundf(constrain(peakLeftDeg,  0.0f, 90.0f));
    int pR = (int)roundf(constrain(peakRightDeg, 0.0f, 90.0f));
    if (pL != prevInt[8] || pR != prevInt[9]) {
      prevInt[8] = pL; prevInt[9] = pR;
      int pMax = (pL > pR) ? pL : pR;
      uint16_t cL   = (pL >= 55)   ? C_RED : ((pL >= 35)   ? C_AMBER : C_OK);
      uint16_t cR   = (pR >= 55)   ? C_RED : ((pR >= 35)   ? C_AMBER : C_OK);
      uint16_t cAcc = (pMax >= 55) ? C_RED : ((pMax >= 35) ? C_AMBER : C_OK);
      tft.fillRect(18, 129, 28, 2, cAcc);

      tft.fillRect(28, 157, 54, 24, C_SURFACE);
      snprintf(buf, sizeof(buf), "%d", pL);
      int wLt = drawFontLeft(&FreeSansBold12pt7b, buf, 30, 177, cL);
      drawDegreeDot(30 + wLt + 4, 166, 2, cL);

      tft.fillRect(90, 157, 56, 24, C_SURFACE);
      snprintf(buf, sizeof(buf), "%d", pR);
      int wRt = getFontWidth(&FreeSansBold12pt7b, buf);
      drawFontLeft(&FreeSansBold12pt7b, buf, 138 - wRt, 177, cR);
      drawDegreeDot(142, 166, 2, cR);

      tft.fillRoundRect(16, 194, 68, 6, 2, C_TRACK);
      tft.fillRoundRect(90, 194, 68, 6, 2, C_TRACK);
      int bL = (int)roundf((pL / 90.0f) * 68.0f);
      int bR = (int)roundf((pR / 90.0f) * 68.0f);
      if (bL > 0) tft.fillRoundRect(84 - bL, 194, bL, 6, 2, cL);
      if (bR > 0) tft.fillRoundRect(90, 194, bR, 6, 2, cR);
      tft.drawFastVLine(87, 191, 12, C_SUBTEXT);
    }

    updateFooter(now, "Den: Tab 1  |  1s: Khoa  |  3s: Tat", C_SUBTEXT, true);
  }

  updateHoldBar(now);
}

// ===================== 9. DIEU KHIEN NUT DEN / BOOT & NUT DO =====================
void wakeStandbyScreen(unsigned long now) {
  if (!standbyScreenOn) {
    tft.sendCommand(ILI9341_DISPON);
    standbyScreenOn = true;
    lastDrawnMode   = -1;
    needRedraw      = true;
  }
  standbyMsgUntilMs = now + POWER_MSG_MS;
}

void handleArmOrDisarmToggle(unsigned long now) {
  if (sosActive) {
    startFeedbackBeep(450, 120, now);
    showToast("BAM NUT DO HUY SOS!", now);
    return;
  }
  if (theftLevel > 0) {
    clearTheftState();
    isArmed = false; currentPage = 0;
    peakLeftDeg = 0.0f; peakRightDeg = 0.0f;
    lightChangePending = false;
    startFeedbackBeep(1000, 140, now);
    showToast("DA TAT BAO DONG & MO KHOA", now);
    needRedraw = true;
    return;
  }

  isArmed = !isArmed;
  clearTheftState();
  lightChangePending = false;
  peakLeftDeg = 0.0f; peakRightDeg = 0.0f;
  if (isArmed) {
    armStartMs       = now;
    pirEverHigh      = false; pirLastHighMs = 0;
    impactValid      = false;
    fallPending      = false; fallHadImpact = false; fallLatch = false;
    slipperyTurnWarn = false; slipBeepOn    = false;
    headlightMode    = 0;
    setHeadlight(false);
    captureBaseline();
    startFeedbackBeep(1600, 120, now);
    showToast("DA KHOA CHONG TROM", now);
  } else {
    currentPage = 0;
    startFeedbackBeep(1000, 140, now);
    showToast("DA MO KHOA XE", now);
  }
  needRedraw = true;
}

void handleBikePowerToggle(unsigned long now) {
  if (bikeOn) {
    if (sosActive) {
      startFeedbackBeep(450, 140, now);
      showToast("BAM NUT DO HUY SOS!", now);
      return;
    }
    if (isArmed || theftLevel > 0) {
      startFeedbackBeep(450, 140, now);
      showToast("DANG KHOA! GIU 1s DE MO", now);
      return;
    }
    bikeOn = false;
    headlightMode = 0; lightChangePending = false;
    fallPending = false; fallHadImpact = false; fallLatch = false;
    slipperyTurnWarn = false; slipBeepOn = false;
    setHeadlight(false);
    digitalWrite(LED_RED, LOW);
    buzzerOff();
    startFeedbackBeep(600, 220, now);
    standbyScreenOn   = true;
    standbyMsgUntilMs = now + POWER_MSG_MS;
    lastDrawnMode     = -1;
    needRedraw        = true;
    Serial.println("[POWER] DA TAT XE (Standby).");
  } else {
    bikeOn = true;
    standbyScreenOn = false;
    tft.sendCommand(ILI9341_DISPON);
    currentPage = 0;
    peakLeftDeg = 0.0f; peakRightDeg = 0.0f;
    lightChangePending = false;
    startFeedbackBeep(1400, 140, now);
    showToast("DA BAT XE!", now);
    lastDrawnMode = -1;
    needRedraw    = true;
    Serial.println("[POWER] DA BAT XE.");
  }
}

// ===================== 10. SETUP & LOOP =====================
void drawBootProgress(float ratio, uint16_t col) {
  tft.fillRoundRect(68, 148, 184, 6, 3, C_TRACK);
  int fw = (int)roundf(constrain(ratio, 0.0f, 1.0f) * 184.0f);
  if (fw > 0) tft.fillRoundRect(68, 148, fw, 6, 3, col);
}

void setup() {
  Serial.begin(115200);
  delay(250);
  Serial.println("\n=== SMART 2-WHEELER V6 OEM (ESP32-S3 - FREESANS 320x240) ===");

  pinMode(TFT_CS, OUTPUT);     digitalWrite(TFT_CS, HIGH);
  pinMode(LED_YELLOW, OUTPUT); digitalWrite(LED_YELLOW, LOW);
  pinMode(LED_RED, OUTPUT);    digitalWrite(LED_RED, LOW);
  pinMode(BUZZER_PIN, OUTPUT); buzzerOff();
  pinMode(PIR_PIN, INPUT);
  pinMode(BTN_PAGE, INPUT_PULLUP);
  pinMode(BTN_CANCEL, INPUT_PULLUP);
  pinMode(BTN_BOOT, INPUT_PULLUP);

  resetVibHistory();

  leanCanvas = new GFXcanvas16(LEAN_W, LEAN_H);
  if (leanCanvas && leanCanvas->getBuffer()) leanCanvas->setTextWrap(false);

  tftSPI.begin(TFT_SCK, TFT_MISO, TFT_MOSI, TFT_CS);
  tft.begin(TFT_SPI_HZ);
  tft.setRotation(TFT_ROTATION);
  tft.setTextWrap(false);
  tft.fillScreen(C_BG);

  // Man hinh khoi dong OEM FreeSans
  drawTile(32, 54, 256, 132, C_SURFACE, 6);
  drawFontCenter(&FreeSansBold12pt7b, "SMART 2-WHEELER", 160, 92, C_TEXT);
  tft.drawFastHLine(76, 108, 168, C_LINE);
  drawMicroCenter("KHOI TAO CAM BIEN I2C...", 160, 124, C_SUBTEXT);
  drawBootProgress(0.25f, C_TEXT);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);
  scanI2CBus();

  Serial.println(initMpu(true) ? "[OK] MPU6050/6500" : "[ERR] MPU -> auto retry 10s");
  drawBootProgress(0.50f, C_TEXT);

  Serial.println(initAht()     ? "[OK] AHT20"        : "[ERR] AHT20 -> auto retry 10s");
  Serial.println(initBmp()     ? "[OK] BMP280"       : "[ERR] BMP280 -> auto retry 10s");
  drawBootProgress(0.75f, C_TEXT);

  Serial.println(initBh1750()  ? "[OK] BH1750"       : "[ERR] BH1750 -> auto retry 10s");
  drawBootProgress(1.00f, C_OK);

#if ENABLE_TELEGRAM_SOS
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) delay(250);
  Serial.println(WiFi.status() == WL_CONNECTED ? "[WiFi] Connected" : "[WiFi] Offline");
#endif

  delay(400);
  lastDrawnMode = -1;
  needRedraw    = true;
}

void loop() {
  unsigned long now = millis();

  // Ket thuc bip phan hoi
  if (feedbackBeepActive && (now - feedbackBeepStartMs >= feedbackBeepDurMs)) {
    feedbackBeepActive = false;
    buzzerOff();
  }

  // 0. Tu thu ket noi lai cam bien I2C moi 10s
  if (now - lastRetryMs >= SENSOR_RETRY_MS) {
    lastRetryMs = now;
    if (!mpuOk && initMpu(!isArmed)) Serial.printf("[RETRY] MPU OK (0x%02X)\n", mpuWhoAmI);
    if (!ahtOk && initAht())         Serial.println("[RETRY] AHT20 OK");
    if (!bmpOk && initBmp())         Serial.printf("[RETRY] BMP280 OK (0x%02X)\n", bmpAddr);
    if (!bhOk  && initBh1750())      Serial.printf("[RETRY] BH1750 OK (0x%02X)\n", bhAddr);
  }

  // 1A. Nut Den (GPIO 16) song song BOOT (GPIO 0)
  bool pagePressed = (digitalRead(BTN_PAGE) == LOW) || (digitalRead(BTN_BOOT) == LOW);
  if (pagePressed) {
    if (!btnPageDown) {
      btnPageDown = true; btnPageArmNotified = false; btnPagePowerHandled = false;
      btnPageDownMs = now;
      if (!bikeOn) wakeStandbyScreen(now);
    } else {
      unsigned long held = now - btnPageDownMs;
      if (!bikeOn) standbyMsgUntilMs = now + POWER_MSG_MS;
      if (bikeOn && !btnPageArmNotified && held >= BTN_ARM_HOLD_MS) {
        btnPageArmNotified = true;
        if (!sosActive) startFeedbackBeep(1200, 60, now);
      }
      unsigned long powerThresh = bikeOn ? BTN_POWER_OFF_HOLD_MS : BTN_POWER_ON_HOLD_MS;
      if (!btnPagePowerHandled && held >= powerThresh) {
        btnPagePowerHandled = true;
        handleBikePowerToggle(now);
      }
    }
  } else if (btnPageDown) {
    unsigned long held = now - btnPageDownMs;
    btnPageDown = false;
    if (!btnPagePowerHandled && held >= BTN_DEBOUNCE_MS) {
      if (!bikeOn) {
        wakeStandbyScreen(now);
      } else if (held >= BTN_ARM_HOLD_MS) {
        handleArmOrDisarmToggle(now);
      } else if (!sosActive && !isArmed && theftLevel == 0) {
        currentPage = (currentPage + 1) % 2;
        needRedraw  = true;
      }
    }
  }

  // 1B. Nut Do (GPIO 17): CHI huy / tat SOS
  if (now - lastCancelBtnMs > 250 && digitalRead(BTN_CANCEL) == LOW) {
    lastCancelBtnMs = now;
    if (!bikeOn) {
      wakeStandbyScreen(now);
    } else if (sosActive) {
      clearSosState();
      if (mpuOk && (fabsf(rollDeg) > UPRIGHT_DEG || fabsf(pitchDeg) > UPRIGHT_DEG)) fallLatch = true;
      startFeedbackBeep(900, 120, now);
      showToast("DA HUY CANH BAO SOS!", now);
      needRedraw = true;
    } else if (theftLevel > 0) {
      showToast("GIU NUT DEN >= 1s DE TAT!", now);
    } else {
      showToast("NUT DO CHI DUNG HUY SOS", now);
    }
  }

  // Che do TAT XE (Standby): hien man DA TAT XE trong 3s roi ngu man hinh
  if (!bikeOn) {
    if (standbyScreenOn) {
      if (needRedraw || lastDrawnMode != (int)UI_OFF) {
        needRedraw    = false;
        lastDrawnMode = (int)UI_OFF;
        drawStaticScreen(UI_OFF);
        drawDynamicScreen(UI_OFF, now);
        lastUiMs = now;
      } else if (now - lastUiMs >= UI_INTERVAL_MS) {
        lastUiMs = now;
        drawDynamicScreen(UI_OFF, now);
      }
      if (!btnPageDown && (long)(now - standbyMsgUntilMs) >= 0) {
        standbyScreenOn = false;
        tft.fillScreen(C_BG);
        tft.sendCommand(ILI9341_DISPOFF);
      }
    }
    return;
  }

  // 2A. Doc MPU6050 / MPU6500 (50 Hz) + tinh Peak Trai/Phai & va cham
  if (mpuOk && (now - lastMpuMs >= MPU_INTERVAL_MS)) {
    lastMpuMs = now;
    float ax, ay, az, gx, gy, gz;
    if (mpuReadBurst(ax, ay, az, gx, gy, gz)) {
      mpuFailCount = 0;
      accelMag = sqrtf(ax * ax + ay * ay + az * az);
      gyroMag  = sqrtf(gx * gx + gy * gy + gz * gz);
      rollDeg  = atan2f(ay, az) * 180.0f / PI;
      pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;

      if (!isArmed) {
        if (rollDeg < 0.0f && -rollDeg <= 90.0f && -rollDeg > peakLeftDeg)  peakLeftDeg  = -rollDeg;
        if (rollDeg > 0.0f &&  rollDeg <= 90.0f &&  rollDeg > peakRightDeg) peakRightDeg =  rollDeg;
      }

      if (!accelEmaInit) { accelEma = accelMag; accelEmaInit = true; }
      dynAccel = fabsf(accelMag - accelEma);
      accelEma = 0.90f * accelEma + 0.10f * accelMag;

      if (dynAccel > IMPACT_DYN_ACCEL || gyroMag > IMPACT_GYRO_DPS) {
        impactValid  = true;
        lastImpactMs = now;
        if (fallPending) fallHadImpact = true;
      }

      if (isArmed) {
        float dRoll  = fabsf(rollDeg - baseRoll);
        float dPitch = fabsf(pitchDeg - basePitch);
        if (dRoll  > 180.0f) dRoll  = 360.0f - dRoll;
        if (dPitch > 180.0f) dPitch = 360.0f - dPitch;
        angleDelta = fmaxf(dRoll, dPitch);
        if ((now - armStartMs > ARM_SETTLE_MS) && !sosActive && theftLevel < 2) {
          if (dynAccel > VIB_DYN_ACCEL || gyroMag > VIB_GYRO_DPS) recordVibPulse(now);
        }
      } else {
        angleDelta = 0.0f;
      }
    } else if (++mpuFailCount >= 5) {
      mpuOk = false;
      Serial.println("[ERR] Mat ket noi MPU I2C");
    }
  }

  // 2B. Doc AHT20 + BMP280 (1.5s)
  if (!sosActive && theftLevel < 2 && (now - lastEnvMs >= ENV_INTERVAL_MS)) {
    lastEnvMs = now;
    bool gotAny = false;
    if (ahtOk) {
      sensors_event_t humEv, tempEv;
      if (aht.getEvent(&humEv, &tempEv) && !isnan(tempEv.temperature) && !isnan(humEv.relative_humidity)) {
        tempC        = tempEv.temperature;
        humPct       = humEv.relative_humidity;
        dewPointC    = calcDewPoint(tempC, humPct);
        fogOrWetRoad = ((humPct >= 90.0f) || ((tempC <= 24.0f) && ((tempC - dewPointC) <= 1.5f)));
        gotAny       = true;
      } else {
        ahtOk = false;
      }
    }
    if (bmpOk) {
      float p = bmp.readPressure() / 100.0f;
      float tBmp = bmp.readTemperature();
      if (!isnan(p) && p > 800.0f && p < 1100.0f) {
        pressHpa = p;
        if (!ahtOk && !isnan(tBmp)) tempC = tBmp;
        gotAny = true;
      } else {
        bmpOk = false;
      }
    }
    if (gotAny) {
      lastEnvSuccessMs = now;
    } else if (now - lastEnvSuccessMs > ENV_STALE_MS) {
      fogOrWetRoad = false;
      slipperyTurnWarn = false;
    }
  }

  // 2C. Doc BH1750, PIR & chay logic Sensor Fusion (4 Hz)
  if (now - lastSensorMs >= FUSION_INTERVAL_MS) {
    lastSensorMs = now;

    if (bhOk) {
      float lx = 0.0f;
      if (readBh1750Lux(lx)) luxVal = lx;
      else                   bhOk = false;
    }

    if (ENABLE_PIR) {
      bool pirReady = (now >= PIR_WARMUP_MS) && (!isArmed || (now - armStartMs > ARM_SETTLE_MS));
      pirState = pirReady ? digitalRead(PIR_PIN) : LOW;
      if (pirState == HIGH) { pirEverHigh = true; pirLastHighMs = now; }
    } else {
      pirState = LOW;
    }

    // Den pha tu dong (co do tre bat 1s / tat 5s)
    if (isArmed) {
      headlightMode = 0; lightChangePending = false;
      setHeadlight(false);
    } else if (bhOk) {
      int desiredMode = headlightMode;
      if (luxVal < LUX_DARK_ON)                             desiredMode = 1;
      else if (ahtOk && fogOrWetRoad && luxVal <= LUX_FOG_ON) desiredMode = 2;
      else if ((!ahtOk || !fogOrWetRoad) && luxVal > LUX_DARK_OFF) desiredMode = 0;
      else if (luxVal > LUX_BRIGHT_OFF)                     desiredMode = 0;

      if (desiredMode != headlightMode) {
        if (!lightChangePending || desiredMode != targetLightMode) {
          lightChangePending = true; targetLightMode = desiredMode; lightPendingSinceMs = now;
        } else {
          unsigned long delayNeed = (desiredMode == 0) ? LIGHT_OFF_DEBOUNCE_MS : LIGHT_ON_DEBOUNCE_MS;
          if (now - lightPendingSinceMs >= delayNeed) {
            headlightMode = desiredMode;
            lightChangePending = false;
            setHeadlight(headlightMode > 0);
          }
        }
      } else {
        lightChangePending = false;
      }
    }

    // Canh bao vao cua duong tron
    slipperyTurnWarn = (!isArmed && !sosActive && ahtOk && fogOrWetRoad && mpuOk &&
                        fabsf(rollDeg) > 25.0f && fabsf(rollDeg) <= FALL_ANGLE_DEG);

    // Phat hien xe nga & SOS
    if (!isArmed && !sosActive && mpuOk) {
      if (fallLatch) {
        if (fabsf(rollDeg) <= UPRIGHT_DEG && fabsf(pitchDeg) <= UPRIGHT_DEG) fallLatch = false;
      } else if (fabsf(rollDeg) > FALL_ANGLE_DEG || fabsf(pitchDeg) > FALL_ANGLE_DEG) {
        if (!fallPending) {
          fallPending   = true;
          fallStartMs   = now;
          fallHadImpact = (impactValid && (now - lastImpactMs <= IMPACT_MEMORY_MS));
        } else {
          unsigned long confirmMs = fallHadImpact ? FALL_CONFIRM_IMPACT_MS : FALL_CONFIRM_STATIC_MS;
          if (now - fallStartMs >= confirmMs) {
            sosActive = true; sosSent = false; telegramSentFlag = false;
            fallPending = false; clearTheftState();
            sosCountdown = SOS_DURATION_SEC; lastSosTickMs = now;
            needRedraw = true;
          }
        }
      } else if (fallPending) {
        fallPending = false; fallHadImpact = false;
      }
    } else if (fallPending) {
      fallPending = false; fallHadImpact = false;
    }

    // Chong trom 2 cap
    if (isArmed && !sosActive && (now - armStartMs > ARM_SETTLE_MS)) {
      bool pirRecent   = ENABLE_PIR ? (pirState == HIGH || (pirEverHigh && (now - pirLastHighMs < PIR_RECENT_MS))) : true;
      int  vibCnt      = getVibPulseCount(now);
      bool modTilt     = (mpuOk && angleDelta > TAMPER_ANGLE_DEG);
      bool extremeTilt = (mpuOk && angleDelta > EXTREME_ANGLE_DEG);

      if (theftLevel < 2) {
        if (modTilt && pirRecent) { if (!tamperPending) { tamperPending = true; tamperStartMs = now; } }
        else tamperPending = false;

        if (extremeTilt) { if (!extremeTiltPending) { extremeTiltPending = true; extremeTiltStartMs = now; } }
        else extremeTiltPending = false;

        bool hasMpuDisturb = (mpuOk && (vibCnt >= 1 || modTilt || extremeTilt));
        if (hasMpuDisturb) { mpuDisturbEver = true; lastMpuDisturbMs = now; }
        bool mpuRecent = (hasMpuDisturb || (mpuDisturbEver && (now - lastMpuDisturbMs < MPU_PREWARN_HOLD_MS)));

        if (modTilt && pirRecent && (now - tamperStartMs >= TAMPER_HOLD_MS)) {
          triggerTheftLevel2(now, LVL2_TAMPER, "Nghieng > 10 deg giu 1.5s");
        } else if (pirRecent && mpuOk && vibCnt >= VIB_PULSES_TRIGGER) {
          triggerTheftLevel2(now, LVL2_TAMPER, "Rung dong >= 4 xung / 3s");
        } else if (extremeTilt && (now - extremeTiltStartMs >= EXTREME_HOLD_MS)) {
          triggerTheftLevel2(now, LVL2_EXTREME_TILT, "Xe bi di chuyen > 25 deg giu 2.5s");
        } else {
          byte desiredSrc = 0;
          if (ENABLE_PIR) {
            if (pirRecent && mpuRecent) desiredSrc = 3;
            else if (pirState == HIGH)  desiredSrc = 1;
            else if (mpuRecent)         desiredSrc = 2;
            else if (theftLevel == 1 && pirEverHigh && (now - pirLastHighMs < PIR_PREWARN_MS)) desiredSrc = 1;
          } else if (mpuRecent) {
            desiredSrc = 2;
          }
          if (desiredSrc != 0) {
            theftLevel = 1; prewarnSource = desiredSrc;
            digitalWrite(LED_RED, HIGH);
            if (!feedbackBeepActive) buzzerOff();
          } else if (theftLevel == 1) {
            theftLevel = 0; prewarnSource = 0;
            digitalWrite(LED_RED, LOW);
          }
        }
      } else {
        if (!alarmExhausted && !alarmCooldown && (now - alarmPhaseStartMs >= ALARM_CYCLE_MS)) {
          buzzerOff(); digitalWrite(LED_RED, LOW); alarmPulseOn = false;
          if (alarmCycleCount >= MAX_ALARM_CYCLES) alarmExhausted = true;
          else { alarmCooldown = true; alarmPhaseStartMs = now; }
        } else if (alarmCooldown && (now - alarmPhaseStartMs >= ALARM_COOLDOWN_MS)) {
          bool stillDisturbed = ((!ENABLE_PIR || pirState == HIGH) && mpuOk && (angleDelta > TAMPER_ANGLE_DEG || vibCnt >= 2)) ||
                                (mpuOk && angleDelta > EXTREME_ANGLE_DEG);
          if (stillDisturbed) {
            alarmCooldown = false; alarmCycleCount++;
            alarmPhaseStartMs = now; lastAlarmTickMs = now;
            alarmWaitMs = 200; alarmPulseOn = true;
            digitalWrite(LED_RED, HIGH); buzzerOn(2400);
          } else {
            clearTheftState();
            needRedraw = true;
          }
        }
      }
    }
  }

  // 3. Dieu khien coi & LED theo uu tien
  if (sosActive && !sosSent) {
    if (now - lastSosTickMs >= 1000) {
      lastSosTickMs = now;
      if (--sosCountdown <= 0) {
        sosCountdown = 0; sosSent = true;
        feedbackBeepActive = false; slipBeepOn = false;
        lastAlarmTickMs = now; alarmWaitMs = 500; alarmPulseOn = true;
        digitalWrite(LED_RED, HIGH); buzzerOn(2200);
        needRedraw = true;
#if ENABLE_TELEGRAM_SOS
        if (!telegramSentFlag) { telegramSentFlag = true; sendTelegramSos(); }
#endif
      } else {
        digitalWrite(LED_RED, (sosCountdown % 2 == 0) ? HIGH : LOW);
      }
    }
  } else if (sosActive && sosSent) {
    if (now - lastAlarmTickMs >= alarmWaitMs) {
      lastAlarmTickMs = now; alarmPulseOn = !alarmPulseOn;
      if (alarmPulseOn) { alarmWaitMs = 500; digitalWrite(LED_RED, HIGH); buzzerOn(2200); }
      else              { alarmWaitMs = 300; digitalWrite(LED_RED, LOW);  buzzerOff(); }
    }
  } else if (theftLevel == 2) {
    if (!alarmCooldown && !alarmExhausted) {
      if (now - lastAlarmTickMs >= alarmWaitMs) {
        lastAlarmTickMs = now; alarmPulseOn = !alarmPulseOn;
        if (alarmPulseOn) { alarmWaitMs = 200; digitalWrite(LED_RED, HIGH); buzzerOn(2400); }
        else              { alarmWaitMs = 150; digitalWrite(LED_RED, LOW);  buzzerOff(); }
      }
    } else if (now - lastAlarmTickMs >= 500) {
      lastAlarmTickMs = now; alarmPulseOn = !alarmPulseOn;
      digitalWrite(LED_RED, alarmPulseOn ? HIGH : LOW);
    }
  } else if (theftLevel == 1) {
    digitalWrite(LED_RED, HIGH);
  } else if (slipperyTurnWarn) {
    if (!feedbackBeepActive) {
      if (slipBeepOn && (now - lastSlipBeepMs >= 80))         { slipBeepOn = false; buzzerOff(); }
      else if (!slipBeepOn && (now - lastSlipBeepMs >= 2500)) { lastSlipBeepMs = now; slipBeepOn = true; buzzerOn(1200); }
    }
  } else if (slipBeepOn) {
    slipBeepOn = false; buzzerOff();
  }

  // 4. Cap nhat giao dien khong nhap nhay (~15 FPS)
  ScreenMode mode = getActiveScreenMode();
  if (needRedraw || (int)mode != lastDrawnMode) {
    needRedraw    = false;
    lastDrawnMode = (int)mode;
    drawStaticScreen(mode);
    drawDynamicScreen(mode, now);
    lastUiMs = now;
  } else if (now - lastUiMs >= UI_INTERVAL_MS) {
    lastUiMs = now;
    drawDynamicScreen(mode, now);
  }
}
