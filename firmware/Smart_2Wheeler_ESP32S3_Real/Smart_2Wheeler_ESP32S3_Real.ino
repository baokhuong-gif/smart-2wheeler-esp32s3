/*
 * ============================================================================
 * SMART 2-WHEELER V5 — PHIEN BAN NAP MACH THAT (ESP32-S3-DevKitC-1 N16R8)
 * Khop 100% so do chan phan cung nhom + Nut Den (Tab / Khoa-Mo / Bat-Tat xe)
 * ============================================================================
 * So do chan:
 *   - TFT ILI9341 (HSPI 4 MHz): CS=10, MOSI=11, SCK=12, DC=13, RST=15, MISO=-1
 *                               VCC/LED/GND noi 3.3V/GND (kiem tra jumper 3.3V/5V)
 *   - Bus I2C (100 kHz, timeout 50 ms): SDA=8, SCL=9 (3.3V/GND)
 *       + MPU6050 / MPU6500 : 0x68 (doc thanh ghi truc tiep, khong ken WHO_AM_I)
 *       + BH1750 (Lux)      : tu quet 0x23 hoac 0x5C (doc I2C truc tiep)
 *       + AHT20 (Nhiet/Am)  : 0x38 (thu vien Adafruit_AHTX0)
 *       + BMP280 (Ap suat)  : tu quet 0x76 hoac 0x77 (thu vien Adafruit_BMP280)
 *   - Den pha tu dong       : LED_YELLOW = GPIO 4 (tro 220-330 ohm -> GND)
 *   - Den canh bao SOS/Trom : LED_RED    = GPIO 5 (tro 220-330 ohm -> GND)
 *   - Coi bao dong          : BUZZER_PIN = GPIO 6 (USE_ACTIVE_BUZZER = false)
 *   - Nut Den (BTN_PAGE)    : GPIO 16 <-> GND (INPUT_PULLUP)
 *       + Bam ngan (<1s)    : Doi 3 Tab Dashboard
 *       + Giu 1s..3s (tha)  : Khoa / Mo chong trom & Tat bao dong
 *       + Giu >= 3s (2.5s bat): Bat / Tat xe (Standby)
 *   - Nut Do (BTN_CANCEL)   : GPIO 17 <-> GND (INPUT_PULLUP) -> CHI huy/tat SOS
 *   - Nut BOOT onboard      : GPIO 0  -> dieu khien song song voi Nut Den de test
 *   - Du phong PIR / MH-B   : GPIO 7  (ENABLE_PIR = false)
 *
 * Chi can cai 4 thu vien trong Arduino IDE (Library Manager):
 *   1. Adafruit GFX Library      (by Adafruit)
 *   2. Adafruit ILI9341          (by Adafruit)
 *   3. Adafruit AHTX0            (by Adafruit)
 *   4. Adafruit BMP280 Library   (by Adafruit)
 * ============================================================================
 */

#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>
#include <cmath>
#include <cstring>

// ===================== TUY CHON GUI SOS QUA WI-FI TELEGRAM =====================
// Mac dinh = 0 (chay Offline on dinh). Doi thanh 1 va dien thong tin khi can.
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

// ===================== CAU HINH CHAN (GIU NGUYEN SO DO NHOM) =====================
// 1. Man hinh TFT ILI9341 (HSPI 4 MHz, chi ghi du lieu -> MISO = -1)
#define TFT_CS       10
#define TFT_MOSI     11
#define TFT_SCK      12
#define TFT_DC       13
#define TFT_RST      15
#define TFT_MISO     -1

// 2. Bus I2C dung chung (100 kHz, timeout 50 ms)
#define I2C_SDA       8
#define I2C_SCL       9

// 3. Dau ra Den & Coi
#define LED_YELLOW    4  // Den pha tu dong (tat cung khi khoa xe / tat may)
#define LED_RED       5  // Den canh bao chong trom & SOS
#define BUZZER_PIN    6  // Coi bao dong (tone/noTone)

// 4. Nut nhan (INPUT_PULLUP - nhan noi GND la LOW)
#define BTN_PAGE     16  // Nut Den: Ngan=Doi Tab | Giu 1s=Khoa/Mo | Giu 3s=Bat/Tat xe
#define BTN_CANCEL   17  // Nut Do : CHI huy / tat SOS xe nga
#define BTN_BOOT      0  // Nut BOOT onboard: dieu khien song song voi Nut Den

// 5. Du phong PIR / MH-B (tranh GPIO 6 cua coi)
#define PIR_PIN       7

// ===================== TUY CHINH PHAN CUNG =====================
// false = dung tone()/noTone() (an toan cho coi thu dong, coi chu dong van keu)
const bool          USE_ACTIVE_BUZZER = false;

// Dang tat PIR theo so do nhom; khi nao gan PIR vao GPIO 7 thi doi thanh true
const bool          ENABLE_PIR        = false;
const unsigned long PIR_WARMUP_MS     = 45000; // 45s on dinh neu bat HC-SR501 that

// Huong hien thi TFT: 0 = doc 240x320 (khop bo cuc 3 tab Dashboard V5)
const uint8_t       TFT_ROTATION      = 0;
const uint32_t      TFT_SPI_HZ        = 4000000UL; // HSPI 4 MHz on dinh breadboard

// Dia chi I2C MPU6050 / MPU6500
const uint8_t       MPU_ADDR          = 0x68;

// ===================== BANG MAU DASHBOARD (RGB565) =====================
#define C_BG        0x0000
#define C_CARD      0x18E3
#define C_CARD_ALT  0x0861
#define C_CARD_RED  0x2000
#define C_CARD_AMB  0x2100
#define C_BTN_RED   0x9800
#define C_BTN_CYAN  0x024B
#define C_BTN_GRN   0x0262
#define C_BORDER    0x4A69
#define C_HDR_BLUE  0x0255
#define C_HDR_GRN   0x0347
#define C_HDR_PURP  0x40F0
#define C_HDR_AMB   0xC2C0
#define C_HDR_RED   0xB800
#define C_RED       0xF800
#define C_AMBER     0xFC80
#define C_YELLOW    0xFFE0
#define C_GREEN     0x07E0
#define C_CYAN      0x07FF
#define C_WHITE     0xFFFF
#define C_MUTED     0xAD55
#define C_BAR_BG    0x3186

// ===================== MA NGUON CANH BAO =====================
const byte LVL2_TAMPER       = 0;
const byte LVL2_EXTREME_TILT = 1;

// ===================== THAM SO NGUONG SENSOR FUSION =====================
const int           SOS_DURATION_SEC       = 60;    // Doi tam thanh 10 de test nhanh, xong tra ve 60
const float         FALL_ANGLE_DEG         = 55.0f;
const float         UPRIGHT_DEG            = 40.0f;
const unsigned long FALL_CONFIRM_IMPACT_MS = 2000;  // Nga CO va cham dong -> xac nhan nhanh 2s
const unsigned long FALL_CONFIRM_STATIC_MS = 5000;  // Nga tinh/do tai cho -> cho 5s
const unsigned long IMPACT_MEMORY_MS       = 5000;
const float         IMPACT_DYN_ACCEL       = 6.0f;
const float         IMPACT_GYRO_DPS        = 120.0f;

// Chong trom 2 cap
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

// Chu ky hu coi chong trom (tranh can binh ac-quy)
const unsigned long ALARM_CYCLE_MS         = 30000;
const unsigned long ALARM_COOLDOWN_MS      = 10000;
const int           MAX_ALARM_CYCLES       = 3;

// Den pha tu dong theo BH1750 (Lux CANG THAP la CANG TOI)
const float         LUX_DARK_ON            = 40.0f;   // < 40 lx (troi toi/ham) -> bat TOI
const float         LUX_DARK_OFF           = 120.0f;  // > 120 lx (kho rao, sang lai) -> tat
const float         LUX_FOG_ON             = 250.0f;  // <= 250 lx + suong mu -> bat SUONG
const float         LUX_BRIGHT_OFF         = 400.0f;  // > 400 lx (sang han) -> tat
const unsigned long LIGHT_ON_DEBOUNCE_MS   = 1000;    // Bat nhanh sau 1s
const unsigned long LIGHT_OFF_DEBOUNCE_MS  = 5000;    // Tat cham sau 5s chong nhay

// Chu ky doc & tu ket noi lai cam bien
const unsigned long MPU_INTERVAL_MS        = 20;    // 50 Hz
const unsigned long FUSION_INTERVAL_MS     = 250;   // 4 Hz
const unsigned long ENV_INTERVAL_MS        = 1500;  // Doc AHT20 + BMP280 moi 1.5s
const unsigned long ENV_STALE_MS           = 15000;
const unsigned long SENSOR_RETRY_MS        = 10000;

// Thoi gian nut nhan (Nut Den / BOOT)
const unsigned long BTN_DEBOUNCE_MS        = 40;
const unsigned long BTN_ARM_HOLD_MS        = 1000;  // Giu >= 1s (tha truoc 3s): Khoa/Mo & Tat bao dong
const unsigned long BTN_POWER_OFF_HOLD_MS  = 3000;  // Giu >= 3s khi dang bat: Tat may (Standby)
const unsigned long BTN_POWER_ON_HOLD_MS   = 2500;  // Giu >= 2.5s khi dang tat: Bat lai xe
const unsigned long POWER_MSG_MS           = 2200;  // Hien thong bao tat may 2.2s roi tat man hinh

// ===================== KHOI TAO DOI TUONG =====================
SPIClass tftSPI(HSPI);
Adafruit_ILI9341 tft = Adafruit_ILI9341(&tftSPI, TFT_DC, TFT_CS, TFT_RST);
Adafruit_AHTX0   aht;
Adafruit_BMP280  bmp(&Wire);

// ===================== BIEN TRANG THAI =====================
int  currentPage         = 0;     // 0: Tong quan, 1: Moi truong, 2: An toan / Chong trom
bool bikeOn              = true;  // true: Xe dang BAT | false: Xe dang TAT (Standby)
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

// Xung va cham (50 Hz)
bool impactValid         = false;
unsigned long lastImpactMs = 0;

// Chong trom 2 cap, chu ky hu & loc rung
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

// Cam bien quan tinh MPU6050 / MPU6500 (doc thanh ghi truc tiep)
bool    mpuOk         = false;
uint8_t mpuWhoAmI     = 0x00;
int     mpuFailCount  = 0;
bool    baselineValid = false;
bool    accelEmaInit  = false;
float   accelMag      = 9.81f;
float   accelEma      = 9.81f;
float   dynAccel      = 0.0f;
float   gyroMag       = 0.0f;
float   rollDeg       = 0.0f, pitchDeg  = 0.0f;
float   baseRoll      = 0.0f, basePitch = 0.0f;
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
int     headlightMode      = 0;  // 0: TAT, 1: TOI, 2: SUONG
int     targetLightMode    = 0;
bool    lightChangePending = false;
unsigned long lightPendingSinceMs = 0;

int  pirState = 0;

// Bo dem thoi gian & coi khong chan
unsigned long lastMpuMs       = 0;
unsigned long lastSensorMs    = 0;
unsigned long lastEnvMs       = 0;
unsigned long lastSosTickMs   = 0;
unsigned long lastAlarmTickMs = 0;
unsigned long lastAlarmUiMs   = 0;
unsigned long lastCancelBtnMs = 0;
unsigned long lastFallBarMs   = 0;
unsigned long lastToastMs     = 0;
unsigned long lastRetryMs     = 0;

bool          feedbackBeepActive  = false;
unsigned long feedbackBeepStartMs = 0;
unsigned long feedbackBeepDurMs   = 0;
bool          slipBeepOn          = false;
unsigned long lastSlipBeepMs      = 0;
bool          alarmPulseOn        = false;
char toastMsg[22] = "";

// Theo doi ve lai man hinh (chong nhay)
bool  needFullRedraw       = true;
float lastDrawnTemp        = -999, lastDrawnHum   = -999, lastDrawnPress = -999;
float lastDrawnLux         = -999;
float lastDrawnRoll        = -999, lastDrawnPitch = -999, lastDrawnDelta = -999;
float lastDrawnDynAccel    = -999, lastDrawnGyro  = -999;
int   lastDrawnPir         = -1,   lastDrawnLightMode = -1;
int   lastDrawnVib         = -1,   lastDrawnAlarmSec  = -1;
bool  lastDrawnArmed       = false, lastDrawnAhtOk = false, lastDrawnBmpOk = false;
bool  lastDrawnBhOk        = false, lastDrawnFog   = false, lastDrawnSlip  = false;
bool  lastDrawnFallPending = false, lastDrawnFallLatch = false;
bool  lastDrawnMpuOk       = false, lastDrawnSettle = false;

// ===================== DIEU KHIEN DEN PHA & COI =====================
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
  if ((sosActive && sosSent) || (theftLevel == 2 && !alarmCooldown && !alarmExhausted)) {
    return;
  }
  slipBeepOn          = false;
  feedbackBeepActive  = true;
  feedbackBeepStartMs = now;
  feedbackBeepDurMs   = durationMs;
  buzzerOn(freqHz);
}

// ===================== TUY CHON GUI TELEGRAM SOS =====================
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

// ===================== DRIVER I2C TRUC TIEP: MPU6050 / MPU6500 =====================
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
  Wire.write((uint8_t)0x3B); // ACCEL_XOUT_H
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

  // Scale: +/-8g -> 4096 LSB/g; +/-500 dps -> 65.5 LSB/(deg/s)
  const float ACC_SCALE = 9.80665f / 4096.0f;
  const float GYR_SCALE = 1.0f / 65.5f;
  ax = rawAx * ACC_SCALE;
  ay = rawAy * ACC_SCALE;
  az = rawAz * ACC_SCALE;
  gx = rawGx * GYR_SCALE;
  gy = rawGy * GYR_SCALE;
  gz = rawGz * GYR_SCALE;
  return true;
}

// ===================== DRIVER I2C TRUC TIEP: BH1750 (0x23 / 0x5C) =====================
bool initBh1750At(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)0x01); // Power On
  if (Wire.endTransmission() != 0) return false;
  delay(10);
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)0x10); // Continuous High-Res Mode (1 lx)
  return (Wire.endTransmission() == 0);
}

bool initBh1750() {
  if (initBh1750At(0x23)) { bhAddr = 0x23; bhOk = true; return true; }
  if (initBh1750At(0x5C)) { bhAddr = 0x5C; bhOk = true; return true; }
  bhAddr = 0x00;
  bhOk   = false;
  return false;
}

bool readBh1750Lux(float &outLux) {
  if (!bhOk || bhAddr == 0x00) return false;
  if (Wire.requestFrom(bhAddr, (uint8_t)2) != 2) return false;
  uint16_t raw = ((uint16_t)Wire.read() << 8) | Wire.read();
  outLux = raw / 1.2f;
  return true;
}

// ===================== BO DEM RUNG =====================
void resetVibHistory() {
  for (int i = 0; i < VIB_PULSES_TRIGGER; i++) {
    vibTimes[i] = 0;
    vibValid[i] = false;
  }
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
  lastVibPulseMs = now;
  vibTimes[vibIdx] = now;
  vibValid[vibIdx] = true;
  vibIdx = (vibIdx + 1) % VIB_PULSES_TRIGGER;
  int cnt = getVibPulseCount(now);
  Serial.printf("[RUNG] Xung dong %d/%d (dA=%.1f, G=%.0f) trong %.1fs\n",
                cnt, VIB_PULSES_TRIGGER, dynAccel, gyroMag, VIB_WINDOW_MS / 1000.0f);
}

// ===================== HAM PHU TRO =====================
float calcDewPoint(float T, float RH) {
  if (RH <= 1.0f) return -50.0f;
  const float a = 17.625f;
  const float b = 243.04f;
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
  Serial.printf("[KHOA] Luu moc baseline: Roll=%.1f | Pitch=%.1f | aNen=%.2f\n",
                baseRoll, basePitch, accelEma);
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
  currentPage        = 2;
  feedbackBeepActive = false;
  slipBeepOn         = false;
  alarmCycleCount    = 1;
  alarmCooldown      = false;
  alarmExhausted     = false;
  alarmPhaseStartMs  = now;
  lastAlarmTickMs    = now;
  lastAlarmUiMs      = now;
  lastDrawnAlarmSec  = -1;
  alarmWaitMs        = 200;
  alarmPulseOn       = true;
  digitalWrite(LED_RED, HIGH);
  buzzerOn(2400);
  needFullRedraw = true;
  Serial.printf("[CHONG TROM CAP 2] %s -> Bat chu ky hu 1/%d (%lus)\n",
                reason, MAX_ALARM_CYCLES, (unsigned long)(ALARM_CYCLE_MS / 1000));
}

void showToast(const char* msg, unsigned long now) {
  strncpy(toastMsg, msg, sizeof(toastMsg) - 1);
  toastMsg[sizeof(toastMsg) - 1] = '\0';
  lastToastMs = now;
  needFullRedraw = true;
}

// ===================== QUET I2C KHI KHOI DONG =====================
void scanI2CBus() {
  Serial.println("--- QUET BUS I2C (SDA=GPIO8, SCL=GPIO9, 100kHz, timeout 50ms) ---");
  int found = 0;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      found++;
      const char* tag = "Khac";
      if (addr == 0x23 || addr == 0x5C)      tag = "BH1750 (Anh sang Lux)";
      else if (addr == 0x38)                 tag = "AHT20 (Nhiet/Am)";
      else if (addr == 0x68 || addr == 0x69) tag = "MPU6050 / MPU6500";
      else if (addr == 0x76 || addr == 0x77) tag = "BMP280 (Ap suat/Nhiet)";
      Serial.printf("  [TIM THAY] 0x%02X -> %s\n", addr, tag);
    }
  }
  if (found == 0) {
    Serial.println("  [CANH BAO] Khong thay thiet bi I2C nao! Kiem tra 3.3V & SDA/SCL.");
  }
  Serial.println("------------------------------------------------------------------");
}

// ===================== KHOI TAO CAM BIEN (CO AUTO-RETRY) =====================
bool initMpu(bool captureBase) {
  if (!mpuWriteReg(0x6B, 0x00)) { mpuOk = false; return false; } // Wake up
  delay(20);
  mpuReadReg(0x75, mpuWhoAmI);                                   // Chi doc de log, KHONG ken WHO_AM_I
  if (!mpuWriteReg(0x1A, 0x04)) { mpuOk = false; return false; } // DLPF ~20 Hz
  if (!mpuWriteReg(0x1B, 0x08)) { mpuOk = false; return false; } // Gyro +/-500 dps
  if (!mpuWriteReg(0x1C, 0x10)) { mpuOk = false; return false; } // Accel +/-8g

  float ax, ay, az, gx, gy, gz;
  if (!mpuReadBurst(ax, ay, az, gx, gy, gz)) {
    mpuOk = false;
    return false;
  }
  mpuOk        = true;
  mpuFailCount = 0;
  accelMag     = sqrtf(ax * ax + ay * ay + az * az);
  accelEma     = accelMag;
  dynAccel     = 0.0f;
  gyroMag      = sqrtf(gx * gx + gy * gy + gz * gz);
  accelEmaInit = true;
  rollDeg      = atan2f(ay, az) * 180.0f / PI;
  pitchDeg     = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
  if (captureBase || !baselineValid) {
    captureBaseline();
  }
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
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_500);
    float p = bmp.readPressure() / 100.0f;
    if (p > 800.0f && p < 1100.0f) {
      pressHpa     = p;
      basePressHpa = p;
    }
  }
  return bmpOk;
}

// ===================== HELPER VE GIAO DIEN DASHBOARD =====================
void drawTextCenteredX(const char* text, int cx, int y, uint16_t color, uint8_t size = 2) {
  tft.setTextSize(size);
  tft.setTextColor(color);
  int x = cx - ((int)strlen(text) * 6 * size) / 2;
  if (x < 4) x = 4;
  tft.setCursor(x, y);
  tft.print(text);
}

void drawCard(int x, int y, int w, int h, uint16_t borderCol, uint16_t bgCol = C_CARD) {
  tft.fillRoundRect(x, y, w, h, 6, bgCol);
  tft.drawRoundRect(x, y, w, h, 6, borderCol);
}

void drawProgressBar(int x, int y, int w, int h, float ratio, uint16_t fillCol, uint16_t bgCol = C_BAR_BG) {
  if (ratio < 0.0f) ratio = 0.0f;
  if (ratio > 1.0f) ratio = 1.0f;
  tft.fillRoundRect(x, y, w, h, 4, bgCol);
  int fw = (int)((w - 2) * ratio);
  if (fw >= 8)     tft.fillRoundRect(x + 1, y + 1, fw, h - 2, 3, fillCol);
  else if (fw > 0) tft.fillRect(x + 1, y + 1, fw, h - 2, fillCol);
}

void drawWarnTriangle(int cx, int cy, uint16_t triCol, uint16_t markCol) {
  tft.fillTriangle(cx, cy - 9, cx - 10, cy + 8, cx + 10, cy + 8, triCol);
  tft.fillRect(cx - 1, cy - 3, 3, 6, markCol);
  tft.fillRect(cx - 1, cy + 5, 3, 2, markCol);
}

void drawLockIcon(int x, int y, bool locked, uint16_t color, uint16_t bgCut) {
  if (locked) {
    tft.drawRoundRect(x + 3, y, 10, 10, 4, color);
    tft.drawRoundRect(x + 4, y + 1, 8, 9, 3, color);
  } else {
    tft.drawRoundRect(x + 6, y, 10, 9, 4, color);
    tft.fillRect(x + 11, y + 5, 6, 4, bgCut);
  }
  tft.fillRoundRect(x, y + 7, 16, 12, 3, color);
  tft.fillCircle(x + 8, y + 12, 2, bgCut);
  tft.fillRect(x + 7, y + 13, 2, 4, bgCut);
}

void drawHeaderBar(const char* title, uint16_t bgCol, bool warnIcons = false) {
  tft.fillRect(0, 0, 240, 38, bgCol);
  tft.drawFastHLine(0, 38, 240, C_WHITE);
  if (warnIcons) {
    drawWarnTriangle(20, 19, C_YELLOW, bgCol);
    drawWarnTriangle(220, 19, C_YELLOW, bgCol);
  }
  drawTextCenteredX(title, 120, 11, C_WHITE, 2);
}

void drawTabPills(int activeTab, uint16_t activeCol) {
  for (int i = 0; i < 3; i++) {
    int x = 6 + i * 78;
    tft.fillRoundRect(x, 42, 72, 5, 2, (i == activeTab) ? activeCol : C_BAR_BG);
  }
}

void drawMetricCard(int x, int y, int w, int h, const char* label, const char* val, uint16_t valCol, uint16_t borderCol = C_BORDER) {
  drawCard(x, y, w, h, borderCol, C_CARD);
  int cx = x + w / 2;
  drawTextCenteredX(label, cx, y + 8, C_MUTED, 2);
  drawTextCenteredX(val, cx, y + 30, valCol, 2);
}

void drawBanner(int y, int h, const char* text, uint16_t bg, uint16_t border, uint16_t fg) {
  drawCard(6, y, 228, h, border, bg);
  drawTextCenteredX(text, 120, y + (h - 16) / 2, fg, 2);
}

void drawHealthPair(int y, const char* lbl1, bool ok1, const char* lbl2, bool ok2) {
  tft.setTextSize(2);
  tft.setCursor(16, y);
  tft.setTextColor(C_MUTED); tft.print(lbl1);
  tft.setTextColor(ok1 ? C_GREEN : C_RED);
  tft.print(ok1 ? "OK" : "ER");

  tft.setCursor(128, y);
  tft.setTextColor(C_MUTED); tft.print(lbl2);
  tft.setTextColor(ok2 ? C_GREEN : C_RED);
  tft.print(ok2 ? "OK" : "ER");
}

void updateSosCountdownBox(int secondsLeft) {
  char buf[8];
  snprintf(buf, sizeof(buf), "%ds", secondsLeft);
  tft.fillRect(20, 78, 200, 50, C_CARD_RED);
  uint16_t numCol = (secondsLeft <= 10) ? C_RED : ((secondsLeft <= 20) ? C_AMBER : C_YELLOW);
  drawTextCenteredX(buf, 120, 84, numCol, 5);
  float ratio = (float)secondsLeft / (float)SOS_DURATION_SEC;
  drawProgressBar(22, 136, 196, 10, ratio, numCol, 0x3800);
}

void updateTheftAlarmTimerUI(unsigned long now) {
  char buf[12];
  unsigned long phaseDur = alarmCooldown ? ALARM_COOLDOWN_MS : ALARM_CYCLE_MS;
  unsigned long elapsed  = now - alarmPhaseStartMs;
  int remSec = (elapsed < phaseDur) ? (int)((phaseDur - elapsed + 999) / 1000) : 0;
  float ratio = (phaseDur > 0 && elapsed < phaseDur) ? (float)(phaseDur - elapsed) / (float)phaseDur : 0.0f;

  if (alarmExhausted) {
    drawMetricCard(123, 142, 111, 50, "CON LAI", "NGAT", C_AMBER, C_BORDER);
    drawProgressBar(18, 224, 204, 8, 0.0f, C_AMBER, C_BAR_BG);
    return;
  }
  if (remSec == lastDrawnAlarmSec) return;
  lastDrawnAlarmSec = remSec;

  snprintf(buf, sizeof(buf), "%ds", remSec);
  tft.fillRect(128, 170, 101, 18, C_CARD);
  drawTextCenteredX(buf, 178, 172, alarmCooldown ? C_YELLOW : C_RED, 2);
  drawProgressBar(18, 224, 204, 8, ratio, alarmCooldown ? C_YELLOW : C_RED, C_BAR_BG);
}

void updateFallPendingBar(unsigned long now) {
  char buf[20];
  float targetSec = (fallHadImpact ? FALL_CONFIRM_IMPACT_MS : FALL_CONFIRM_STATIC_MS) / 1000.0f;
  float heldSec = (now - fallStartMs) / 1000.0f;
  if (heldSec > targetSec) heldSec = targetSec;
  snprintf(buf, sizeof(buf), "NGA: %.1f/%.1fs", heldSec, targetSec);
  drawBanner(216, 38, buf, C_HDR_RED, C_YELLOW, C_YELLOW);
}

// ===================== VE TUNG MAN HINH =====================
void drawScreen() {
  unsigned long now = millis();
  char buf[24], buf2[16];
  int vibCnt = getVibPulseCount(now);
  bool envOk = (ahtOk || bmpOk);
  tft.fillScreen(C_BG);

  // --- Man hinh SOS dang dem nguoc ---
  if (sosActive && !sosSent) {
    drawHeaderBar("CANH BAO SOS", C_HDR_RED, true);
    drawCard(8, 48, 224, 110, C_RED, C_CARD_RED);
    drawTextCenteredX("PHAT HIEN XE NGA!", 120, 56, C_YELLOW, 2);
    updateSosCountdownBox(sosCountdown);

    drawCard(8, 168, 224, 58, C_CYAN, C_CARD);
    drawTextCenteredX("COI TAT KHI DEM", 120, 178, C_CYAN, 2);
    drawTextCenteredX("HET 0s: GUI + HU", 120, 200, C_WHITE, 2);

    drawCard(8, 238, 224, 70, C_RED, C_BTN_RED);
    drawTextCenteredX("BAM NUT DO", 120, 250, C_WHITE, 2);
    drawTextCenteredX("DE HUY SOS", 120, 276, C_YELLOW, 2);
    return;
  }

  // --- Man hinh da gui SOS ---
  if (sosActive && sosSent) {
    drawHeaderBar("DA GUI SOS", C_HDR_RED, true);
    drawCard(8, 48, 224, 96, C_RED, C_CARD_RED);
    drawTextCenteredX(ENABLE_TELEGRAM_SOS ? "DA GUI TELEGRAM" : "CANH BAO SOS!", 120, 58, C_GREEN, 2);
    drawTextCenteredX("Nguoi than / 115", 120, 86, C_WHITE, 2);
    drawTextCenteredX("Can ho tro gap!", 120, 114, C_MUTED, 2);

    drawCard(8, 156, 224, 68, C_AMBER, C_CARD);
    snprintf(buf, sizeof(buf), "XE NGA > %d GIAY", SOS_DURATION_SEC);
    drawTextCenteredX(buf, 120, 168, C_YELLOW, 2);
    drawTextCenteredX("COI DANG BAO!", 120, 196, C_RED, 2);

    drawCard(8, 238, 224, 70, C_RED, C_BTN_RED);
    drawTextCenteredX("BAM NUT DO", 120, 250, C_WHITE, 2);
    drawTextCenteredX("DE TAT COI SOS", 120, 276, C_YELLOW, 2);
    return;
  }

  // --- Man hinh chong trom Cap 2 ---
  if (theftLevel == 2) {
    drawHeaderBar("CHONG TROM", C_HDR_RED, true);
    const char* reasonTitle = (level2Source == LVL2_EXTREME_TILT) ? "XE BI DI CHUYEN!" : "XE BI XAM NHAP!";
    drawBanner(46, 36, reasonTitle, C_CARD_RED, C_YELLOW, C_YELLOW);

    snprintf(buf, sizeof(buf), "%.0fd", angleDelta);
    const char* pirTxt = !ENABLE_PIR ? "TAT" : (pirState ? "CO NGUOI" : "IM LANG");
    drawMetricCard(6, 88, 111, 50, "PIR", pirTxt,
                   !ENABLE_PIR ? C_MUTED : (pirState ? C_AMBER : C_GREEN),
                   (ENABLE_PIR && pirState) ? C_AMBER : C_BORDER);
    drawMetricCard(123, 88, 111, 50, "LECH GOC", buf, C_YELLOW, C_BORDER);

    snprintf(buf, sizeof(buf), "%d/%d", vibCnt, VIB_PULSES_TRIGGER);
    drawMetricCard(6, 142, 111, 50, "RUNG", buf, vibCnt > 0 ? C_YELLOW : C_WHITE, C_BORDER);
    drawMetricCard(123, 142, 111, 50, alarmExhausted ? "TRANG TH" : "CON LAI",
                   alarmExhausted ? "NGAT" : "--s",
                   alarmExhausted ? C_AMBER : (alarmCooldown ? C_YELLOW : C_RED), C_BORDER);

    drawCard(6, 198, 228, 42, alarmExhausted ? C_AMBER : (alarmCooldown ? C_YELLOW : C_RED), C_CARD);
    if (alarmExhausted) {
      snprintf(buf, sizeof(buf), "DA NGAT (HET %dx)", MAX_ALARM_CYCLES);
      drawTextCenteredX(buf, 120, 204, C_AMBER, 2);
    } else if (alarmCooldown) {
      snprintf(buf, sizeof(buf), "TAM NGHI (%d/%d)", alarmCycleCount, MAX_ALARM_CYCLES);
      drawTextCenteredX(buf, 120, 204, C_YELLOW, 2);
    } else {
      snprintf(buf, sizeof(buf), "DANG HU COI (%d/%d)", alarmCycleCount, MAX_ALARM_CYCLES);
      drawTextCenteredX(buf, 120, 204, C_RED, 2);
    }

    lastDrawnAlarmSec = -1;
    updateTheftAlarmTimerUI(now);

    drawCard(6, 248, 228, 62, C_CYAN, C_BTN_CYAN);
    drawTextCenteredX("GIU NUT DEN >=1s", 120, 258, C_CYAN, 2);
    drawTextCenteredX("DE TAT BAO DONG", 120, 284, C_WHITE, 2);
    return;
  }

  // --- Man hinh chong trom Cap 1 (im lang, chi sang LED Do) ---
  if (theftLevel == 1) {
    drawHeaderBar("CANH BAO NHE", C_HDR_AMB, true);
    const char* warnTitle = "DANG KIEM TRA RUNG";
    if (prewarnSource == 1)      warnTitle = "CO NGUOI GAN XE";
    else if (prewarnSource == 2) warnTitle = "CO RUNG / NGHIENG";
    drawBanner(46, 36, warnTitle, C_CARD_AMB, C_AMBER, C_YELLOW);

    snprintf(buf, sizeof(buf), "%.0fd", angleDelta);
    const char* pirTxt = !ENABLE_PIR ? "TAT" : ((prewarnSource == 2) ? "IM LANG" : "CO NGUOI");
    drawMetricCard(6, 88, 111, 50, "PIR", pirTxt,
                   !ENABLE_PIR ? C_MUTED : ((prewarnSource == 2) ? C_GREEN : C_AMBER), C_BORDER);
    drawMetricCard(123, 88, 111, 50, "LECH GOC", buf,
                   angleDelta > TAMPER_ANGLE_DEG ? C_YELLOW : C_WHITE, C_BORDER);

    snprintf(buf, sizeof(buf), "%d/%d", vibCnt, VIB_PULSES_TRIGGER);
    drawMetricCard(6, 142, 111, 50, "RUNG", buf, vibCnt > 0 ? C_YELLOW : C_WHITE, C_BORDER);
    drawMetricCard(123, 142, 111, 50, "COI BAO", "TAT", C_CYAN, C_BORDER);

    drawCard(6, 198, 228, 44, C_BORDER, C_CARD);
    drawTextCenteredX(ENABLE_PIR ? "DANG XAC NHAN KEP" : "CANH BAO RUNG NHE", 120, 202, C_YELLOW, 2);
    drawTextCenteredX("Chi sang LED Do", 120, 222, C_MUTED, 2);

    drawCard(6, 250, 228, 60, C_GREEN, C_BTN_GRN);
    drawTextCenteredX("GIU NUT DEN >=1s", 120, 260, C_GREEN, 2);
    drawTextCenteredX("DE MO KHOA XE", 120, 285, C_WHITE, 2);
    return;
  }

  // --- Tab 1/3: Tong quan ---
  if (currentPage == 0) {
    drawHeaderBar("SMART 2-WHEELER", C_HDR_BLUE, false);
    drawTabPills(0, C_CYAN);

    if (envOk) snprintf(buf, sizeof(buf), "%.1f C", tempC); else strcpy(buf, "--.- C");
    if (ahtOk) snprintf(buf2, sizeof(buf2), "%.0f %%", humPct); else strcpy(buf2, "-- %");
    drawMetricCard(6, 52, 111, 54, "NHIET", buf, C_WHITE);
    drawMetricCard(123, 52, 111, 54, "DO AM", buf2, ahtOk && humPct >= 90.0f ? C_AMBER : C_CYAN);

    if (mpuOk) snprintf(buf, sizeof(buf), "%.0f deg", fabsf(rollDeg)); else strcpy(buf, "LOI");
    drawMetricCard(6, 112, 111, 54, "NGHIENG", buf, mpuOk ? C_WHITE : C_RED);

    const char* lightTxt = "TAT";
    uint16_t lightCol = C_MUTED;
    if (isArmed)                 { lightTxt = "KHOA";  lightCol = C_MUTED;  }
    else if (!bhOk)              { lightTxt = "LOI";   lightCol = C_RED;    }
    else if (headlightMode == 1) { lightTxt = "TOI";   lightCol = C_GREEN;  }
    else if (headlightMode == 2) { lightTxt = "SUONG"; lightCol = C_YELLOW; }
    drawMetricCard(123, 112, 111, 54, "DEN PHA", lightTxt, lightCol,
                   (!isArmed && headlightMode > 0) ? lightCol : C_BORDER);

    drawCard(6, 172, 228, 38, isArmed ? C_AMBER : C_GREEN, C_CARD);
    drawLockIcon(20, 181, isArmed, isArmed ? C_AMBER : C_GREEN, C_CARD);
    tft.setTextSize(2);
    tft.setCursor(46, 183);
    tft.setTextColor(C_MUTED); tft.print("KHOA: ");
    tft.setTextColor(isArmed ? C_YELLOW : C_GREEN);
    tft.print(isArmed ? "DA KHOA" : "MO KHOA");

    if (fallPending && !isArmed) {
      updateFallPendingBar(now);
    } else if (fallLatch && !isArmed) {
      drawBanner(216, 38, "DUNG XE DE RESET", C_AMBER, C_YELLOW, C_BG);
    } else if (slipperyTurnWarn) {
      drawBanner(216, 38, "TRON:GIAM NGHIENG", C_AMBER, C_YELLOW, C_BG);
    } else if (toastMsg[0] != '\0' && (now - lastToastMs < 3500)) {
      drawBanner(216, 38, toastMsg, C_CARD, C_YELLOW, C_YELLOW);
    } else if (isArmed) {
      drawBanner(216, 38, "DANG GIAM SAT XE", C_HDR_AMB, C_AMBER, C_YELLOW);
    } else {
      drawBanner(216, 38, "HE THONG SAN SANG", C_HDR_BLUE, C_CYAN, C_WHITE);
    }

    drawCard(6, 260, 228, 52, C_BORDER, C_CARD_ALT);
    drawHealthPair(268, "MPU:", mpuOk, "AHT:", ahtOk);
    drawHealthPair(290, "BMP:", bmpOk, "LUX:", bhOk);
  }
  // --- Tab 2/3: Moi truong (AHT20 + BMP280 + BH1750) ---
  else if (currentPage == 1) {
    drawHeaderBar("MOI TRUONG & DEN", C_HDR_GRN, false);
    drawTabPills(1, C_GREEN);

    if (envOk) snprintf(buf, sizeof(buf), "%.1f C", tempC); else strcpy(buf, "--.- C");
    if (ahtOk) snprintf(buf2, sizeof(buf2), "%.1f%%", humPct); else strcpy(buf2, "--.-%");
    drawMetricCard(6, 52, 111, 54, "NHIET", buf, C_WHITE);
    drawMetricCard(123, 52, 111, 54, "DO AM", buf2, ahtOk && humPct >= 90.0f ? C_AMBER : C_CYAN);

    if (ahtOk) snprintf(buf, sizeof(buf), "%.1f C", dewPointC); else strcpy(buf, "-- C");
    if (bmpOk) snprintf(buf2, sizeof(buf2), "%.0fhPa", pressHpa); else strcpy(buf2, "--hPa");
    drawMetricCard(6, 112, 111, 54, "D.SUONG", buf, C_CYAN);
    drawMetricCard(123, 112, 111, 54, "AP SUAT", buf2, C_WHITE);

    if (bhOk) snprintf(buf, sizeof(buf), "%.0f lx", luxVal); else strcpy(buf, "LOI");
    drawMetricCard(6, 172, 111, 54, "BH1750", buf, bhOk ? C_WHITE : C_RED);

    const char* lightTxt = "TAT";
    uint16_t lightCol = C_MUTED;
    if (isArmed)                 { lightTxt = "KHOA";  lightCol = C_MUTED;  }
    else if (headlightMode == 1) { lightTxt = "TOI";   lightCol = C_GREEN;  }
    else if (headlightMode == 2) { lightTxt = "SUONG"; lightCol = C_YELLOW; }
    drawMetricCard(123, 172, 111, 54, "DEN PHA", lightTxt, lightCol,
                   (!isArmed && headlightMode > 0) ? lightCol : C_BORDER);

    if (slipperyTurnWarn) {
      drawBanner(232, 38, "TRON:GIAM NGHIENG", C_HDR_RED, C_YELLOW, C_YELLOW);
    } else if (isArmed && ahtOk && fogOrWetRoad) {
      drawBanner(232, 38, "SUONG (DEN TAT)", C_CARD, C_AMBER, C_YELLOW);
    } else if (isArmed) {
      drawBanner(232, 38, "XE KHOA: DEN TAT", C_HDR_AMB, C_AMBER, C_YELLOW);
    } else if (ahtOk && fogOrWetRoad) {
      drawBanner(232, 38, "SUONG MU / TRON!", C_AMBER, C_YELLOW, C_BG);
    } else if (headlightMode == 1) {
      drawBanner(232, 38, "TROI TOI -> BAT", C_HDR_BLUE, C_CYAN, C_YELLOW);
    } else {
      drawBanner(232, 38, "KHO RAO / SANG", C_HDR_GRN, C_GREEN, C_WHITE);
    }

    if (!ahtOk && !bmpOk) {
      drawBanner(276, 36, "LOI AHT20 + BMP280", C_CARD_RED, C_RED, C_RED);
    } else if (bmpOk) {
      float dAlt = 44330.0f * (1.0f - powf(pressHpa / basePressHpa, 0.1903f));
      snprintf(buf, sizeof(buf), "CAO:%+.1fm | R:%.0fd", dAlt, fabsf(rollDeg));
      drawBanner(276, 36, buf, C_CARD_ALT, C_BORDER, C_MUTED);
    } else {
      snprintf(buf, sizeof(buf), "NGHIENG: %.0f deg", fabsf(rollDeg));
      drawBanner(276, 36, buf, C_CARD_ALT, C_BORDER, C_MUTED);
    }
  }
  // --- Tab 3/3: An toan & Chong trom ---
  else {
    if (isArmed) {
      drawHeaderBar("CHE DO KHOA XE", C_HDR_AMB, false);
      drawLockIcon(12, 9, true, C_YELLOW, C_HDR_AMB);
      drawTabPills(2, C_YELLOW);
    } else {
      drawHeaderBar("AN TOAN & GOC", C_HDR_PURP, false);
      drawLockIcon(12, 9, false, C_CYAN, C_HDR_PURP);
      drawTabPills(2, C_CYAN);
    }

    if (mpuOk) snprintf(buf, sizeof(buf), "%.1fd", rollDeg); else strcpy(buf, "LOI");
    if (mpuOk) snprintf(buf2, sizeof(buf2), "%.1fd", pitchDeg); else strcpy(buf2, "LOI");
    drawMetricCard(6, 52, 111, 52, "ROLL", buf, mpuOk ? C_WHITE : C_RED);
    drawMetricCard(123, 52, 111, 52, "PITCH", buf2, mpuOk ? C_WHITE : C_RED);

    const char* pirTxt = !ENABLE_PIR ? "TAT" : ((now < PIR_WARMUP_MS) ? "CHO.." : (pirState ? "CO NGUOI" : "IM LANG"));
    uint16_t pirCol = !ENABLE_PIR ? C_MUTED : ((now < PIR_WARMUP_MS) ? C_YELLOW : (pirState ? C_AMBER : C_GREEN));
    drawMetricCard(6, 110, 111, 52, "PIR", pirTxt, pirCol, (ENABLE_PIR && pirState) ? C_AMBER : C_BORDER);

    snprintf(buf, sizeof(buf), "%d/%d", vibCnt, VIB_PULSES_TRIGGER);
    drawMetricCard(123, 110, 111, 52, "RUNG", buf, vibCnt > 0 ? C_YELLOW : C_WHITE,
                   vibCnt > 0 ? C_AMBER : C_BORDER);

    snprintf(buf, sizeof(buf), "%.1fd", angleDelta);
    int gShow = (gyroMag > 999.0f) ? 999 : (int)roundf(gyroMag);
    float dAShow = (dynAccel > 99.9f) ? 99.9f : dynAccel;
    snprintf(buf2, sizeof(buf2), "%.1f/%d", dAShow, gShow);
    drawMetricCard(6, 168, 111, 52, "LECH GOC", buf,
                   angleDelta > TAMPER_ANGLE_DEG ? C_YELLOW : C_WHITE,
                   angleDelta > TAMPER_ANGLE_DEG ? C_AMBER : C_BORDER);
    drawMetricCard(123, 168, 111, 52, "dA / G", buf2, C_CYAN);

    bool inSettle = (isArmed && (now - armStartMs <= ARM_SETTLE_MS));
    if (toastMsg[0] != '\0' && (now - lastToastMs < 3500)) {
      drawBanner(226, 36, toastMsg, C_CARD, C_YELLOW, C_YELLOW);
    } else if (inSettle) {
      drawBanner(226, 36, "ON DINH CAM BIEN", C_CARD_AMB, C_AMBER, C_YELLOW);
    } else if (isArmed) {
      snprintf(buf, sizeof(buf), "MOC:R=%.0f P=%.0f", baseRoll, basePitch);
      drawBanner(226, 36, buf, C_HDR_AMB, C_AMBER, C_WHITE);
    } else {
      drawBanner(226, 36, "GIU 1s:KHOA|3s:TAT", C_CARD, C_GREEN, C_GREEN);
    }

    drawCard(6, 266, 228, 46, C_BORDER, C_CARD_ALT);
    drawHealthPair(272, "MPU:", mpuOk, "LUX:", bhOk);
    snprintf(buf, sizeof(buf), "WHO:0x%02X | P:%s", mpuWhoAmI, ENABLE_PIR ? "ON" : "OFF");
    drawTextCenteredX(buf, 120, 292, C_CYAN, 2);
  }

  lastDrawnTemp        = tempC;
  lastDrawnHum         = humPct;
  lastDrawnPress       = pressHpa;
  lastDrawnLux         = luxVal;
  lastDrawnLightMode   = headlightMode;
  lastDrawnRoll        = rollDeg;
  lastDrawnPitch       = pitchDeg;
  lastDrawnDelta       = angleDelta;
  lastDrawnDynAccel    = dynAccel;
  lastDrawnGyro        = gyroMag;
  lastDrawnPir         = pirState;
  lastDrawnVib         = vibCnt;
  lastDrawnArmed       = isArmed;
  lastDrawnAhtOk       = ahtOk;
  lastDrawnBmpOk       = bmpOk;
  lastDrawnBhOk        = bhOk;
  lastDrawnFog         = fogOrWetRoad;
  lastDrawnSlip        = slipperyTurnWarn;
  lastDrawnFallPending = fallPending;
  lastDrawnFallLatch   = fallLatch;
  lastDrawnMpuOk       = mpuOk;
  lastDrawnSettle      = (isArmed && (now - armStartMs <= ARM_SETTLE_MS));
}

// ===================== CHUC NANG NUT DEN / BOOT (KHOA-MO & BAT-TAT XE) =====================
void drawPowerOffScreen(const char* title, const char* subtitle, unsigned long now) {
  tft.sendCommand(ILI9341_DISPON);
  tft.fillScreen(C_BG);
  drawHeaderBar(title, C_CARD_ALT, false);
  drawCard(10, 74, 220, 96, C_MUTED, C_CARD);
  drawTextCenteredX(subtitle, 120, 96, C_YELLOW, 2);
  drawTextCenteredX("Den pha & SOS: TAT", 120, 128, C_MUTED, 2);

  drawCard(10, 192, 220, 88, C_CYAN, C_CARD_ALT);
  drawTextCenteredX("GIU NUT DEN 2.5s", 120, 208, C_CYAN, 2);
  drawTextCenteredX("DE BAT LAI XE", 120, 234, C_WHITE, 2);
  drawTextCenteredX("(Hoac giu nut BOOT)", 120, 260, C_MUTED, 1);

  standbyScreenOn   = true;
  standbyMsgUntilMs = now + POWER_MSG_MS;
}

void handleArmOrDisarmToggle(unsigned long now) {
  if (sosActive) {
    startFeedbackBeep(450, 120, now);
    showToast("BAM NUT DO HUY SOS", now);
    Serial.println("[NUT DEN 1s] Dang bao dong SOS -> BAM NUT DO (GPIO 17) de huy SOS!");
    return;
  }

  if (theftLevel > 0) {
    clearTheftState();
    isArmed            = false;
    currentPage        = 0;
    lightChangePending = false;
    startFeedbackBeep(1000, 140, now);
    showToast("DA TAT & MO KHOA", now);
    Serial.println("[NUT DEN 1s] Da tat bao dong chong trom -> MO KHOA & ve Tab 1/3.");
    return;
  }

  isArmed = !isArmed;
  clearTheftState();
  lightChangePending = false;
  if (isArmed) {
    currentPage      = 2;
    armStartMs       = now;
    pirEverHigh      = false;
    pirLastHighMs    = 0;
    impactValid      = false;
    fallPending      = false;
    fallHadImpact    = false;
    fallLatch        = false;
    slipperyTurnWarn = false;
    slipBeepOn       = false;
    headlightMode    = 0;
    setHeadlight(false);
    captureBaseline();
    startFeedbackBeep(1600, 120, now);
    showToast("DA KHOA CHONG TROM", now);
    Serial.printf("[NUT DEN 1s] KHOA XE -> TAT den pha, chuyen Tab 3/3 (on dinh %lus).\n",
                  (unsigned long)(ARM_SETTLE_MS / 1000));
  } else {
    currentPage = 0;
    startFeedbackBeep(1000, 120, now);
    showToast("DA MO KHOA XE", now);
    Serial.println("[NUT DEN 1s] MO KHOA XE -> ve Tab 1/3, bat lai tu dong den pha.");
  }
}

void handleBikePowerToggle(unsigned long now) {
  if (bikeOn) {
    if (sosActive) {
      startFeedbackBeep(450, 140, now);
      showToast("BAM NUT DO HUY SOS", now);
      Serial.println("[POWER] Dang SOS -> khong tat xe bang Nut Den!");
      return;
    }
    if (isArmed || theftLevel > 0) {
      startFeedbackBeep(450, 140, now);
      showToast("DANG KHOA! GIU 1s", now);
      Serial.println("[POWER] Xe dang khoa chong trom -> giu 1s de mo khoa truoc khi tat may!");
      return;
    }
    bikeOn             = false;
    headlightMode      = 0;
    lightChangePending = false;
    fallPending        = false;
    fallHadImpact      = false;
    fallLatch          = false;
    slipperyTurnWarn   = false;
    slipBeepOn         = false;
    setHeadlight(false);
    digitalWrite(LED_RED, LOW);
    buzzerOff();
    startFeedbackBeep(600, 220, now);
    drawPowerOffScreen("XE DA TAT MAY", "Che do ngu cho", now);
    Serial.println("[POWER] DA TAT XE (Nut Den 3s) -> Tat den pha & man hinh.");
  } else {
    bikeOn             = true;
    standbyScreenOn    = false;
    tft.sendCommand(ILI9341_DISPON);
    currentPage        = 0;
    lightChangePending = false;
    startFeedbackBeep(1400, 140, now);
    showToast("DA BAT XE!", now);
    needFullRedraw     = true;
    Serial.println("[POWER] DA BAT XE (Nut Den 2.5s) -> Ve Tab 1/3.");
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== SMART 2-WHEELER V5 (ESP32-S3 - SO DO CHAN NHOM) ===");

  pinMode(TFT_CS, OUTPUT);     digitalWrite(TFT_CS, HIGH);
  pinMode(LED_YELLOW, OUTPUT); digitalWrite(LED_YELLOW, LOW);
  pinMode(LED_RED, OUTPUT);    digitalWrite(LED_RED, LOW);
  pinMode(BUZZER_PIN, OUTPUT); buzzerOff();
  pinMode(PIR_PIN, INPUT);

  pinMode(BTN_PAGE, INPUT_PULLUP);
  pinMode(BTN_CANCEL, INPUT_PULLUP);
  pinMode(BTN_BOOT, INPUT_PULLUP);

  resetVibHistory();

  // 1. Khoi tao TFT ILI9341 tren HSPI 4 MHz (MISO = -1)
  tftSPI.begin(TFT_SCK, TFT_MISO, TFT_MOSI, TFT_CS);
  tft.begin(TFT_SPI_HZ);
  tft.setRotation(TFT_ROTATION);
  tft.fillScreen(C_BG);
  drawHeaderBar("SMART 2-WHEELER", C_HDR_BLUE, false);
  drawCard(16, 120, 208, 72, C_CYAN, C_CARD);
  drawTextCenteredX("DANG KHOI TAO", 120, 134, C_WHITE, 2);
  drawTextCenteredX("CAM BIEN I2C...", 120, 160, C_CYAN, 2);

  // 2. Khoi tao Bus I2C 100 kHz, timeout 50 ms
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);
  scanI2CBus();

  if (initMpu(true)) Serial.printf("[OK] MPU (0x68, WHO_AM_I=0x%02X)\n", mpuWhoAmI);
  else               Serial.println("[ERR] MPU (0x68) -> tu thu lai moi 10s");

  Serial.println(initAht()    ? "[OK] AHT20 (0x38)"                         : "[ERR] AHT20 -> tu thu lai moi 10s");
  if (initBmp())    Serial.printf("[OK] BMP280 (0x%02X)\n", bmpAddr);
  else              Serial.println("[ERR] BMP280 (0x76/0x77) -> tu thu lai moi 10s");
  if (initBh1750()) Serial.printf("[OK] BH1750 (0x%02X)\n", bhAddr);
  else              Serial.println("[ERR] BH1750 (0x23/0x5C) -> tu thu lai moi 10s");

  // 3. Tuy chon Wi-Fi cho Telegram SOS
#if ENABLE_TELEGRAM_SOS
  Serial.printf("[WiFi] Dang ket noi %s ...\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? "\n[WiFi] Da ket noi!" : "\n[WiFi] Khong ket noi duoc -> chay Offline.");
#endif

  delay(600);
  needFullRedraw = true;
}

// ===================== LOOP =====================
void loop() {
  unsigned long now = millis();

  // Ket thuc bip phan hoi (chay ca khi xe dang tat may)
  if (feedbackBeepActive && (now - feedbackBeepStartMs >= feedbackBeepDurMs)) {
    feedbackBeepActive = false;
    buzzerOff();
  }

  // 0. Tu thu ket noi lai cac cam bien I2C neu long day
  if (now - lastRetryMs >= SENSOR_RETRY_MS) {
    lastRetryMs = now;
    if (!mpuOk && initMpu(!isArmed))  { Serial.printf("[RETRY] MPU OK (WHO=0x%02X)\n", mpuWhoAmI); if (bikeOn) needFullRedraw = true; }
    if (!ahtOk && initAht())          { Serial.println("[RETRY] AHT20 OK!");                       if (bikeOn) needFullRedraw = true; }
    if (!bmpOk && initBmp())          { Serial.printf("[RETRY] BMP280 OK (0x%02X)\n", bmpAddr);    if (bikeOn) needFullRedraw = true; }
    if (!bhOk  && initBh1750())       { Serial.printf("[RETRY] BH1750 OK (0x%02X)\n", bhAddr);     if (bikeOn) needFullRedraw = true; }
  }

  // 1A. Nut Den (GPIO 16) song song Nut BOOT (GPIO 0):
  //     - Bam ngan (<1s)            : Doi 3 Tab
  //     - Giu 1s..3s (tha ra)       : Khoa / Mo chong trom & Tat bao dong
  //     - Giu >= 3s (2.5s khi tat)  : Bat / Tat xe (Standby)
  bool pagePressed = (digitalRead(BTN_PAGE) == LOW) || (digitalRead(BTN_BOOT) == LOW);
  if (pagePressed) {
    if (!btnPageDown) {
      btnPageDown         = true;
      btnPageArmNotified  = false;
      btnPagePowerHandled = false;
      btnPageDownMs       = now;
    } else {
      unsigned long held = now - btnPageDownMs;
      if (bikeOn && !btnPageArmNotified && held >= BTN_ARM_HOLD_MS) {
        btnPageArmNotified = true;
        if (!sosActive) startFeedbackBeep(1200, 60, now); // Bip nhe bao da dat moc 1s (Khoa/Mo)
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
        drawPowerOffScreen("XE DANG TAT MAY", "Giu 2.5s de bat", now);
      } else if (held >= BTN_ARM_HOLD_MS) {
        handleArmOrDisarmToggle(now);
      } else if (!sosActive && theftLevel == 0) {
        currentPage = (currentPage + 1) % 3;
        needFullRedraw = true;
      }
    }
  }

  // 1B. Nut Do (GPIO 17): CHI huy / tat SOS xe nga
  if (now - lastCancelBtnMs > 250 && digitalRead(BTN_CANCEL) == LOW) {
    lastCancelBtnMs = now;
    if (!bikeOn) {
      drawPowerOffScreen("XE DANG TAT MAY", "Giu Nut Den 2.5s", now);
    } else if (sosActive) {
      clearSosState();
      if (mpuOk && (fabsf(rollDeg) > UPRIGHT_DEG || fabsf(pitchDeg) > UPRIGHT_DEG)) {
        fallLatch = true;
      }
      startFeedbackBeep(900, 120, now);
      showToast("DA HUY CANH BAO!", now);
      Serial.println("[NUT DO] Da HUY SOS xe nga (dung xe <= 40 deg de reset).");
      needFullRedraw = true;
    } else if (theftLevel > 0) {
      showToast("GIU NUT DEN 1s!", now);
      Serial.println("[NUT DO] Tu choi tat chong trom! Hay GIU NUT DEN >= 1s.");
      needFullRedraw = true;
    } else {
      showToast("GIU DEN 1s: KHOA", now);
      Serial.println("[NUT DO] Chi dung huy SOS. Khoa/Mo: giu Nut Den 1s | Tat xe: giu 3s.");
      needFullRedraw = true;
    }
  }

  // Che do TAT XE (Standby): tat man hinh sau 2.2s, bo qua logic lai/SOS/den pha
  if (!bikeOn) {
    if (standbyScreenOn && (long)(now - standbyMsgUntilMs) >= 0) {
      standbyScreenOn = false;
      tft.fillScreen(C_BG);
      tft.sendCommand(ILI9341_DISPOFF);
    }
    return;
  }

  // 2A. Doc MPU6050 / MPU6500 toc do cao (50 Hz) + tinh gia toc DONG
  if (mpuOk && (now - lastMpuMs >= MPU_INTERVAL_MS)) {
    lastMpuMs = now;
    float ax, ay, az, gx, gy, gz;
    if (mpuReadBurst(ax, ay, az, gx, gy, gz)) {
      mpuFailCount = 0;
      accelMag = sqrtf(ax * ax + ay * ay + az * az);
      gyroMag  = sqrtf(gx * gx + gy * gy + gz * gz);
      rollDeg  = atan2f(ay, az) * 180.0f / PI;
      pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;

      if (!accelEmaInit) {
        accelEma = accelMag;
        accelEmaInit = true;
      }
      dynAccel = fabsf(accelMag - accelEma);
      accelEma = 0.90f * accelEma + 0.10f * accelMag;

      if (dynAccel > IMPACT_DYN_ACCEL || gyroMag > IMPACT_GYRO_DPS) {
        impactValid = true;
        lastImpactMs = now;
        if (fallPending) fallHadImpact = true;
      }

      if (isArmed) {
        float dRoll  = fabsf(rollDeg - baseRoll);
        float dPitch = fabsf(pitchDeg - basePitch);
        if (dRoll > 180.0f)  dRoll  = 360.0f - dRoll;
        if (dPitch > 180.0f) dPitch = 360.0f - dPitch;
        angleDelta = fmaxf(dRoll, dPitch);

        if ((now - armStartMs > ARM_SETTLE_MS) && !sosActive && theftLevel < 2) {
          if (dynAccel > VIB_DYN_ACCEL || gyroMag > VIB_GYRO_DPS) {
            recordVibPulse(now);
          }
        }
      } else {
        angleDelta = 0.0f;
      }
    } else if (++mpuFailCount >= 5) {
      mpuOk = false;
      Serial.println("[ERR] Mat ket noi MPU I2C -> tu thu lai sau 10s");
    }
  }

  // 2B. Doc AHT20 + BMP280 dinh ky (1.5s)
  if (!sosActive && theftLevel < 2 && (now - lastEnvMs >= ENV_INTERVAL_MS)) {
    lastEnvMs = now;
    bool gotAny = false;

    if (ahtOk) {
      sensors_event_t humEv, tempEv;
      if (aht.getEvent(&humEv, &tempEv) && !isnan(tempEv.temperature) && !isnan(humEv.relative_humidity)) {
        tempC     = tempEv.temperature;
        humPct    = humEv.relative_humidity;
        dewPointC = calcDewPoint(tempC, humPct);
        fogOrWetRoad = ((humPct >= 90.0f) || ((tempC <= 24.0f) && ((tempC - dewPointC) <= 1.5f)));
        gotAny = true;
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
      Serial.printf("[ENV] T=%.1fC | RH=%.1f%% | Tdew=%.1fC | P=%.1fhPa | Lux=%.0f | Suong=%s\n",
                    tempC, humPct, dewPointC, pressHpa, luxVal, fogOrWetRoad ? "CO" : "KHONG");
    } else if (now - lastEnvSuccessMs > ENV_STALE_MS) {
      fogOrWetRoad = false;
      slipperyTurnWarn = false;
    }
  }

  // 2C. Doc BH1750, PIR (neu bat) & chay logic Sensor Fusion (4 Hz)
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
      if (pirState == HIGH) {
        pirEverHigh = true;
        pirLastHighMs = now;
      }
    } else {
      pirState = LOW;
    }

    // --- TO HOP 3: DEN PHA TU DONG (BH1750 + AHT20 -> LED_YELLOW GPIO 4) ---
    if (isArmed) {
      if (headlightMode != 0 || lightChangePending) {
        headlightMode = 0;
        lightChangePending = false;
        needFullRedraw = true;
      }
      setHeadlight(false);
    } else if (bhOk) {
      int desiredMode = headlightMode;
      if (luxVal < LUX_DARK_ON) {
        desiredMode = 1;
      } else if (ahtOk && fogOrWetRoad && luxVal <= LUX_FOG_ON) {
        desiredMode = 2;
      } else if ((!ahtOk || !fogOrWetRoad) && luxVal > LUX_DARK_OFF) {
        desiredMode = 0;
      } else if (luxVal > LUX_BRIGHT_OFF) {
        desiredMode = 0;
      }

      if (desiredMode != headlightMode) {
        if (!lightChangePending || desiredMode != targetLightMode) {
          lightChangePending  = true;
          targetLightMode     = desiredMode;
          lightPendingSinceMs = now;
        } else {
          unsigned long delayNeed = (desiredMode == 0) ? LIGHT_OFF_DEBOUNCE_MS : LIGHT_ON_DEBOUNCE_MS;
          if (now - lightPendingSinceMs >= delayNeed) {
            headlightMode = desiredMode;
            lightChangePending = false;
            setHeadlight(headlightMode > 0);
            Serial.printf("[DEN PHA] -> %s (Lux=%.0f, tre=%lus)\n",
                          headlightMode == 0 ? "TAT" : (headlightMode == 1 ? "BAT (TOI)" : "BAT (SUONG)"),
                          luxVal, (unsigned long)(delayNeed / 1000));
            needFullRedraw = true;
          }
        }
      } else {
        lightChangePending = false;
      }
    }

    // Canh bao vao cua duong tron
    bool newSlipWarn = (!isArmed && !sosActive && ahtOk && fogOrWetRoad && mpuOk &&
                        fabsf(rollDeg) > 25.0f && fabsf(rollDeg) <= FALL_ANGLE_DEG);
    if (newSlipWarn != slipperyTurnWarn) {
      slipperyTurnWarn = newSlipWarn;
      needFullRedraw = true;
      if (slipperyTurnWarn) Serial.println("[FUSION] Canh bao: DUONG TRON + VAO CUA > 25 deg!");
    }

    // --- TO HOP 1: XE NGA & SOS (chi khi dang MO KHOA) ---
    if (!isArmed && !sosActive && mpuOk) {
      if (fallLatch) {
        if (fabsf(rollDeg) <= UPRIGHT_DEG && fabsf(pitchDeg) <= UPRIGHT_DEG) {
          fallLatch = false;
          needFullRedraw = true;
          Serial.println("[SOS] Xe da dung thang -> San sang giam sat nga lai.");
        }
      } else {
        bool isFallAngle = (fabsf(rollDeg) > FALL_ANGLE_DEG || fabsf(pitchDeg) > FALL_ANGLE_DEG);
        if (isFallAngle) {
          if (!fallPending) {
            fallPending   = true;
            fallStartMs   = now;
            lastFallBarMs = now;
            fallHadImpact = (impactValid && (now - lastImpactMs <= IMPACT_MEMORY_MS));
            needFullRedraw = true;
            Serial.printf("[SOS] Nghieng > 55 deg (%s) -> Cho xac nhan %lus...\n",
                          fallHadImpact ? "CO va cham" : "Nga tinh",
                          (unsigned long)((fallHadImpact ? FALL_CONFIRM_IMPACT_MS : FALL_CONFIRM_STATIC_MS) / 1000));
          } else {
            unsigned long confirmMs = fallHadImpact ? FALL_CONFIRM_IMPACT_MS : FALL_CONFIRM_STATIC_MS;
            if (now - fallStartMs >= confirmMs) {
              sosActive        = true;
              sosSent          = false;
              telegramSentFlag = false;
              fallPending      = false;
              clearTheftState();
              sosCountdown     = SOS_DURATION_SEC;
              lastSosTickMs    = now;
              needFullRedraw   = true;
              Serial.printf("[SOS] XAC NHAN XE NGA (%s) -> Dem nguoc %ds (COI TAT)!\n",
                            fallHadImpact ? "CO va cham" : "Nga tinh", SOS_DURATION_SEC);
            }
          }
        } else if (fallPending) {
          fallPending   = false;
          fallHadImpact = false;
          needFullRedraw = true;
          Serial.println("[SOS] Xe da dung lai truoc khi het gio -> Bo qua!");
        }
      }
    } else if (fallPending) {
      fallPending   = false;
      fallHadImpact = false;
    }

    // --- TO HOP 2: CHONG TROM (MPU-only khi ENABLE_PIR=false, hoac PIR+MPU khi ENABLE_PIR=true) ---
    if (isArmed && !sosActive && (now - armStartMs > ARM_SETTLE_MS)) {
      bool pirRecent   = ENABLE_PIR ? (pirState == HIGH || (pirEverHigh && (now - pirLastHighMs < PIR_RECENT_MS))) : true;
      int  vibCnt      = getVibPulseCount(now);
      bool modTilt     = (mpuOk && angleDelta > TAMPER_ANGLE_DEG);
      bool extremeTilt = (mpuOk && angleDelta > EXTREME_ANGLE_DEG);

      if (theftLevel < 2) {
        if (modTilt && pirRecent) {
          if (!tamperPending) { tamperPending = true; tamperStartMs = now; }
        } else {
          tamperPending = false;
        }
        if (extremeTilt) {
          if (!extremeTiltPending) { extremeTiltPending = true; extremeTiltStartMs = now; }
        } else {
          extremeTiltPending = false;
        }

        bool hasMpuDisturb = (mpuOk && (vibCnt >= 1 || modTilt || extremeTilt));
        if (hasMpuDisturb) {
          mpuDisturbEver = true;
          lastMpuDisturbMs = now;
        }
        bool mpuRecent = (hasMpuDisturb || (mpuDisturbEver && (now - lastMpuDisturbMs < MPU_PREWARN_HOLD_MS)));

        if (modTilt && pirRecent && (now - tamperStartMs >= TAMPER_HOLD_MS)) {
          triggerTheftLevel2(now, LVL2_TAMPER, ENABLE_PIR ? "PIR + nghieng > 10 deg giu 1.5s" : "Nghieng > 10 deg giu 1.5s");
        } else if (pirRecent && mpuOk && vibCnt >= VIB_PULSES_TRIGGER) {
          triggerTheftLevel2(now, LVL2_TAMPER, ENABLE_PIR ? "PIR + rung dong >= 4 xung / 3s" : "Rung dong >= 4 xung / 3s");
        } else if (extremeTilt && (now - extremeTiltStartMs >= EXTREME_HOLD_MS)) {
          triggerTheftLevel2(now, LVL2_EXTREME_TILT, "Xe bi di chuyen > 25 deg giu 2.5s");
        } else {
          byte desiredSrc = 0;
          if (ENABLE_PIR) {
            if (pirRecent && mpuRecent)     desiredSrc = 3;
            else if (pirState == HIGH)      desiredSrc = 1;
            else if (mpuRecent)             desiredSrc = 2;
            else if (theftLevel == 1 && pirEverHigh && (now - pirLastHighMs < PIR_PREWARN_MS)) desiredSrc = 1;
          } else {
            if (mpuRecent) desiredSrc = 2;
          }

          if (desiredSrc != 0) {
            if (theftLevel != 1 || prewarnSource != desiredSrc) {
              theftLevel     = 1;
              prewarnSource  = desiredSrc;
              currentPage    = 2;
              needFullRedraw = true;
              if (prewarnSource == 1)      Serial.println("[CAP 1] Co nguoi (PIR) - chua co tac dong -> COI TAT.");
              else if (prewarnSource == 2) Serial.println("[CAP 1] Co rung/nghieng nhe -> COI TAT, sang LED Do.");
              else                         Serial.println("[CAP 1] Dang cho xac nhan kep PIR + MPU...");
            }
            digitalWrite(LED_RED, HIGH);
            if (!feedbackBeepActive) buzzerOff();
          } else if (theftLevel == 1) {
            theftLevel    = 0;
            prewarnSource = 0;
            digitalWrite(LED_RED, LOW);
            needFullRedraw = true;
            Serial.println("[CHONG TROM] Xe yen tinh tro lai -> Ve binh thuong.");
          }
        }
      } else {
        if (!alarmExhausted && !alarmCooldown && (now - alarmPhaseStartMs >= ALARM_CYCLE_MS)) {
          buzzerOff();
          digitalWrite(LED_RED, LOW);
          alarmPulseOn = false;
          if (alarmCycleCount >= MAX_ALARM_CYCLES) {
            alarmExhausted = true;
            Serial.println("[CHONG TROM] Da hu het 3 chu ky -> Ngat coi.");
          } else {
            alarmCooldown     = true;
            alarmPhaseStartMs = now;
            lastDrawnAlarmSec = -1;
            Serial.printf("[CHONG TROM] Het chu ky %d/%d -> Tam nghi %lus.\n",
                          alarmCycleCount, MAX_ALARM_CYCLES, (unsigned long)(ALARM_COOLDOWN_MS / 1000));
          }
          needFullRedraw = true;
        } else if (alarmCooldown && (now - alarmPhaseStartMs >= ALARM_COOLDOWN_MS)) {
          bool stillDisturbed = ((!ENABLE_PIR || pirState == HIGH) && mpuOk && (angleDelta > TAMPER_ANGLE_DEG || vibCnt >= 2)) ||
                                (mpuOk && angleDelta > EXTREME_ANGLE_DEG);
          if (stillDisturbed) {
            alarmCooldown     = false;
            alarmCycleCount++;
            alarmPhaseStartMs = now;
            lastAlarmTickMs   = now;
            lastDrawnAlarmSec = -1;
            alarmWaitMs       = 200;
            alarmPulseOn      = true;
            digitalWrite(LED_RED, HIGH);
            buzzerOn(2400);
            Serial.printf("[CHONG TROM] Van con tac dong -> Chu ky hu %d/%d!\n",
                          alarmCycleCount, MAX_ALARM_CYCLES);
            needFullRedraw = true;
          } else {
            clearTheftState();
            Serial.println("[CHONG TROM] Xe da yen tinh -> Quay ve canh gac.");
            needFullRedraw = true;
          }
        }
      }
    }
  }

  // 3. Dieu khien coi & LED theo thu tu uu tien
  if (sosActive && !sosSent) {
    if (now - lastSosTickMs >= 1000) {
      lastSosTickMs = now;
      sosCountdown--;
      if (sosCountdown <= 0) {
        sosCountdown       = 0;
        sosSent            = true;
        feedbackBeepActive = false;
        slipBeepOn         = false;
        lastAlarmTickMs    = now;
        alarmWaitMs        = 500;
        alarmPulseOn       = true;
        digitalWrite(LED_RED, HIGH);
        buzzerOn(2200);
        needFullRedraw = true;
        Serial.println("========================================");
        Serial.println("[SOS] PHAT HIEN XE NGA QUA THOI GIAN CHO -> BAT COI BAO DONG!");
        Serial.println("========================================");
#if ENABLE_TELEGRAM_SOS
        if (!telegramSentFlag) {
          telegramSentFlag = true;
          sendTelegramSos();
        }
#endif
      } else {
        digitalWrite(LED_RED, sosCountdown % 2 == 0 ? HIGH : LOW);
        updateSosCountdownBox(sosCountdown);
      }
    }
  } else if (sosActive && sosSent) {
    if (now - lastAlarmTickMs >= alarmWaitMs) {
      lastAlarmTickMs = now;
      alarmPulseOn = !alarmPulseOn;
      if (alarmPulseOn) { alarmWaitMs = 500; digitalWrite(LED_RED, HIGH); buzzerOn(2200); }
      else              { alarmWaitMs = 300; digitalWrite(LED_RED, LOW);  buzzerOff(); }
    }
  } else if (theftLevel == 2) {
    if (!alarmCooldown && !alarmExhausted) {
      if (now - lastAlarmTickMs >= alarmWaitMs) {
        lastAlarmTickMs = now;
        alarmPulseOn = !alarmPulseOn;
        if (alarmPulseOn) { alarmWaitMs = 200; digitalWrite(LED_RED, HIGH); buzzerOn(2400); }
        else              { alarmWaitMs = 150; digitalWrite(LED_RED, LOW);  buzzerOff(); }
      }
    } else if (now - lastAlarmTickMs >= 500) {
      lastAlarmTickMs = now;
      alarmPulseOn = !alarmPulseOn;
      digitalWrite(LED_RED, alarmPulseOn ? HIGH : LOW);
    }
    if (!needFullRedraw && (now - lastAlarmUiMs >= 250)) {
      lastAlarmUiMs = now;
      updateTheftAlarmTimerUI(now);
    }
  } else if (theftLevel == 1) {
    digitalWrite(LED_RED, HIGH);
  } else if (slipperyTurnWarn) {
    if (!feedbackBeepActive) {
      if (slipBeepOn && (now - lastSlipBeepMs >= 80)) {
        slipBeepOn = false;
        buzzerOff();
      } else if (!slipBeepOn && (now - lastSlipBeepMs >= 2500)) {
        lastSlipBeepMs = now;
        slipBeepOn = true;
        buzzerOn(1200);
      }
    }
  } else if (slipBeepOn) {
    slipBeepOn = false;
    buzzerOff();
  }

  // 4. Lam moi man hinh khi gia tri thay doi
  bool curSettle = (isArmed && (now - armStartMs <= ARM_SETTLE_MS));
  if (!sosActive && theftLevel == 1 && !needFullRedraw) {
    int vibCnt = getVibPulseCount(now);
    if (vibCnt != lastDrawnVib || fabsf(angleDelta - lastDrawnDelta) >= 1.0f) {
      needFullRedraw = true;
    }
  } else if (!sosActive && theftLevel == 0 && !needFullRedraw) {
    if (currentPage == 0 && fallPending && !isArmed && (now - lastFallBarMs >= 200)) {
      lastFallBarMs = now;
      updateFallPendingBar(now);
    }

    if (currentPage == 0) {
      if (ahtOk != lastDrawnAhtOk ||
          bmpOk != lastDrawnBmpOk ||
          bhOk != lastDrawnBhOk ||
          mpuOk != lastDrawnMpuOk ||
          pirState != lastDrawnPir ||
          fabsf(tempC - lastDrawnTemp) >= 0.2f ||
          fabsf(humPct - lastDrawnHum) >= 1.0f ||
          headlightMode != lastDrawnLightMode ||
          fabsf(rollDeg - lastDrawnRoll) >= 1.5f ||
          isArmed != lastDrawnArmed ||
          fallPending != lastDrawnFallPending ||
          fallLatch != lastDrawnFallLatch ||
          slipperyTurnWarn != lastDrawnSlip) {
        needFullRedraw = true;
      }
    } else if (currentPage == 1) {
      if (ahtOk != lastDrawnAhtOk ||
          bmpOk != lastDrawnBmpOk ||
          bhOk != lastDrawnBhOk ||
          fabsf(tempC - lastDrawnTemp) >= 0.2f ||
          fabsf(humPct - lastDrawnHum) >= 0.5f ||
          fabsf(pressHpa - lastDrawnPress) >= 0.5f ||
          fabsf(luxVal - lastDrawnLux) >= 15.0f ||
          fogOrWetRoad != lastDrawnFog ||
          headlightMode != lastDrawnLightMode ||
          isArmed != lastDrawnArmed ||
          slipperyTurnWarn != lastDrawnSlip) {
        needFullRedraw = true;
      }
    } else {
      if (mpuOk != lastDrawnMpuOk ||
          ahtOk != lastDrawnAhtOk ||
          bmpOk != lastDrawnBmpOk ||
          bhOk != lastDrawnBhOk ||
          curSettle != lastDrawnSettle ||
          getVibPulseCount(now) != lastDrawnVib ||
          fabsf(rollDeg - lastDrawnRoll) >= 1.5f ||
          fabsf(pitchDeg - lastDrawnPitch) >= 1.5f ||
          fabsf(angleDelta - lastDrawnDelta) >= 1.0f ||
          fabsf(dynAccel - lastDrawnDynAccel) >= 0.3f ||
          fabsf(gyroMag - lastDrawnGyro) >= 15.0f ||
          pirState != lastDrawnPir ||
          isArmed != lastDrawnArmed) {
        needFullRedraw = true;
      }
    }

    if (toastMsg[0] != '\0' && (now - lastToastMs >= 3500)) {
      toastMsg[0] = '\0';
      needFullRedraw = true;
    }
  }

  if (needFullRedraw) {
    needFullRedraw = false;
    drawScreen();
  }
}
