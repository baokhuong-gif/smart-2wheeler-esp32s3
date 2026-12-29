/*
 * ============================================================================
 * SMART 2-WHEELER V5 — PHIEN BAN NAP MACH THAT (ESP32-S3-DevKitC-1 N16R8)
 * Giao dien ngang 320x240 tinh gon 2 Tab (LAI XE + THONG SO)
 * Dong ho do do nghieng truc quan + Hien thi noi bat cam bien anh sang BH1750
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
 *       + Bam ngan (<1s)    : Doi 2 Tab (LAI XE <-> THONG SO)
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
#define BTN_PAGE     16  // Nut Den: Ngan=Doi 2 Tab | Giu 1s=Khoa/Mo | Giu 3s=Bat/Tat xe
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

// Huong hien thi TFT: 1 = ngang 320x240 (doi thanh 3 neu lap nguoc 180 do)
const uint8_t       TFT_ROTATION      = 1;
const uint32_t      TFT_SPI_HZ        = 4000000UL; // HSPI 4 MHz on dinh breadboard
const int           SCR_W             = 320;
const int           SCR_H             = 240;

// Dia chi I2C MPU6050 / MPU6500
const uint8_t       MPU_ADDR          = 0x68;

// ===================== BANG MAU CLUSTER XE MAY OEM (RGB565) =====================
// Bang mau cong nghiep trung tinh (Den nham / Than chi / Trang titan)
// chi dung mau tin hieu chuan o to/xe may (Xanh la / Ho phach / Vang den / Do)
#define C_BG          0x0000  // Den obsidian (do tuong phan toi da tren ILI9341)
#define C_SURFACE     0x18C3  // Than chi dam (#181818) - nen the thong so
#define C_SURFACE2    0x2104  // Than chi sang (#202020) - tab dang chon / thanh nhan
#define C_LINE        0x39C7  // Xam vien manh (#383838)
#define C_TRACK       0x2945  // Xam nen thanh do / vong dong ho (#282828)
#define C_TEXT        0xFFFF  // Trang titan sac net - chi so chinh
#define C_SUBTEXT     0x9CF3  // Bac mo (#9C9C9C) - nhan phu & vach chia
#define C_DIM         0x630C  // Xam tram (#636363) - muc khong hoat dong / goi y
#define C_OK          0x2629  // Xanh la cluster (#24C44C) - OK / Mo khoa / An toan
#define C_OK_DARK     0x0A22  // Xanh la dam - nen canh bao nhe / mo khoa
#define C_AMBER       0xF4E2  // Ho phach xe may (#F09C10) - Khoa / Suong / Nghieng cao
#define C_AMBER_DARK  0x3140  // Ho phach dam - nen banner luu y
#define C_HEADLIGHT   0xFEA8  // Vang den pha (#FFD440) - Den pha bat / Lux toi
#define C_RED         0xE185  // Do tin hieu (#E03028) - SOS / Trom / Nguy hiem >=55 deg
#define C_RED_DARK    0x3041  // Do dam - nen vung nguy hiem / SOS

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

// Chu ky doc & cap nhat giao dien
const unsigned long MPU_INTERVAL_MS        = 20;    // 50 Hz
const unsigned long GAUGE_UPDATE_MS        = 100;   // 10 Hz cho dong ho nghieng muot khong nhay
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
int  currentPage         = 0;     // CHI 2 TAB: 0 = LAI XE, 1 = THONG SO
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
float   peakRollDeg   = 0.0f; // Do nghieng cuc dai trong chuyen di (hien o goc dong ho)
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
unsigned long lastGaugeMs     = 0;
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
char toastMsg[30] = "";

// Cache ve cuc bo dong ho do nghieng -90..+90 do (tranh nhap nhay toan man hinh)
const int      GAUGE_SLICES      = 36;
const uint16_t GAUGE_INVALID_COL = 0x0001;
uint16_t drawnGaugeSliceCol[GAUGE_SLICES];
float    lastGaugeNeedleDeg = -999.0f;
int      lastGaugeRollInt   = -999;
int      lastGaugeDir       = -99;
uint16_t lastGaugeValCol    = 0;
int      lastGaugePeakInt   = -1;
int      lastGaugePitch10   = -9999;
bool     lastGaugeMpuOk     = false;
bool     lastGaugeSlip      = false;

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
  currentPage        = 1; // Tab 2/2: THONG SO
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

void formatLuxValue(float lx, char* outBuf, size_t outSz) {
  if (!bhOk) {
    strncpy(outBuf, "LOI", outSz - 1);
    outBuf[outSz - 1] = '\0';
  } else if (lx >= 1000.0f) {
    snprintf(outBuf, outSz, "%.1fk", lx / 1000.0f);
  } else {
    snprintf(outBuf, outSz, "%.0f", lx);
  }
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

// ===================== HELPER VE GIAO DIEN NGANG 320x240 =====================
void drawTextAt(const char* text, int x, int y, uint16_t color, uint8_t size = 1) {
  tft.setTextSize(size);
  tft.setTextColor(color);
  tft.setCursor(x, y);
  tft.print(text);
}

void drawTextCenteredX(const char* text, int cx, int y, uint16_t color, uint8_t size = 1) {
  int w = (int)strlen(text) * 6 * size;
  int x = cx - w / 2;
  if (x < 2) x = 2;
  drawTextAt(text, x, y, color, size);
}

void drawTextRight(const char* text, int rightX, int y, uint16_t color, uint8_t size = 1) {
  int w = (int)strlen(text) * 6 * size;
  drawTextAt(text, rightX - w, y, color, size);
}

void drawDegreeSymbol(int cx, int cy, int r, uint16_t color) {
  tft.drawCircle(cx, cy, r, color);
}

void drawCard(int x, int y, int w, int h, uint16_t borderCol = C_LINE, uint16_t bgCol = C_SURFACE) {
  tft.fillRoundRect(x, y, w, h, 5, bgCol);
  tft.drawRoundRect(x, y, w, h, 5, borderCol);
}

void drawProgressBar(int x, int y, int w, int h, float ratio, uint16_t fillCol, uint16_t bgCol = C_TRACK) {
  if (ratio < 0.0f) ratio = 0.0f;
  if (ratio > 1.0f) ratio = 1.0f;
  tft.fillRoundRect(x, y, w, h, 2, bgCol);
  int fw = (int)((w - 2) * ratio);
  if (fw > 0) tft.fillRect(x + 1, y + 1, fw, h - 2, fillCol);
}

void drawWarnTriangle(int cx, int cy, uint16_t triCol, uint16_t markCol) {
  tft.fillTriangle(cx, cy - 8, cx - 9, cy + 7, cx + 9, cy + 7, triCol);
  tft.fillRect(cx - 1, cy - 3, 2, 5, markCol);
  tft.fillRect(cx - 1, cy + 4, 2, 2, markCol);
}

void drawLockIconSmall(int x, int y, bool locked, uint16_t color, uint16_t bgCut) {
  if (locked) {
    tft.drawRoundRect(x + 2, y, 6, 6, 2, color);
  } else {
    tft.drawRoundRect(x + 3, y, 6, 5, 2, color);
    tft.fillRect(x + 7, y + 3, 3, 3, bgCut);
  }
  tft.fillRoundRect(x, y + 5, 10, 7, 2, color);
  tft.fillRect(x + 4, y + 7, 2, 3, bgCut);
}

void drawHeadlightIcon(int x, int y, int mode) {
  uint16_t col = (mode == 1) ? C_HEADLIGHT : ((mode == 2) ? C_AMBER : C_DIM);
  tft.fillRoundRect(x + 6, y + 1, 7, 9, 3, col);
  tft.fillRect(x + 6, y + 1, 3, 9, col);
  if (mode > 0) {
    tft.drawFastHLine(x, y + 2, 4, col);
    tft.drawFastHLine(x, y + 5, 4, col);
    tft.drawFastHLine(x, y + 8, 4, col);
  } else {
    tft.drawFastHLine(x + 1, y + 5, 3, C_DIM);
  }
}

void drawTopStatusBar(int activeTab) {
  tft.fillRect(0, 0, SCR_W, 27, C_SURFACE);
  tft.drawFastHLine(0, 27, SCR_W, C_LINE);

  // Trai: Trang thai khoa
  uint16_t lockCol = isArmed ? C_AMBER : C_OK;
  drawLockIconSmall(8, 7, isArmed, lockCol, C_SURFACE);
  drawTextAt(isArmed ? "DA KHOA" : "MO KHOA", 22, 10, lockCol, 1);

  // Giua: CHI 2 TAB (LAI XE | THONG SO)
  const int tabX[2] = { 94, 166 };
  const int tabW    = 68;
  const char* tabNames[2] = { "LAI XE", "THONG SO" };
  for (int i = 0; i < 2; i++) {
    if (i == activeTab) {
      tft.fillRoundRect(tabX[i], 4, tabW, 19, 3, C_SURFACE2);
      drawTextCenteredX(tabNames[i], tabX[i] + tabW / 2, 9, C_TEXT, 1);
      tft.fillRect(tabX[i] + 5, 21, tabW - 10, 2, isArmed ? C_AMBER : C_TEXT);
    } else {
      drawTextCenteredX(tabNames[i], tabX[i] + tabW / 2, 9, C_DIM, 1);
    }
  }

  // Phai: Bieu tuong den pha + 4 cham trang thai cam bien I2C (MPU, AHT, BMP, LUX)
  drawHeadlightIcon(254, 8, isArmed ? 0 : headlightMode);
  const bool okArr[4] = { mpuOk, ahtOk, bmpOk, bhOk };
  for (int i = 0; i < 4; i++) {
    tft.fillRect(278 + i * 8, 11, 5, 5, okArr[i] ? C_OK : C_RED);
  }
}

void drawAlertHeaderBar(const char* title, uint16_t bgCol, uint16_t textCol, uint16_t triCol) {
  tft.fillRect(0, 0, SCR_W, 30, bgCol);
  drawWarnTriangle(18, 15, triCol, bgCol);
  drawWarnTriangle(SCR_W - 18, 15, triCol, bgCol);
  drawTextCenteredX(title, SCR_W / 2, 7, textCol, 2);
}

// ===================== DONG HO DO DO NGHIENG -90..+90 DO (VE CUC BO KHONG NHAY) =====================
const int GAUGE_CX    = 101;
const int GAUGE_CY    = 144;
const int GAUGE_R_IN  = 53;
const int GAUGE_R_OUT = 65;

void drawGaugeSlice(int idx, uint16_t col) {
  float a0 = -90.0f + idx * 5.0f + 0.5f;
  float a1 = -90.0f + (idx + 1) * 5.0f - 0.5f;
  float rad0 = (a0 - 90.0f) * PI / 180.0f;
  float rad1 = (a1 - 90.0f) * PI / 180.0f;

  int x0i = (int)roundf(GAUGE_CX + GAUGE_R_IN  * cosf(rad0));
  int y0i = (int)roundf(GAUGE_CY + GAUGE_R_IN  * sinf(rad0));
  int x0o = (int)roundf(GAUGE_CX + GAUGE_R_OUT * cosf(rad0));
  int y0o = (int)roundf(GAUGE_CY + GAUGE_R_OUT * sinf(rad0));
  int x1i = (int)roundf(GAUGE_CX + GAUGE_R_IN  * cosf(rad1));
  int y1i = (int)roundf(GAUGE_CY + GAUGE_R_IN  * sinf(rad1));
  int x1o = (int)roundf(GAUGE_CX + GAUGE_R_OUT * cosf(rad1));
  int y1o = (int)roundf(GAUGE_CY + GAUGE_R_OUT * sinf(rad1));

  tft.fillTriangle(x0i, y0i, x0o, y0o, x1o, y1o, col);
  tft.fillTriangle(x0i, y0i, x1o, y1o, x1i, y1i, col);
}

void drawGaugePointer(float deg, uint16_t col) {
  float rad  = (deg - 90.0f) * PI / 180.0f;
  float radL = (deg - 6.0f - 90.0f) * PI / 180.0f;
  float radR = (deg + 6.0f - 90.0f) * PI / 180.0f;
  int tx = (int)roundf(GAUGE_CX + 51.0f * cosf(rad));
  int ty = (int)roundf(GAUGE_CY + 51.0f * sinf(rad));
  int lx = (int)roundf(GAUGE_CX + 44.0f * cosf(radL));
  int ly = (int)roundf(GAUGE_CY + 44.0f * sinf(radL));
  int rx = (int)roundf(GAUGE_CX + 44.0f * cosf(radR));
  int ry = (int)roundf(GAUGE_CY + 44.0f * sinf(radR));
  tft.fillTriangle(tx, ty, lx, ly, rx, ry, col);
}

void drawLeanGaugeStatic() {
  drawCard(8, 34, 186, 166, C_LINE, C_SURFACE);
  drawTextAt("GOC NGHIENG", 16, 41, C_SUBTEXT, 1);

  // Vach chia ngoai vong cung ban nguyet (-90..+90, buoc 5 do, vach chinh 15 do)
  for (int deg = -90; deg <= 90; deg += 5) {
    float rad = (deg - 90.0f) * PI / 180.0f;
    bool isMaj = (deg % 15 == 0);
    float t0 = GAUGE_R_OUT + 2.0f;
    float t1 = GAUGE_R_OUT + (isMaj ? 7.0f : 5.0f);
    uint16_t col = (abs(deg) >= 55) ? C_RED : (isMaj ? C_SUBTEXT : C_DIM);
    tft.drawLine((int)roundf(GAUGE_CX + t0 * cosf(rad)),
                 (int)roundf(GAUGE_CY + t0 * sinf(rad)),
                 (int)roundf(GAUGE_CX + t1 * cosf(rad)),
                 (int)roundf(GAUGE_CY + t1 * sinf(rad)), col);
  }

  // So chia: 90, 60, 30, 0, 30, 60, 90
  const int lblDegs[7]  = { -90, -60, -30, 0, 30, 60, 90 };
  const char* lblTxt[7] = { "90", "60", "30", "0", "30", "60", "90" };
  for (int i = 0; i < 7; i++) {
    float rad = (lblDegs[i] - 90.0f) * PI / 180.0f;
    float lr  = (abs(lblDegs[i]) == 90) ? 80.0f : 78.0f;
    int lx = (int)roundf(GAUGE_CX + lr * cosf(rad));
    int ly = (lblDegs[i] == 0) ? 60 : ((int)roundf(GAUGE_CY + lr * sinf(rad)) - 4);
    drawTextCenteredX(lblTxt[i], lx, ly, (abs(lblDegs[i]) >= 60) ? C_RED : C_SUBTEXT, 1);
  }

  tft.drawFastHLine(16, 166, 170, C_LINE);

  // Dat lai cache de bat buoc ve moi
  for (int i = 0; i < GAUGE_SLICES; i++) drawnGaugeSliceCol[i] = GAUGE_INVALID_COL;
  lastGaugeNeedleDeg = -999.0f;
  lastGaugeRollInt   = -999;
  lastGaugeDir       = -99;
  lastGaugeValCol    = 0;
  lastGaugePeakInt   = -1;
  lastGaugePitch10   = -9999;
  lastGaugeMpuOk     = !mpuOk;
  lastGaugeSlip      = !slipperyTurnWarn;
}

void updateLeanGauge(bool force) {
  float clamped = rollDeg;
  if (clamped < -90.0f) clamped = -90.0f;
  if (clamped >  90.0f) clamped =  90.0f;

  float absR = fabsf(rollDeg);
  uint16_t activeCol = C_TEXT;
  if (absR >= FALL_ANGLE_DEG)                activeCol = C_RED;
  else if (absR > 25.0f || slipperyTurnWarn) activeCol = C_AMBER;

  // 1. Cap nhat chi nhung thanh cung co mau thay doi (36 cung x 5 do = 180 do)
  for (int i = 0; i < GAUGE_SLICES; i++) {
    float a0  = -90.0f + i * 5.0f;
    float a1  = a0 + 5.0f;
    float mid = (a0 + a1) * 0.5f;
    bool active = false;
    if (mpuOk) {
      if (clamped > 0.5f && mid >= 0.0f && a0 < clamped)      active = true;
      else if (clamped < -0.5f && mid <= 0.0f && a1 > clamped) active = true;
    }
    uint16_t col = active ? activeCol : ((fabsf(mid) > 55.0f) ? C_RED_DARK : C_TRACK);
    if (force || drawnGaugeSliceCol[i] != col) {
      drawGaugeSlice(i, col);
      drawnGaugeSliceCol[i] = col;
    }
  }

  // 2. Cap nhat mui ten chi goc phia trong vong cung (khong cham vao cung hay chu)
  float targetNeedle = mpuOk ? roundf(clamped) : -999.0f;
  if (force || targetNeedle != lastGaugeNeedleDeg || activeCol != lastGaugeValCol) {
    if (lastGaugeNeedleDeg > -900.0f) {
      drawGaugePointer(lastGaugeNeedleDeg, C_SURFACE);
    }
    if (mpuOk) {
      drawGaugePointer(targetNeedle, activeCol);
    }
    lastGaugeNeedleDeg = targetNeedle;
  }

  // 3. Cap nhat gia tri so lon o giua dong ho
  int rollInt = mpuOk ? (int)roundf(absR) : -1;
  int dirCode = (rollDeg < -2.0f) ? -1 : ((rollDeg > 2.0f) ? 1 : 0);
  if (force || rollInt != lastGaugeRollInt || dirCode != lastGaugeDir ||
      activeCol != lastGaugeValCol || mpuOk != lastGaugeMpuOk || slipperyTurnWarn != lastGaugeSlip) {
    tft.fillRect(64, 110, 74, 46, C_SURFACE);
    if (!mpuOk) {
      drawTextCenteredX("LOI", GAUGE_CX, 114, C_RED, 3);
      drawTextCenteredX("MPU6050", GAUGE_CX, 144, C_SUBTEXT, 1);
    } else {
      char numBuf[8];
      snprintf(numBuf, sizeof(numBuf), "%d", rollInt);
      int wNum = (int)strlen(numBuf) * 18;
      int xNum = GAUGE_CX - (wNum + 8) / 2;
      drawTextAt(numBuf, xNum, 114, activeCol, 3);
      drawDegreeSymbol(xNum + wNum + 4, 118, 3, activeCol);

      const char* dirTxt = (dirCode < 0) ? "< TRAI" : ((dirCode > 0) ? "PHAI >" : "THANG");
      uint16_t dirCol = (absR > 25.0f || slipperyTurnWarn) ? C_AMBER : C_SUBTEXT;
      drawTextCenteredX(dirTxt, GAUGE_CX, 144, dirCol, 1);
    }
    lastGaugeRollInt = rollInt;
    lastGaugeDir     = dirCode;
    lastGaugeValCol  = activeCol;
    lastGaugeMpuOk   = mpuOk;
  }

  // 4. Cap nhat chi so MAX goc nghieng o goc phai tren
  int peakInt = (int)roundf(peakRollDeg);
  if (force || peakInt != lastGaugePeakInt) {
    char maxBuf[12];
    snprintf(maxBuf, sizeof(maxBuf), "MAX:%d", peakInt);
    uint16_t maxCol = (peakInt >= 25) ? C_AMBER : C_SUBTEXT;
    tft.fillRect(128, 39, 61, 11, C_SURFACE);
    drawTextRight(maxBuf, 181, 41, maxCol, 1);
    drawDegreeSymbol(184, 42, 2, maxCol);
    lastGaugePeakInt = peakInt;
  }

  // 5. Cap nhat hang duoi: DOC (Pitch) + NGA:55 / DUONG TRON!
  int pitch10 = mpuOk ? (int)roundf(pitchDeg * 10.0f) : -9999;
  if (force || pitch10 != lastGaugePitch10 || slipperyTurnWarn != lastGaugeSlip) {
    tft.fillRect(14, 173, 174, 16, C_SURFACE);
    if (mpuOk) {
      char pBuf[14];
      snprintf(pBuf, sizeof(pBuf), "DOC:%+.1f", pitch10 / 10.0f);
      drawTextAt(pBuf, 16, 177, C_SUBTEXT, 1);
      drawDegreeSymbol(16 + (int)strlen(pBuf) * 6 + 3, 178, 2, C_SUBTEXT);
    } else {
      drawTextAt("DOC:--.-", 16, 177, C_DIM, 1);
    }

    if (slipperyTurnWarn) {
      drawTextRight("DUONG TRON!", 186, 177, C_AMBER, 1);
    } else {
      drawTextRight("NGA:55", 181, 177, C_DIM, 1);
      drawDegreeSymbol(184, 178, 2, C_DIM);
    }
    lastGaugePitch10 = pitch10;
    lastGaugeSlip    = slipperyTurnWarn;
  }
}

// Cap nhat cuc bo the ANH SANG (BH1750) tren Tab 1 (khong lam nhay dong ho nghieng)
void drawTab1LightCard() {
  uint16_t accentCol = C_LINE;
  const char* phaTxt = "PHA:TAT";
  uint16_t phaCol    = C_DIM;
  if (isArmed)                 { phaTxt = "PHA:KHA"; phaCol = C_DIM;       accentCol = C_LINE;      }
  else if (!bhOk)              { phaTxt = "LOI";     phaCol = C_RED;       accentCol = C_RED;       }
  else if (headlightMode == 1) { phaTxt = "PHA:TOI"; phaCol = C_HEADLIGHT; accentCol = C_HEADLIGHT; }
  else if (headlightMode == 2) { phaTxt = "PHA:SNG"; phaCol = C_AMBER;     accentCol = C_AMBER;     }

  drawCard(200, 34, 112, 52, C_LINE, C_SURFACE);
  tft.fillRect(201, 38, 3, 44, accentCol);
  drawTextAt("ANH SANG", 210, 40, C_SUBTEXT, 1);
  drawTextRight(phaTxt, 306, 40, phaCol, 1);

  char lxBuf[10];
  formatLuxValue(luxVal, lxBuf, sizeof(lxBuf));
  drawTextAt(lxBuf, 210, 54, bhOk ? C_TEXT : C_RED, 2);
  if (bhOk) {
    drawTextAt("lx", 210 + (int)strlen(lxBuf) * 12 + 3, 61, C_SUBTEXT, 1);
  }

  float ratio = bhOk ? (luxVal / 500.0f) : 0.0f;
  uint16_t barCol = (headlightMode == 1 && !isArmed) ? C_HEADLIGHT :
                    ((headlightMode == 2 && !isArmed) ? C_AMBER : C_SUBTEXT);
  drawProgressBar(210, 75, 96, 5, ratio, barCol, C_TRACK);
  int tx = 210 + (int)(96.0f * LUX_DARK_ON / 500.0f);
  tft.drawFastVLine(tx, 74, 7, C_SUBTEXT); // Vach nguong toi 40 lx

  lastDrawnLux = luxVal;
}

// ===================== CAP NHAT CUC BO (SOS / CHONG TROM / NGA) =====================
void updateSosCountdownBox(int secondsLeft) {
  char buf[8];
  snprintf(buf, sizeof(buf), "%ds", secondsLeft);
  uint16_t numCol = (secondsLeft <= 10) ? C_RED : ((secondsLeft <= 20) ? C_AMBER : C_HEADLIGHT);
  tft.fillRect(18, 66, 150, 62, C_RED_DARK);
  drawTextCenteredX(buf, 93, 74, numCol, 5);
  float ratio = (float)secondsLeft / (float)SOS_DURATION_SEC;
  drawProgressBar(22, 134, 142, 10, ratio, numCol, C_TRACK);
}

void updateTheftAlarmTimerUI(unsigned long now) {
  char buf[12];
  unsigned long phaseDur = alarmCooldown ? ALARM_COOLDOWN_MS : ALARM_CYCLE_MS;
  unsigned long elapsed  = now - alarmPhaseStartMs;
  int remSec = (elapsed < phaseDur) ? (int)((phaseDur - elapsed + 999) / 1000) : 0;
  float ratio = (phaseDur > 0 && elapsed < phaseDur) ? (float)(phaseDur - elapsed) / (float)phaseDur : 0.0f;

  if (alarmExhausted) {
    tft.fillRect(220, 92, 84, 22, C_SURFACE);
    drawTextCenteredX("NGAT", 262, 96, C_AMBER, 2);
    drawProgressBar(22, 156, 276, 8, 0.0f, C_AMBER, C_TRACK);
    return;
  }
  if (remSec == lastDrawnAlarmSec) return;
  lastDrawnAlarmSec = remSec;

  snprintf(buf, sizeof(buf), "%ds", remSec);
  uint16_t col = alarmCooldown ? C_AMBER : C_RED;
  tft.fillRect(220, 92, 84, 22, C_SURFACE);
  drawTextCenteredX(buf, 262, 96, col, 2);
  drawProgressBar(22, 156, 276, 8, ratio, col, C_TRACK);
}

void updateFallPendingBar(unsigned long now) {
  char buf[34];
  float targetSec = (fallHadImpact ? FALL_CONFIRM_IMPACT_MS : FALL_CONFIRM_STATIC_MS) / 1000.0f;
  float heldSec   = (now - fallStartMs) / 1000.0f;
  if (heldSec > targetSec) heldSec = targetSec;
  float ratio = (targetSec > 0.0f) ? (heldSec / targetSec) : 0.0f;

  drawCard(8, 206, 304, 28, C_RED, C_RED_DARK);
  tft.fillRect(9, 210, 4, 20, C_RED);
  snprintf(buf, sizeof(buf), "CANH BAO NGA: %.1f/%.1fs", heldSec, targetSec);
  drawTextAt(buf, 20, 216, C_HEADLIGHT, 1);
  drawProgressBar(188, 216, 114, 8, ratio, C_RED, C_TRACK);
}

// ===================== VE TUNG MAN HINH (NGANG 320x240) =====================
void drawScreen() {
  unsigned long now = millis();
  char buf[36], buf2[24];
  int vibCnt = getVibPulseCount(now);
  bool envOk = (ahtOk || bmpOk);
  tft.fillScreen(C_BG);

  // --- 1. Man hinh SOS dang dem nguoc ---
  if (sosActive && !sosSent) {
    drawAlertHeaderBar("CANH BAO SOS - XE NGA", C_RED, C_TEXT, C_HEADLIGHT);

    drawCard(10, 38, 166, 144, C_RED, C_RED_DARK);
    drawTextCenteredX("DEM NGUOC GUI SOS", 93, 48, C_SUBTEXT, 1);
    updateSosCountdownBox(sosCountdown);
    drawTextCenteredX("COI TAT KHI DANG DEM", 93, 156, C_SUBTEXT, 1);

    drawCard(184, 38, 126, 62, C_LINE, C_SURFACE);
    drawTextAt("GOC NGHIENG", 192, 46, C_SUBTEXT, 1);
    snprintf(buf, sizeof(buf), "%.0f", fmaxf(fabsf(rollDeg), fabsf(pitchDeg)));
    drawTextAt(buf, 192, 62, C_RED, 2);
    drawDegreeSymbol(192 + (int)strlen(buf) * 12 + 4, 65, 2, C_RED);
    drawTextAt("HET 0s: HU COI", 192, 84, C_AMBER, 1);

    drawCard(184, 108, 126, 74, C_TEXT, C_RED);
    drawTextCenteredX("NUT DO", 247, 118, C_TEXT, 2);
    drawTextCenteredX("HUY SOS", 247, 140, C_HEADLIGHT, 2);
    drawTextCenteredX("BAM DE HUY", 247, 164, C_TEXT, 1);

    drawCard(10, 190, 300, 42, C_LINE, C_SURFACE);
    drawTextCenteredX("NUT DO (GPIO 17): HUY CANH BAO KHAN CAP", 160, 199, C_TEXT, 1);
    drawTextCenteredX("Sau khi huy, dung thang xe <= 40 deg de reset", 160, 215, C_SUBTEXT, 1);
    return;
  }

  // --- 2. Man hinh da kich hoat SOS ---
  if (sosActive && sosSent) {
    drawAlertHeaderBar("DA KICH HOAT SOS", C_RED, C_TEXT, C_HEADLIGHT);

    drawCard(10, 38, 180, 144, C_RED, C_RED_DARK);
    drawTextCenteredX(ENABLE_TELEGRAM_SOS ? "DA GUI TELEGRAM" : "CANH BAO KHAN CAP", 100, 52, C_TEXT, 1);
    drawTextCenteredX("NGUOI THAN / 115", 100, 74, C_HEADLIGHT, 2);
    snprintf(buf, sizeof(buf), "Xe nga qua %d giay!", SOS_DURATION_SEC);
    drawTextCenteredX(buf, 100, 112, C_SUBTEXT, 1);
    drawTextCenteredX("COI DANG BAO DONG!", 100, 138, C_RED, 1);

    drawCard(198, 38, 112, 144, C_TEXT, C_RED);
    drawTextCenteredX("BAM", 254, 62, C_TEXT, 2);
    drawTextCenteredX("NUT DO", 254, 92, C_HEADLIGHT, 2);
    drawTextCenteredX("TAT COI", 254, 122, C_TEXT, 2);

    drawCard(10, 190, 300, 42, C_LINE, C_SURFACE);
    drawTextCenteredX("NUT DO (GPIO 17): TAT COI & HUY SOS", 160, 199, C_TEXT, 1);
    drawTextCenteredX("Dung thang xe <= 40 deg de san sang giam sat lai", 160, 215, C_SUBTEXT, 1);
    return;
  }

  // --- 3. Man hinh chong trom Cap 2 ---
  if (theftLevel == 2) {
    drawAlertHeaderBar("BAO DONG CHONG TROM", C_RED, C_TEXT, C_HEADLIGHT);

    const char* reasonTitle = (level2Source == LVL2_EXTREME_TILT) ? "XE BI DI CHUYEN / NANG XE!" : "PHAT HIEN XAM NHAP / RUNG MANH!";
    drawCard(10, 38, 300, 26, C_AMBER, C_RED_DARK);
    drawTextCenteredX(reasonTitle, 160, 47, C_HEADLIGHT, 1);

    // 3 the chi so: LECH GOC | RUNG DONG | CON LAI
    drawCard(10, 70, 96, 54, C_LINE, C_SURFACE);
    drawTextCenteredX("LECH GOC", 58, 78, C_SUBTEXT, 1);
    snprintf(buf, sizeof(buf), "%.0f", angleDelta);
    int wDeg = (int)strlen(buf) * 12;
    int xDeg = 58 - (wDeg + 6) / 2;
    drawTextAt(buf, xDeg, 96, C_AMBER, 2);
    drawDegreeSymbol(xDeg + wDeg + 4, 99, 2, C_AMBER);

    drawCard(112, 70, 96, 54, C_LINE, C_SURFACE);
    drawTextCenteredX("RUNG DONG", 160, 78, C_SUBTEXT, 1);
    snprintf(buf, sizeof(buf), "%d/%d", vibCnt, VIB_PULSES_TRIGGER);
    drawTextCenteredX(buf, 160, 96, vibCnt > 0 ? C_AMBER : C_TEXT, 2);

    drawCard(214, 70, 96, 54, C_LINE, C_SURFACE);
    drawTextCenteredX(alarmExhausted ? "TRANG THAI" : "CON LAI", 262, 78, C_SUBTEXT, 1);
    drawTextCenteredX(alarmExhausted ? "NGAT" : "--s", 262, 96, alarmExhausted ? C_AMBER : C_RED, 2);

    // Thanh chu ky hu coi
    uint16_t cycCol = alarmExhausted ? C_AMBER : (alarmCooldown ? C_AMBER : C_RED);
    drawCard(10, 130, 300, 44, cycCol, C_SURFACE);
    if (alarmExhausted) {
      snprintf(buf, sizeof(buf), "DA NGAT COI (HET %d CHU KY)", MAX_ALARM_CYCLES);
    } else if (alarmCooldown) {
      snprintf(buf, sizeof(buf), "TAM NGHI - CHU KY %d/%d", alarmCycleCount, MAX_ALARM_CYCLES);
    } else {
      snprintf(buf, sizeof(buf), "DANG HU COI - CHU KY %d/%d", alarmCycleCount, MAX_ALARM_CYCLES);
    }
    drawTextCenteredX(buf, 160, 139, cycCol, 1);

    lastDrawnAlarmSec = -1;
    updateTheftAlarmTimerUI(now);

    drawCard(10, 182, 300, 48, C_TEXT, C_SURFACE2);
    drawTextCenteredX("GIU NUT DEN >= 1s", 160, 190, C_TEXT, 2);
    drawTextCenteredX("DE TAT BAO DONG VA MO KHOA XE", 160, 214, C_AMBER, 1);
    return;
  }

  // --- 4. Man hinh chong trom Cap 1 (im lang, chi sang LED Do) ---
  if (theftLevel == 1) {
    drawAlertHeaderBar("CANH BAO NHE", C_AMBER, C_BG, C_BG);

    const char* warnTitle = "DANG KIEM TRA RUNG DONG";
    if (prewarnSource == 1)      warnTitle = "PHAT HIEN NGUOI GAN XE (PIR)";
    else if (prewarnSource == 2) warnTitle = "CO RUNG / NGHIENG XE NHE";
    drawCard(10, 38, 300, 26, C_AMBER, C_AMBER_DARK);
    drawTextCenteredX(warnTitle, 160, 47, C_AMBER, 1);

    drawCard(10, 72, 96, 56, C_LINE, C_SURFACE);
    drawTextCenteredX("LECH GOC", 58, 80, C_SUBTEXT, 1);
    snprintf(buf, sizeof(buf), "%.0f", angleDelta);
    int wDeg = (int)strlen(buf) * 12;
    int xDeg = 58 - (wDeg + 6) / 2;
    drawTextAt(buf, xDeg, 98, angleDelta > TAMPER_ANGLE_DEG ? C_AMBER : C_TEXT, 2);
    drawDegreeSymbol(xDeg + wDeg + 4, 101, 2, angleDelta > TAMPER_ANGLE_DEG ? C_AMBER : C_TEXT);

    drawCard(112, 72, 96, 56, C_LINE, C_SURFACE);
    drawTextCenteredX("RUNG DONG", 160, 80, C_SUBTEXT, 1);
    snprintf(buf, sizeof(buf), "%d/%d", vibCnt, VIB_PULSES_TRIGGER);
    drawTextCenteredX(buf, 160, 98, vibCnt > 0 ? C_AMBER : C_TEXT, 2);

    drawCard(214, 72, 96, 56, C_LINE, C_SURFACE);
    drawTextCenteredX("COI BAO", 262, 80, C_SUBTEXT, 1);
    drawTextCenteredX("TAT", 262, 98, C_SUBTEXT, 2);

    drawCard(10, 136, 300, 28, C_LINE, C_SURFACE);
    drawTextCenteredX(ENABLE_PIR ? "Dang xac nhan kep PIR + MPU (chi sang LED Do)" :
                                   "Canh bao rung nhe - Chi sang LED Do",
                      160, 146, C_SUBTEXT, 1);

    drawCard(10, 172, 300, 58, C_OK, C_OK_DARK);
    drawTextCenteredX("GIU NUT DEN >= 1s", 160, 184, C_OK, 2);
    drawTextCenteredX("DE TAT CANH BAO VA MO KHOA XE", 160, 210, C_TEXT, 1);
    return;
  }

  // ==================== TAB 1/2: LAI XE (DONG HO NGHIENG + ANH SANG) ====================
  if (currentPage == 0) {
    drawTopStatusBar(0);

    // Trai: Dong ho do do nghieng ban nguyet
    drawLeanGaugeStatic();
    updateLeanGauge(true);

    // Phai 1: ANH SANG (BH1750 Lux + Den pha)
    drawTab1LightCard();

    // Phai 2: NHIET / AM (AHT20 / BMP280)
    drawCard(200, 91, 112, 52, C_LINE, C_SURFACE);
    if (ahtOk && fogOrWetRoad) tft.fillRect(201, 95, 3, 44, C_AMBER);
    drawTextAt("NHIET / AM", 208, 97, C_SUBTEXT, 1);
    drawTextRight((ahtOk && fogOrWetRoad) ? "SUONG" : (ahtOk ? "AHT" : (bmpOk ? "BMP" : "LOI")),
                  306, 97, (ahtOk && fogOrWetRoad) ? C_AMBER : (envOk ? C_DIM : C_RED), 1);
    if (envOk) {
      snprintf(buf, sizeof(buf), "%.1f", tempC);
      drawTextAt(buf, 208, 111, C_TEXT, 2);
      int cxDeg = 208 + (int)strlen(buf) * 12 + 3;
      drawDegreeSymbol(cxDeg, 114, 2, C_TEXT);
      drawTextAt("C", cxDeg + 5, 111, C_TEXT, 2);
    } else {
      drawTextAt("--.- C", 208, 111, C_RED, 2);
    }
    if (ahtOk) snprintf(buf, sizeof(buf), "DO AM: %.0f%%", humPct);
    else       strcpy(buf, "DO AM: --%");
    drawTextAt(buf, 208, 131, (ahtOk && humPct >= 90.0f) ? C_AMBER : C_SUBTEXT, 1);

    // Phai 3: BAO VE XE (Khoa / Chong trom)
    uint16_t secCol = isArmed ? C_AMBER : C_OK;
    drawCard(200, 148, 112, 52, isArmed ? C_AMBER : C_LINE, C_SURFACE);
    tft.fillRect(201, 152, 3, 44, secCol);
    drawTextAt("BAO VE XE", 210, 154, C_SUBTEXT, 1);
    drawTextAt(isArmed ? "DA KHOA" : "MO KHOA", 210, 168, secCol, 2);
    if (isArmed) {
      snprintf(buf, sizeof(buf), "L:%.0fd  R:%d/%d", angleDelta, vibCnt, VIB_PULSES_TRIGGER);
      drawTextAt(buf, 210, 188, C_SUBTEXT, 1);
    } else {
      drawTextAt("SOS SAN SANG", 210, 188, C_SUBTEXT, 1);
    }

    // Thanh trang thai duoi cung (x=8, y=206, w=304, h=28)
    if (fallPending && !isArmed) {
      updateFallPendingBar(now);
    } else if (fallLatch && !isArmed) {
      drawCard(8, 206, 304, 28, C_AMBER, C_AMBER_DARK);
      tft.fillRect(9, 210, 4, 20, C_AMBER);
      drawTextAt("DUNG THANG XE (<=40 deg) DE RESET SOS", 20, 216, C_AMBER, 1);
    } else if (slipperyTurnWarn) {
      drawCard(8, 206, 304, 28, C_AMBER, C_AMBER_DARK);
      tft.fillRect(9, 210, 4, 20, C_AMBER);
      drawTextAt("DUONG TRON - GIAM GOC NGHIENG!", 20, 216, C_AMBER, 1);
    } else if (toastMsg[0] != '\0' && (now - lastToastMs < 3500)) {
      drawCard(8, 206, 304, 28, C_AMBER, C_SURFACE2);
      tft.fillRect(9, 210, 4, 20, C_AMBER);
      drawTextCenteredX(toastMsg, 160, 216, C_TEXT, 1);
    } else if (isArmed) {
      drawCard(8, 206, 304, 28, C_AMBER, C_AMBER_DARK);
      tft.fillRect(9, 210, 4, 20, C_AMBER);
      drawTextAt("CHONG TROM BAT | GIU NUT DEN 1s: MO", 20, 216, C_TEXT, 1);
    } else if (!mpuOk || !ahtOk || !bmpOk || !bhOk) {
      drawCard(8, 206, 304, 28, C_RED, C_RED_DARK);
      tft.fillRect(9, 210, 4, 20, C_RED);
      snprintf(buf, sizeof(buf), "LOI I2C:%s%s%s%s",
               mpuOk ? "" : " MPU", ahtOk ? "" : " AHT",
               bmpOk ? "" : " BMP", bhOk  ? "" : " LUX");
      drawTextAt(buf, 20, 216, C_RED, 1);
      drawTextRight("TU KET NOI LAI", 304, 216, C_SUBTEXT, 1);
    } else {
      drawCard(8, 206, 304, 28, C_LINE, C_SURFACE);
      tft.fillCircle(19, 220, 3, C_OK);
      drawTextAt("SAN SANG", 28, 216, C_TEXT, 1);
      drawTextRight("DEN:TAB | 1s:KHOA | 3s:TAT", 304, 216, C_DIM, 1);
    }
  }
  // ==================== TAB 2/2: THONG SO (MOI TRUONG + LUX + CHONG TROM) ====================
  else {
    drawTopStatusBar(1);

    // Hang tren: 3 the (y=34, h=82, w=98 tai x=8, 111, 214)
    // (0,0) NHIET & AM
    drawCard(8, 34, 98, 82, C_LINE, C_SURFACE);
    drawTextAt("NHIET & AM", 15, 42, C_SUBTEXT, 1);
    if (envOk) {
      snprintf(buf, sizeof(buf), "%.1f", tempC);
      drawTextAt(buf, 15, 56, C_TEXT, 2);
      int dx = 15 + (int)strlen(buf) * 12 + 3;
      drawDegreeSymbol(dx, 59, 2, C_TEXT);
      drawTextAt("C", dx + 5, 56, C_TEXT, 2);
    } else {
      drawTextAt("LOI", 15, 56, C_RED, 2);
    }
    if (ahtOk) {
      snprintf(buf, sizeof(buf), "AM: %.1f%%", humPct);
      drawTextAt(buf, 15, 80, humPct >= 90.0f ? C_AMBER : C_TEXT, 1);
      snprintf(buf2, sizeof(buf2), "SUONG:%.1f", dewPointC);
      drawTextAt(buf2, 15, 97, fogOrWetRoad ? C_AMBER : C_SUBTEXT, 1);
      drawDegreeSymbol(15 + (int)strlen(buf2) * 6 + 3, 98, 2, fogOrWetRoad ? C_AMBER : C_SUBTEXT);
    } else {
      drawTextAt("AM: --.-%", 15, 80, C_DIM, 1);
      drawTextAt("AHT20 LOI", 15, 97, C_RED, 1);
    }

    // (0,1) BH1750 LUX + DEN PHA
    uint16_t lxAccent = (!isArmed && headlightMode == 1) ? C_HEADLIGHT :
                        ((!isArmed && headlightMode == 2) ? C_AMBER : (bhOk ? C_LINE : C_RED));
    drawCard(111, 34, 98, 82, C_LINE, C_SURFACE);
    tft.fillRect(112, 38, 3, 74, lxAccent);
    drawTextAt("BH1750 LUX", 119, 42, C_SUBTEXT, 1);
    formatLuxValue(luxVal, buf, sizeof(buf));
    drawTextAt(buf, 119, 56, bhOk ? C_TEXT : C_RED, 2);
    if (bhOk) {
      drawTextAt("lx", 119 + (int)strlen(buf) * 12 + 3, 63, C_SUBTEXT, 1);
    }
    drawProgressBar(119, 79, 82, 6, bhOk ? (luxVal / 500.0f) : 0.0f,
                    (lxAccent == C_LINE) ? C_SUBTEXT : lxAccent, C_TRACK);
    const char* phaLabel = "PHA: TAT";
    uint16_t phaLCol = C_DIM;
    if (isArmed)                 { phaLabel = "PHA: KHOA";  phaLCol = C_DIM;       }
    else if (!bhOk)              { phaLabel = "BH1750 LOI"; phaLCol = C_RED;       }
    else if (headlightMode == 1) { phaLabel = "PHA: TOI";   phaLCol = C_HEADLIGHT; }
    else if (headlightMode == 2) { phaLabel = "PHA: SUONG"; phaLCol = C_AMBER;     }
    drawTextAt(phaLabel, 119, 97, phaLCol, 1);

    // (0,2) AP SUAT (BMP280)
    drawCard(214, 34, 98, 82, C_LINE, C_SURFACE);
    drawTextAt("AP SUAT", 221, 42, C_SUBTEXT, 1);
    if (bmpOk) {
      snprintf(buf, sizeof(buf), "%.0f", pressHpa);
      drawTextAt(buf, 221, 56, C_TEXT, 2);
      drawTextAt("hPa", 221 + (int)strlen(buf) * 12 + 3, 63, C_SUBTEXT, 1);
      float dAlt = 44330.0f * (1.0f - powf(pressHpa / basePressHpa, 0.1903f));
      snprintf(buf2, sizeof(buf2), "CAO:%+.1fm", dAlt);
      drawTextAt(buf2, 221, 80, C_SUBTEXT, 1);
    } else {
      drawTextAt("LOI", 221, 56, C_RED, 2);
      drawTextAt("BMP280 --", 221, 80, C_RED, 1);
    }
    if (ahtOk && fogOrWetRoad) drawTextAt("SUONG/TRON", 221, 97, C_AMBER, 1);
    else if (envOk)            drawTextAt("KHO RAO",    221, 97, C_OK,    1);
    else                       drawTextAt("MAT I2C",    221, 97, C_RED,   1);

    // Hang duoi: 1 the CHONG TROM & CAM BIEN rong toan chieu ngang (x=8, y=122, w=304, h=72)
    uint16_t lockCol = isArmed ? C_AMBER : C_OK;
    drawCard(8, 122, 304, 72, isArmed ? C_AMBER : C_LINE, C_SURFACE);
    tft.fillRect(9, 126, 3, 64, lockCol);

    // Nua trai: Trang thai chong trom
    drawTextAt("CHONG TROM", 18, 129, C_SUBTEXT, 1);
    const char* pirTag = !ENABLE_PIR ? "PIR:OFF" : ((now < PIR_WARMUP_MS) ? "PIR:.." : (pirState ? "PIR:CO" : "PIR:ON"));
    drawTextRight(pirTag, 166, 129, (!ENABLE_PIR) ? C_DIM : (pirState ? C_AMBER : C_OK), 1);

    drawTextAt(isArmed ? "DA KHOA" : "MO KHOA", 18, 145, lockCol, 2);
    if (isArmed) {
      snprintf(buf, sizeof(buf), "LECH GOC: %.1f", angleDelta);
      uint16_t dCol = (angleDelta > TAMPER_ANGLE_DEG) ? C_AMBER : C_SUBTEXT;
      drawTextAt(buf, 18, 173, dCol, 1);
      drawDegreeSymbol(18 + (int)strlen(buf) * 6 + 3, 174, 2, dCol);
    } else {
      drawTextAt("SOS TU DONG: >55", 18, 173, C_SUBTEXT, 1);
      drawDegreeSymbol(18 + 16 * 6 + 3, 174, 2, C_SUBTEXT);
    }

    // Vach chia doc giua 2 nua
    tft.drawFastVLine(176, 130, 56, C_LINE);

    // Nua phai: Thanh rung dong 4 vach + 4 den trang thai I2C
    drawTextAt("RUNG DONG", 186, 129, C_SUBTEXT, 1);
    snprintf(buf, sizeof(buf), "%d/%d", vibCnt, VIB_PULSES_TRIGGER);
    drawTextRight(buf, 304, 129, vibCnt > 0 ? C_AMBER : C_SUBTEXT, 1);

    for (int i = 0; i < VIB_PULSES_TRIGGER; i++) {
      int bx = 186 + i * 30;
      uint16_t segCol = (i < vibCnt) ? ((vibCnt >= VIB_PULSES_TRIGGER - 1) ? C_RED : C_AMBER) : C_TRACK;
      tft.fillRoundRect(bx, 146, 26, 9, 2, segCol);
    }

    const char* sNames[4] = { "MPU", "AHT", "BMP", "LUX" };
    const bool  sOk[4]    = { mpuOk, ahtOk, bmpOk, bhOk };
    for (int i = 0; i < 4; i++) {
      int sx = 186 + i * 30;
      tft.fillCircle(sx + 2, 176, 2, sOk[i] ? C_OK : C_RED);
      drawTextAt(sNames[i], sx + 7, 173, sOk[i] ? C_SUBTEXT : C_RED, 1);
    }

    // Thanh trang thai duoi cung (x=8, y=200, w=304, h=32)
    bool inSettle = (isArmed && (now - armStartMs <= ARM_SETTLE_MS));
    if (toastMsg[0] != '\0' && (now - lastToastMs < 3500)) {
      drawCard(8, 200, 304, 32, C_AMBER, C_SURFACE2);
      tft.fillRect(9, 204, 4, 24, C_AMBER);
      drawTextCenteredX(toastMsg, 160, 212, C_TEXT, 1);
    } else if (inSettle) {
      drawCard(8, 200, 304, 32, C_AMBER, C_AMBER_DARK);
      tft.fillRect(9, 204, 4, 24, C_AMBER);
      drawTextAt("DANG ON DINH CAM BIEN CHONG TROM (3s)...", 20, 212, C_AMBER, 1);
    } else if (isArmed) {
      drawCard(8, 200, 304, 32, C_AMBER, C_AMBER_DARK);
      tft.fillRect(9, 204, 4, 24, C_AMBER);
      snprintf(buf, sizeof(buf), "MOC KHOA: R=%+.0f P=%+.0f | GIU DEN 1s: MO", baseRoll, basePitch);
      drawTextAt(buf, 20, 212, C_TEXT, 1);
    } else if (slipperyTurnWarn) {
      drawCard(8, 200, 304, 32, C_AMBER, C_AMBER_DARK);
      tft.fillRect(9, 204, 4, 24, C_AMBER);
      drawTextAt("DUONG TRON + VAO CUA >25 deg - GIAM NGHIENG!", 20, 212, C_AMBER, 1);
    } else if (ahtOk && fogOrWetRoad) {
      drawCard(8, 200, 304, 32, C_AMBER, C_AMBER_DARK);
      tft.fillRect(9, 204, 4, 24, C_AMBER);
      drawTextAt("SUONG MU / DUONG TRON - TU DONG BAT DEN", 20, 212, C_AMBER, 1);
    } else if (headlightMode == 1) {
      drawCard(8, 200, 304, 32, C_HEADLIGHT, C_SURFACE);
      tft.fillRect(9, 204, 4, 24, C_HEADLIGHT);
      drawTextAt("TROI TOI (<40 lx) -> DEN PHA DANG BAT", 20, 212, C_HEADLIGHT, 1);
    } else {
      drawCard(8, 200, 304, 32, C_LINE, C_SURFACE);
      tft.fillRect(9, 204, 4, 24, C_OK);
      drawTextAt("KHO RAO | GIU NUT DEN 1s:KHOA | 3s:TAT", 20, 212, C_SUBTEXT, 1);
    }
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

  drawCard(30, 38, 260, 164, C_LINE, C_SURFACE);
  tft.fillRect(31, 42, 4, 156, C_AMBER);
  drawTextCenteredX(title, 160, 56, C_AMBER, 2);
  drawTextCenteredX(subtitle, 160, 86, C_TEXT, 1);
  drawTextCenteredX("Den pha & SOS: DA TAT", 160, 104, C_SUBTEXT, 1);

  tft.drawFastHLine(52, 126, 216, C_LINE);
  drawTextCenteredX("GIU NUT DEN 2.5s DE BAT LAI XE", 160, 144, C_TEXT, 1);
  drawTextCenteredX("(Hoac giu nut BOOT tren bo mach)", 160, 166, C_DIM, 1);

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
    peakRollDeg        = 0.0f;
    lightChangePending = false;
    startFeedbackBeep(1000, 140, now);
    showToast("DA TAT & MO KHOA", now);
    Serial.println("[NUT DEN 1s] Da tat bao dong chong trom -> MO KHOA & ve Tab 1/2.");
    return;
  }

  isArmed = !isArmed;
  clearTheftState();
  lightChangePending = false;
  peakRollDeg = 0.0f;
  if (isArmed) {
    currentPage      = 1; // Chuyen sang Tab 2/2: THONG SO (Chong trom)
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
    Serial.printf("[NUT DEN 1s] KHOA XE -> TAT den pha, chuyen Tab 2/2 (on dinh %lus).\n",
                  (unsigned long)(ARM_SETTLE_MS / 1000));
  } else {
    currentPage = 0; // Ve Tab 1/2: LAI XE
    startFeedbackBeep(1000, 140, now);
    showToast("DA MO KHOA XE", now);
    Serial.println("[NUT DEN 1s] MO KHOA XE -> ve Tab 1/2, bat lai tu dong den pha.");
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
    drawPowerOffScreen("XE DA TAT MAY", "Che do ngu cho (Standby)", now);
    Serial.println("[POWER] DA TAT XE (Nut Den 3s) -> Tat den pha & man hinh.");
  } else {
    bikeOn             = true;
    standbyScreenOn    = false;
    tft.sendCommand(ILI9341_DISPON);
    currentPage        = 0;
    peakRollDeg        = 0.0f;
    lightChangePending = false;
    startFeedbackBeep(1400, 140, now);
    showToast("DA BAT XE!", now);
    needFullRedraw     = true;
    Serial.println("[POWER] DA BAT XE (Nut Den 2.5s) -> Ve Tab 1/2.");
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== SMART 2-WHEELER V5 (ESP32-S3 - NGANG 320x240 - 2 TAB) ===");

  pinMode(TFT_CS, OUTPUT);     digitalWrite(TFT_CS, HIGH);
  pinMode(LED_YELLOW, OUTPUT); digitalWrite(LED_YELLOW, LOW);
  pinMode(LED_RED, OUTPUT);    digitalWrite(LED_RED, LOW);
  pinMode(BUZZER_PIN, OUTPUT); buzzerOff();
  pinMode(PIR_PIN, INPUT);

  pinMode(BTN_PAGE, INPUT_PULLUP);
  pinMode(BTN_CANCEL, INPUT_PULLUP);
  pinMode(BTN_BOOT, INPUT_PULLUP);

  resetVibHistory();
  peakRollDeg = 0.0f;

  // 1. Khoi tao TFT ILI9341 tren HSPI 4 MHz, xoay ngang 320x240 (MISO = -1)
  tftSPI.begin(TFT_SCK, TFT_MISO, TFT_MOSI, TFT_CS);
  tft.begin(TFT_SPI_HZ);
  tft.setRotation(TFT_ROTATION);
  tft.fillScreen(C_BG);

  // Man hinh khoi dong tinh gon kieu OEM
  drawCard(36, 56, 248, 128, C_LINE, C_SURFACE);
  drawTextCenteredX("SMART 2-WHEELER", 160, 76, C_TEXT, 2);
  tft.drawFastHLine(76, 102, 168, C_LINE);
  drawTextCenteredX("KHOI TAO CAM BIEN I2C...", 160, 118, C_SUBTEXT, 1);
  drawProgressBar(68, 144, 184, 6, 0.25f, C_TEXT, C_TRACK);

  // 2. Khoi tao Bus I2C 100 kHz, timeout 50 ms
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(50);
  scanI2CBus();

  if (initMpu(true)) Serial.printf("[OK] MPU (0x68, WHO_AM_I=0x%02X)\n", mpuWhoAmI);
  else               Serial.println("[ERR] MPU (0x68) -> tu thu lai moi 10s");
  drawProgressBar(68, 144, 184, 6, 0.50f, C_TEXT, C_TRACK);

  Serial.println(initAht()    ? "[OK] AHT20 (0x38)"                         : "[ERR] AHT20 -> tu thu lai moi 10s");
  if (initBmp())    Serial.printf("[OK] BMP280 (0x%02X)\n", bmpAddr);
  else              Serial.println("[ERR] BMP280 (0x76/0x77) -> tu thu lai moi 10s");
  drawProgressBar(68, 144, 184, 6, 0.75f, C_TEXT, C_TRACK);

  if (initBh1750()) Serial.printf("[OK] BH1750 (0x%02X)\n", bhAddr);
  else              Serial.println("[ERR] BH1750 (0x23/0x5C) -> tu thu lai moi 10s");
  drawProgressBar(68, 144, 184, 6, 1.00f, C_OK, C_TRACK);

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

  delay(450);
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
  //     - Bam ngan (<1s)            : Doi 2 Tab (LAI XE <-> THONG SO)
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
        drawPowerOffScreen("XE DANG TAT MAY", "Giu Nut Den 2.5s de bat", now);
      } else if (held >= BTN_ARM_HOLD_MS) {
        handleArmOrDisarmToggle(now);
      } else if (!sosActive && theftLevel == 0) {
        currentPage = (currentPage + 1) % 2; // CHI 2 TAB: 0 <-> 1
        needFullRedraw = true;
      }
    }
  }

  // 1B. Nut Do (GPIO 17): CHI huy / tat SOS xe nga
  if (now - lastCancelBtnMs > 250 && digitalRead(BTN_CANCEL) == LOW) {
    lastCancelBtnMs = now;
    if (!bikeOn) {
      drawPowerOffScreen("XE DANG TAT MAY", "Giu Nut Den 2.5s de bat", now);
    } else if (sosActive) {
      clearSosState();
      if (mpuOk && (fabsf(rollDeg) > UPRIGHT_DEG || fabsf(pitchDeg) > UPRIGHT_DEG)) {
        fallLatch = true;
      }
      startFeedbackBeep(900, 120, now);
      showToast("DA HUY CANH BAO SOS!", now);
      Serial.println("[NUT DO] Da HUY SOS xe nga (dung xe <= 40 deg de reset).");
      needFullRedraw = true;
    } else if (theftLevel > 0) {
      showToast("GIU NUT DEN >= 1s!", now);
      Serial.println("[NUT DO] Tu choi tat chong trom! Hay GIU NUT DEN >= 1s.");
      needFullRedraw = true;
    } else {
      showToast("GIU NUT DEN 1s: KHOA XE", now);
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

  // 2A. Doc MPU6050 / MPU6500 toc do cao (50 Hz) + tinh gia toc DONG & goc nghieng cuc dai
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
        float absR = fabsf(rollDeg);
        if (absR <= 90.0f && absR > peakRollDeg) peakRollDeg = absR;
      }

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
              currentPage    = 1; // Tab 2/2: THONG SO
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

  // 4. Lam moi man hinh (toi uu ve cuc bo cho dong ho nghieng & the anh sang)
  bool curSettle = (isArmed && (now - armStartMs <= ARM_SETTLE_MS));
  int  curVib    = getVibPulseCount(now);

  if (!sosActive && theftLevel == 1 && !needFullRedraw) {
    if (curVib != lastDrawnVib || fabsf(angleDelta - lastDrawnDelta) >= 1.0f) {
      needFullRedraw = true;
    }
  } else if (!sosActive && theftLevel == 0 && !needFullRedraw) {
    if (currentPage == 0) {
      if (fallPending && !isArmed && (now - lastFallBarMs >= 200)) {
        lastFallBarMs = now;
        updateFallPendingBar(now);
      }

      // Ve lai toan man hinh khi thong so roi rac thay doi
      if (ahtOk != lastDrawnAhtOk ||
          bmpOk != lastDrawnBmpOk ||
          bhOk != lastDrawnBhOk ||
          mpuOk != lastDrawnMpuOk ||
          pirState != lastDrawnPir ||
          fabsf(tempC - lastDrawnTemp) >= 0.2f ||
          fabsf(humPct - lastDrawnHum) >= 1.0f ||
          headlightMode != lastDrawnLightMode ||
          fogOrWetRoad != lastDrawnFog ||
          isArmed != lastDrawnArmed ||
          (isArmed && (curVib != lastDrawnVib || fabsf(angleDelta - lastDrawnDelta) >= 1.0f)) ||
          fallPending != lastDrawnFallPending ||
          fallLatch != lastDrawnFallLatch ||
          slipperyTurnWarn != lastDrawnSlip) {
        needFullRedraw = true;
      } else {
        // Cap nhat muot dong ho nghieng (10 Hz) & the anh sang BH1750 KHONG nhay man hinh
        if (now - lastGaugeMs >= GAUGE_UPDATE_MS) {
          lastGaugeMs = now;
          updateLeanGauge(false);
        }
        if (bhOk && fabsf(luxVal - lastDrawnLux) >= 10.0f) {
          drawTab1LightCard();
        }
      }
    } else {
      // Tab 2/2: THONG SO (khong hien thi khung MPU tho -> man hinh on dinh khong nhay)
      if (mpuOk != lastDrawnMpuOk ||
          ahtOk != lastDrawnAhtOk ||
          bmpOk != lastDrawnBmpOk ||
          bhOk != lastDrawnBhOk ||
          curSettle != lastDrawnSettle ||
          curVib != lastDrawnVib ||
          fabsf(tempC - lastDrawnTemp) >= 0.2f ||
          fabsf(humPct - lastDrawnHum) >= 0.5f ||
          fabsf(pressHpa - lastDrawnPress) >= 0.5f ||
          fabsf(luxVal - lastDrawnLux) >= 10.0f ||
          (isArmed && fabsf(angleDelta - lastDrawnDelta) >= 1.0f) ||
          fogOrWetRoad != lastDrawnFog ||
          headlightMode != lastDrawnLightMode ||
          slipperyTurnWarn != lastDrawnSlip ||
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
