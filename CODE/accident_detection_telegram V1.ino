/*
  ============================================================================
  ESP32 Accident Detection and Emergency Alert System
  MPU6050 + NEO-6M GPS + MQ-3 + SIM800L + OLED + Telegram (Wi-Fi)
  ----------------------------------------------------------------------------
  Target : ESP32 DevKit / ESP32-WROOM, Arduino ESP32 Core 3.x (3.3.2)
  Library: TinyGPSPlus (by Mikal Hart)  -> Library Manager: "TinyGPSPlus"
           U8g2 (by olikraus)            -> Library Manager: "U8g2"
           Wire, HardwareSerial, WiFi, WiFiClientSecure -> built into the ESP32 core
           (Telegram needs NO extra library: the Bot API is called directly.)

  PINS (do not change - already tested):
    MPU6050 SDA -> GPIO 21        MPU6050 SCL -> GPIO 22   (addr 0x68)
    GPS TX      -> GPIO 32 (ESP32 RX2)   GPS RX -> GPIO 33 (ESP32 TX2)
    MQ-3 DO     -> GPIO 35 (input only, ACTIVE LOW)
    SIM800L TXD -> GPIO 26 (ESP32 RX1)   SIM800L RXD -> GPIO 27 (ESP32 TX1)
    Buzzer      -> GPIO 25
    OLED 1.3" SH1106 (I2C 0x3C) -> shares SDA 21 / SCL 22 with the MPU6050

  Serial Monitor: 115200 baud

  EDIT THE "USER CONFIGURATION" BLOCK BELOW BEFORE UPLOADING.

  PATCH NOTES (earlier patches - no pin / threshold / detection changes):
    1) A failed SMS is retried after the cooldown (UNKNOWN results are not retried).
    2) Last known GPS position (with its age) is sent when no fresh fix exists.
    4) MQ-3 is ignored for the first 30 s (heater warm-up).
    7) Modem echo is turned off (ATE0).

  CHANGES IN THIS VERSION:
    A) Obsolete analog sensor code removed completely (MQ-3 alcohol sensor is kept).
    B) Telegram alert over Wi-Fi (separate FreeRTOS task on core 0, so Wi-Fi/TLS
       delays can never block GPS, buzzer, OLED or accident detection).
    C) SMS goes to two recipients (SMS_NUMBER_1, SMS_NUMBER_2), tracked and
       retried independently (only definitely-failed messages are re-sent).
    D) GPS speed is captured at the moment of impact.
    E) Driver / vehicle / guardian details come from the configuration block.
  ============================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <HardwareSerial.h>
#include <TinyGPSPlus.h>
#include <U8g2lib.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <atomic>
#include <time.h>

// ============================================================================
//                      USER CONFIGURATION  (EDIT THESE)
// ============================================================================
// ---- Wi-Fi + Telegram -------------------------------------------------------
// If any of WIFI_SSID / BOT_TOKEN / CHAT_ID is left as "YOUR_..." Telegram is
// disabled automatically and everything else (including SMS) keeps working.
#define WIFI_SSID      "LAVA"        // 2.4 GHz network (ESP32 has no 5 GHz)
#define WIFI_PASSWORD  "12345678"    // "" for an open network
#define BOT_TOKEN "8957382354:AAEsgqKgyM83C-HGt4cSMjudgAVf2b826rM"        // 
#define CHAT_ID        "8964395791"          // your user / group / channel id 

// TLS: leave EMPTY ("") and the link is encrypted but the server certificate
// is NOT verified (setInsecure). To verify it, paste the PEM of a root CA that
// signs api.telegram.org between R"EOF( and )EOF"  - then the sketch also syncs
// the clock over NTP before connecting (needed for certificate date checks).
#define TELEGRAM_ROOT_CA_PEM  ""

// ---- SMS recipients (SIM800L), international format -------------------------
#define SMS_NUMBER_1   "+918137009645"         // the number that was already in this sketch
#define SMS_NUMBER_2   "+919747421010"         // <-- second recipient (X's = not configured, skipped)

// ---- Driver / vehicle details (used in the Telegram + SMS alerts) -----------
// Any field left "" is simply omitted from the alert. Nothing is invented.
// Keep each value short: one SMS holds 160 characters (long text = extra SMS).
// Use plain GSM characters in these values (no emoji / accents) for the SMS.
#define VEHICLE_NUMBER   "KL01AB1234"     // e.g. "KL 01 AB 1234"
#define DRIVER_NAME      "ASHMIL"
#define BLOOD_GROUP      "O+"     // e.g. "B+"
#define GUARDIAN_NAME    "SHABANA"     // optional
#define GUARDIAN_CONTACT "9961529352"     // e.g. "+919876543210"
#define DRIVER_ADDRESS   "PARRAPUR KK KUND"     // Telegram only (not sent by SMS)

// ============================================================================
//                              PIN DEFINITIONS
// ============================================================================
static const int MPU_SDA_PIN   = 21;
static const int MPU_SCL_PIN   = 22;

static const int GPS_RX_PIN    = 32;   // ESP32 RX  <- GPS TX
static const int GPS_TX_PIN    = 33;   // ESP32 TX  -> GPS RX
static const unsigned long GPS_BAUD = 9600;

static const int MQ3_PIN       = 35;   // input-only pin, DO is ACTIVE LOW

static const int SIM_RX_PIN    = 26;   // ESP32 RX  <- SIM800L TXD
static const int SIM_TX_PIN    = 27;   // ESP32 TX  -> SIM800L RXD
static const unsigned long SIM_BAUD = 9600;

// Buzzer (ACTIVE buzzer): + -> GPIO 25, - -> GND
static const int      BUZZER_PIN          = 25;
static const bool     BUZZER_ACTIVE_HIGH  = true;   // set false for a LOW-trigger buzzer module
static const uint32_t BUZZER_BEEP_MS      = 2000;   // beep length

// ---- OLED 1.3" SH1106 128x64 (I2C, shared bus with the MPU6050) ----
static const uint8_t  OLED_I2C_ADDR   = 0x3C;
static const uint32_t OLED_REFRESH_MS = 500;
static const uint8_t  OLED_TILE_ROWS  = 8;      // 64 px / 8

// ============================================================================
//                               MPU6050 SETTINGS
// ============================================================================
static const uint8_t MPU_ADDR          = 0x68;
static const uint8_t MPU_REG_PWR_MGMT1 = 0x6B;
static const uint8_t MPU_REG_GYRO_CFG  = 0x1B;
static const uint8_t MPU_REG_ACCEL_CFG = 0x1C;
static const uint8_t MPU_REG_ACCEL_OUT = 0x3B;   // 14-byte block starts here
static const uint8_t MPU_REG_WHO_AM_I  = 0x75;

static const uint32_t I2C_CLOCK_HZ     = 400000UL;
static const float ACCEL_LSB_PER_G     = 16384.0f;   // +-2 g
static const float GYRO_LSB_PER_DPS    = 131.0f;     // +-250 deg/s
static const uint32_t MPU_SAMPLE_INTERVAL_MS = 10;   // 100 Hz sampling
static const uint32_t MPU_STARTUP_IGNORE_MS  = 2000; // ignore start-up noise

// ============================================================================
//                       FALL DETECTION THRESHOLDS (tested)
// ============================================================================
static const float    FREE_FALL_THRESHOLD_G     = 0.40f;
static const float    IMPACT_THRESHOLD_G        = 2.00f;
static const float    GYRO_IMPACT_THRESHOLD_DPS = 150.0f;
static const uint32_t FALL_WINDOW_MS            = 1000;   // free-fall -> impact
static const uint32_t CONFIRMATION_TIME_MS      = 1500;   // wait after impact
static const uint32_t STABLE_PERIOD_MS          = 5000;   // must stay still
static const float    STABLE_G_MIN              = 0.80f;
static const float    STABLE_G_MAX              = 1.20f;
static const float    STABLE_GYRO_MAX_DPS       = 20.0f;

// ============================================================================
//                         GPS / MQ-3 / SMS TIMING
// ============================================================================
static const uint32_t GPS_LIVE_FIX_MS     = 5000;    // "GPS FIX: YES" window
static const uint32_t GPS_RECENT_FIX_MS   = 30000;   // fix considered usable for SMS
static const uint32_t GPS_WAIT_MAX_MS     = 10000;   // max wait after accident

static const uint32_t GPS_PRINT_INTERVAL_MS  = 5000;
static const uint32_t MQ3_PRINT_INTERVAL_MS  = 2000;
static const uint32_t DIAG_PRINT_INTERVAL_MS = 10000;
static const uint32_t MQ3_DEBOUNCE_MS        = 300;

static const uint32_t SMS_COOLDOWN_MS        = 60000;
static const uint32_t SMS_PROMPT_TIMEOUT_MS  = 10000;
static const uint32_t SMS_FINAL_TIMEOUT_MS   = 60000;
static const uint32_t SMS_RETRY_DELAY_MS     = 5000;
static const uint8_t  SMS_MAX_ATTEMPTS       = 3;

static const int8_t SMS_RESULT_SENT    = 1;
static const int8_t SMS_RESULT_FAILED  = 0;   // safe to retry
static const int8_t SMS_RESULT_UNKNOWN = -1;  // no final answer, do NOT retry

// ---- PATCH: new constants / variables ----
static const uint32_t MQ3_WARMUP_MS = 30000;   // ignore MQ-3 while the heater warms up
static uint32_t gpsStaleAgeS = 0;              // >0 means the SMS uses an old "last known" position
static bool     smsUnknown   = false;          // last SMS result was UNKNOWN (do not auto-retry)

// ---- Two SMS recipients: every (recipient, part) pair is tracked on its own ----
#define SMS_RECIPIENT_COUNT 2
static const uint8_t  SMS_MAX_PARTS        = 4;      // max SMS per recipient (long text is split, never cut)
static const size_t   SMS_PART_MAX         = 160;    // GSM 7-bit single-SMS limit
static const uint8_t  SMS_MAX_RETRY_ROUNDS = 3;      // cooldown-retry rounds for definitely-failed SMS
static const int8_t   SMS_RESULT_SKIPPED   = 2;      // recipient not configured / invalid
// smsJob[][] values: SMS_RESULT_FAILED (0) = not delivered yet / safe to retry,
//                    SMS_RESULT_SENT (1), SMS_RESULT_UNKNOWN (-1), SMS_RESULT_SKIPPED (2)
static const char *const smsNumbers[SMS_RECIPIENT_COUNT] = { SMS_NUMBER_1, SMS_NUMBER_2 };
static bool     smsRecipientValid[SMS_RECIPIENT_COUNT];
static char     smsParts[SMS_MAX_PARTS][SMS_PART_MAX + 1];
static uint8_t  smsPartCount      = 0;
static bool     smsBuildOverflow  = false;
static int8_t   smsJob[SMS_RECIPIENT_COUNT][SMS_MAX_PARTS];
static bool     eventSnapshotBuilt = false;   // alert text/GPS/speed frozen once per accident event
static uint8_t  smsRetryRounds     = 0;

// ---- Speed captured at impact (GPS speed over ground) ----
static const uint32_t SPEED_MAX_AGE_MS = 3000;   // newest GPS speed must be this fresh at impact
static bool     speedEverValid   = false;
static float    lastSpeedKmph    = 0.0f;
static uint32_t lastSpeedTime    = 0;
static bool     impactSpeedValid = false;
static float    impactSpeedKmph  = 0.0f;

// ---- Telegram over Wi-Fi (runs in its own task on core 0) ----
static const uint32_t TG_WIFI_WAIT_MS        = 20000;   // wait for Wi-Fi per attempt
static const uint32_t TG_RESPONSE_TIMEOUT_MS = 15000;   // wait for Telegram's answer
static const uint32_t TG_RETRY_DELAY_MS      = 10000;
static const uint32_t TG_WIFI_KICK_MS        = 30000;   // idle re-connect interval
static const uint8_t  TG_MAX_ATTEMPTS        = 4;       // only for DEFINITE failures
static const size_t   TG_MSG_MAX             = 1536;
static const size_t   TG_BODY_MAX            = 3400;

static const uint8_t TG_IDLE = 0, TG_QUEUED = 1, TG_SENDING = 2,
                     TG_SENT = 3, TG_FAILED = 4, TG_UNKNOWN = 5, TG_DISABLED = 6;
static const uint8_t TGP_SENT = 0, TGP_RETRYABLE = 1, TGP_REJECTED = 2,
                     TGP_PARSE_ERR = 3, TGP_UNKNOWN = 4;

static bool tgConfigured = false;
// Hand-over between loop() (core 1) and the Telegram task (core 0):
//   loop writes the message buffers only while state is not QUEUED/SENDING,
//   then stores QUEUED. The task owns the buffers from QUEUED until it stores
//   SENT / FAILED / UNKNOWN.
static std::atomic<uint8_t> tgState(TG_DISABLED);
static char tgMessage[TG_MSG_MAX];   // MarkdownV2 version
static char tgPlain[TG_MSG_MAX];     // plain-text fallback (only used if Telegram rejects the markup)
static char tgBody[TG_BODY_MAX];     // JSON request body (task only)
static bool telegramRequested = false;   // one Telegram alert per accident event

// ============================================================================
//                                  OBJECTS
// ============================================================================
HardwareSerial SIM800L(1);
HardwareSerial GPS(2);
TinyGPSPlus gps;
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);   // uses Wire (SDA 21 / SCL 22)

// ============================================================================
//                                   STATE
// ============================================================================
enum FallState : uint8_t {
  STATE_NORMAL = 0,
  STATE_FREE_FALL,
  STATE_IMPACT_DETECTED,
  STATE_FALL_CONFIRMED
};

static FallState fallState = STATE_NORMAL;

// GPS data
static bool     gpsFixAvailable = false;
static double   lastLatitude    = 0.0;
static double   lastLongitude   = 0.0;
static uint32_t lastGPSFixTime  = 0;      // millis() of last valid position (0 = never)
static uint32_t gpsSatellites   = 0;
static double   gpsHdop         = 0.0;
static bool     gpsHdopValid    = false;
static uint32_t gpsFixAgeMs     = 0;

// MPU data
static bool     mpuOk           = false;
static float    latestG         = 1.0f;
static float    latestGyro      = 0.0f;
static uint8_t  mpuFailCount    = 0;
static uint32_t lastMpuSample   = 0;
static uint32_t lastMpuRetry    = 0;
static uint32_t armTime         = 0;      // fall detection armed after this time

// Fall state-machine timers
static uint32_t freeFallStartTime = 0;
static uint32_t impactTime        = 0;
static uint32_t stableStartTime   = 0;
static bool     stableRunning     = false;
static float    peakG             = 0.0f;
static float    peakGyro          = 0.0f;

// MQ-3 data (ACTIVE LOW: LOW = alcohol)
static bool     alcoholDetected   = false;
static bool     alcoholRaw        = false;
static uint32_t alcoholChangeTime = 0;

// SIM800L / SMS
static bool     simOk               = false;
static bool     smsSent             = false;
static bool     accidentHandled     = false;
static uint32_t lastSmsSentTime     = 0;
static uint32_t accidentHandledTime = 0;

// Periodic print timers
static uint32_t lastGpsPrint  = 0;
static uint32_t lastMq3Print  = 0;
static uint32_t lastDiagPrint = 0;

// OLED data
static bool     oledOk        = false;
static uint8_t  oledTileRow   = OLED_TILE_ROWS;   // == OLED_TILE_ROWS -> no frame being sent
static uint32_t oledLastRow   = 0;
static uint32_t oledLastDraw  = 0;
static uint32_t oledHoldUntil = 0;                // alert screen stays until this time

// ============================================================================
//                                  BUZZER
// ============================================================================
static bool     buzzerOn      = false;
static uint32_t buzzerEndTime = 0;

static void buzzerWrite(bool on)
{
  digitalWrite(BUZZER_PIN, (on == BUZZER_ACTIVE_HIGH) ? HIGH : LOW);
}

// Start a 2 second beep (non-blocking). Calling again restarts the 2 s.
static void startBeep()
{
  buzzerOn = true;
  buzzerEndTime = millis() + BUZZER_BEEP_MS;
  buzzerWrite(true);
}

// Turns the buzzer off when the 2 s are over. Called from loop() and from
// feedGPS(), so the beep also ends correctly during the long SMS sending.
static void updateBuzzer()
{
  if (buzzerOn && (int32_t)(millis() - buzzerEndTime) >= 0) {
    buzzerOn = false;
    buzzerWrite(false);
  }
}

// ============================================================================
//                                    GPS
// ============================================================================

// Decode every pending GPS byte and store the latest valid position.
// Safe to call from anywhere (also called while waiting for the SIM800L).
static void feedGPS()
{
  updateBuzzer();

  while (GPS.available() > 0) {
    char c = (char)GPS.read();
    if (gps.encode(c)) {
      if (gps.location.isUpdated() && gps.location.isValid()) {
        lastLatitude   = gps.location.lat();
        lastLongitude  = gps.location.lng();
        lastGPSFixTime = millis();
      }
      if (gps.speed.isUpdated() && gps.speed.isValid()) {
        lastSpeedKmph  = (float)gps.speed.kmph();
        lastSpeedTime  = millis();
        speedEverValid = true;
      }
    }
  }
}

// True if a valid position was received recently enough to put in an SMS.
static bool gpsPositionRecent()
{
  if (lastGPSFixTime == 0) return false;
  return (millis() - lastGPSFixTime) <= GPS_RECENT_FIX_MS;
}

// Called once, at the moment an impact is detected: freezes the newest GPS
// speed (if it is fresh enough) so it is not lost while the vehicle stops.
static void captureImpactSpeed(uint32_t nowMs)
{
  impactSpeedValid = speedEverValid && ((nowMs - lastSpeedTime) <= SPEED_MAX_AGE_MS);
  if (impactSpeedValid) {
    impactSpeedKmph = lastSpeedKmph;
    Serial.printf("[FALL] Speed at impact: %.0f km/h (GPS)\n", impactSpeedKmph);
  } else {
    Serial.println("[FALL] Speed at impact: unavailable (no fresh valid GPS speed).");
  }
}

static void updateGpsStatus()
{
  uint32_t nowMs = millis();

  if (lastGPSFixTime != 0) {
    gpsFixAgeMs = nowMs - lastGPSFixTime;
  } else {
    gpsFixAgeMs = 0;
  }

  gpsFixAvailable = (lastGPSFixTime != 0) && (gpsFixAgeMs <= GPS_LIVE_FIX_MS);

  gpsSatellites = gps.satellites.isValid() ? (uint32_t)gps.satellites.value() : 0;
  gpsHdopValid  = gps.hdop.isValid();
  gpsHdop       = gpsHdopValid ? gps.hdop.hdop() : 0.0;
}

static void printGpsStatus()
{
  if (gpsFixAvailable) {
    Serial.println("GPS FIX: YES");
    Serial.printf("Latitude: %.6f\n", lastLatitude);
    Serial.printf("Longitude: %.6f\n", lastLongitude);
    Serial.printf("Satellites: %lu\n", (unsigned long)gpsSatellites);
    if (gpsHdopValid) {
      Serial.printf("HDOP: %.1f\n", gpsHdop);
    } else {
      Serial.println("HDOP: n/a");
    }
    Serial.printf("Fix age: %lu ms\n", (unsigned long)gpsFixAgeMs);
  } else {
    Serial.println("GPS FIX: NO");
    Serial.println("Waiting for satellite fix...");
    Serial.printf("Satellites: %lu\n", (unsigned long)gpsSatellites);
    if (gps.charsProcessed() < 10) {
      Serial.println("WARNING: no NMEA data from GPS module (check wiring/power).");
    }
  }
  Serial.println();
}

// Wait (max timeoutMs) for a recent GPS position. GPS keeps being decoded.
static bool waitForGpsFix(uint32_t timeoutMs)
{
  uint32_t start = millis();
  uint32_t lastDot = start;

  while (!gpsPositionRecent() && (millis() - start) < timeoutMs) {
    feedGPS();
    if (millis() - lastDot >= 1000) {
      lastDot = millis();
      Serial.print(".");
    }
    delay(5);
  }
  feedGPS();
  Serial.println();
  return gpsPositionRecent();
}

// Non-blocking-style wait that keeps GPS running.
static void waitWithGps(uint32_t durationMs)
{
  uint32_t start = millis();
  while (millis() - start < durationMs) {
    feedGPS();
    delay(5);
  }
}

// ============================================================================
//                                   MQ-3
// ============================================================================
static void updateAlcohol(uint32_t nowMs)
{
  if (nowMs < MQ3_WARMUP_MS) {          // heater still warming up
    alcoholRaw        = false;
    alcoholDetected   = false;
    alcoholChangeTime = nowMs;
    return;
  }

  bool raw = (digitalRead(MQ3_PIN) == LOW);   // LOW = alcohol detected

  if (raw != alcoholRaw) {
    alcoholRaw = raw;
    alcoholChangeTime = nowMs;
  } else if (raw != alcoholDetected && (nowMs - alcoholChangeTime) >= MQ3_DEBOUNCE_MS) {
    alcoholDetected = raw;
    Serial.printf("[MQ-3] State changed: %s\n",
                  alcoholDetected ? "ALCOHOL DETECTED" : "NO ALCOHOL");
    if (alcoholDetected) {
      startBeep();   // 2 s beep when alcohol is detected
    }
  }
}

// ============================================================================
//                                  MPU6050
// ============================================================================
static bool startI2C(bool restart)
{
  if (restart) {
    Wire.end();
    delay(10);
  }
  bool ok = Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(50);
  return ok;
}

static bool mpuWriteReg(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return (Wire.endTransmission() == 0);
}

static bool mpuReadReg(uint8_t reg, uint8_t &value)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) return false;
  value = (uint8_t)Wire.read();
  return true;
}

// Reads the 14-byte block starting at 0x3B and returns
// total acceleration (G) and total gyro magnitude (deg/s).
static bool readMPU6050(float &totalG, float &gyroMag)
{
  uint8_t buf[14];

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_REG_ACCEL_OUT);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;

  for (uint8_t i = 0; i < 14; i++) {
    if (!Wire.available()) return false;
    buf[i] = (uint8_t)Wire.read();
  }

  int16_t axRaw = (int16_t)((buf[0]  << 8) | buf[1]);
  int16_t ayRaw = (int16_t)((buf[2]  << 8) | buf[3]);
  int16_t azRaw = (int16_t)((buf[4]  << 8) | buf[5]);
  // buf[6], buf[7] = temperature (unused)
  int16_t gxRaw = (int16_t)((buf[8]  << 8) | buf[9]);
  int16_t gyRaw = (int16_t)((buf[10] << 8) | buf[11]);
  int16_t gzRaw = (int16_t)((buf[12] << 8) | buf[13]);

  float ax = (float)axRaw / ACCEL_LSB_PER_G;
  float ay = (float)ayRaw / ACCEL_LSB_PER_G;
  float az = (float)azRaw / ACCEL_LSB_PER_G;

  float gx = (float)gxRaw / GYRO_LSB_PER_DPS;
  float gy = (float)gyRaw / GYRO_LSB_PER_DPS;
  float gz = (float)gzRaw / GYRO_LSB_PER_DPS;

  totalG  = sqrtf(ax * ax + ay * ay + az * az);
  gyroMag = sqrtf(gx * gx + gy * gy + gz * gz);
  return true;
}

static bool mpuInit()
{
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU6050 not found at address 0x68 (check SDA=21, SCL=22, power).");
    return false;
  }

  // Wake up, clock source = PLL with X gyro
  if (!mpuWriteReg(MPU_REG_PWR_MGMT1, 0x01)) {
    Serial.println("MPU6050: failed to wake device.");
    return false;
  }
  delay(100);

  uint8_t who = 0;
  if (!mpuReadReg(MPU_REG_WHO_AM_I, who)) {
    Serial.println("MPU6050: WHO_AM_I read failed.");
    return false;
  }
  Serial.printf("MPU6050 WHO_AM_I = 0x%02X\n", who);
  if (who != 0x68) {
    Serial.println("Note: WHO_AM_I is not 0x68 (clone chip?). Continuing.");
  }

  if (!mpuWriteReg(MPU_REG_ACCEL_CFG, 0x00)) {   // +-2 g
    Serial.println("MPU6050: accel config failed.");
    return false;
  }
  if (!mpuWriteReg(MPU_REG_GYRO_CFG, 0x00)) {    // +-250 deg/s
    Serial.println("MPU6050: gyro config failed.");
    return false;
  }
  delay(50);

  float g = 0.0f, gy = 0.0f;
  if (!readMPU6050(g, gy)) {
    Serial.println("MPU6050: test read failed.");
    return false;
  }
  Serial.printf("MPU6050 test read: %.2f G, %.1f deg/s\n", g, gy);
  return true;
}

// ============================================================================
//                        Wi-Fi / TELEGRAM STATUS (for OLED)
// ============================================================================
static const char *tgShortStatus()
{
  switch (tgState.load()) {
    case TG_IDLE:     return "--";
    case TG_QUEUED:
    case TG_SENDING:  return "SEND";
    case TG_SENT:     return "SENT";
    case TG_FAILED:   return "FAIL";
    case TG_UNKNOWN:  return "UNSURE";
    default:          return "OFF";
  }
}

// ============================================================================
//                              OLED (SH1106 128x64)
// ============================================================================
static const char *fallStateName(uint8_t s);   // defined in the FALL DETECTION section

// One 10 px text row. Inverted (white bar) rows are used for warnings.
static void oledLine(int y, const char *text, bool inverted)
{
  if (inverted) {
    u8g2.setDrawColor(1);
    u8g2.drawBox(0, y - 8, 128, 10);
    u8g2.setDrawColor(0);
    u8g2.drawStr(1, y, text);
    u8g2.setDrawColor(1);
  } else {
    u8g2.setDrawColor(1);
    u8g2.drawStr(0, y, text);
  }
}

// Draws the normal status screen into the RAM buffer (fast, no I2C traffic).
static void oledDrawStatus()
{
  char buf[28];

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tr);

  u8g2.setDrawColor(1);
  u8g2.drawStr(0, 9, "SMART HELMET");
  u8g2.drawHLine(0, 11, 128);

  snprintf(buf, sizeof(buf), "FALL: %s", mpuOk ? fallStateName((uint8_t)fallState) : "MPU FAIL");
  oledLine(22, buf, fallState == STATE_FALL_CONFIRMED);

  if (gpsFixAvailable) {
    snprintf(buf, sizeof(buf), "GPS : FIX %lu SAT", (unsigned long)gpsSatellites);
  } else {
    snprintf(buf, sizeof(buf), "GPS : NO FIX");
  }
  oledLine(32, buf, false);

  snprintf(buf, sizeof(buf), "ALC : %s", alcoholDetected ? "DETECTED!" : "NONE");
  oledLine(42, buf, alcoholDetected);

  snprintf(buf, sizeof(buf), "WIFI:%s TG:%s",
           !tgConfigured ? "OFF" : (WiFi.status() == WL_CONNECTED ? "OK" : "NO"),
           tgShortStatus());
  oledLine(52, buf, false);

  snprintf(buf, sizeof(buf), "MPU:%s SIM:%s", mpuOk ? "OK" : "FAIL", simOk ? "OK" : "FAIL");
  oledLine(62, buf, false);
}

// Draws + sends the status screen immediately (blocking ~25 ms). Use only when
// nothing time-critical is running (setup, or right after an SMS).
static void oledShowStatusNow()
{
  if (!oledOk) return;
  oledDrawStatus();
  u8g2.sendBuffer();
  oledTileRow  = OLED_TILE_ROWS;
  oledLastDraw = millis();
}

// Big alert screen. Blocking; used right before/after the long SMS sequence.
static void oledShowAlert(const char *title, const char *line2, uint32_t holdMs)
{
  if (!oledOk) return;

  u8g2.clearBuffer();
  u8g2.setDrawColor(1);

  u8g2.setFont(u8g2_font_10x20_tr);
  int w = u8g2.getStrWidth(title);
  u8g2.drawStr((128 - w) / 2, 26, title);

  u8g2.setFont(u8g2_font_6x10_tr);
  w = u8g2.getStrWidth(line2);
  u8g2.drawStr((128 - w) / 2, 50, line2);

  u8g2.sendBuffer();

  oledTileRow   = OLED_TILE_ROWS;      // cancel any frame that was being sent
  oledLastDraw  = millis();
  oledHoldUntil = millis() + holdMs;
}

static void oledInit()
{
  Wire.beginTransmission(OLED_I2C_ADDR);
  oledOk = (Wire.endTransmission() == 0);
  if (!oledOk) {
    Serial.println("[FAIL] OLED not found at 0x3C (system continues without display).");
    return;
  }

  u8g2.setI2CAddress(OLED_I2C_ADDR << 1);
  u8g2.begin();
  u8g2.setBusClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(50);                 // keep the same I2C timeout as startI2C()

  oledShowAlert("SMART HELMET", "Starting...", 0);
  Serial.println("[OK] OLED");
}

// Called every loop. The frame is drawn into RAM, then sent ONE tile row
// (128 bytes, ~4 ms) per call, so the I2C bus is never blocked long enough
// to disturb the 100 Hz MPU6050 sampling.
static void updateOled(uint32_t nowMs)
{
  if (!oledOk) return;

  if (oledTileRow < OLED_TILE_ROWS) {              // a frame is being sent
    if ((nowMs - oledLastRow) >= 5) {
      oledLastRow = nowMs;
      u8g2.updateDisplayArea(0, oledTileRow, 16, 1);
      oledTileRow++;
    }
    return;
  }

  if ((int32_t)(nowMs - oledHoldUntil) < 0) return;   // alert screen still showing

  if ((nowMs - oledLastDraw) >= OLED_REFRESH_MS) {
    oledLastDraw = nowMs;
    oledDrawStatus();
    oledTileRow = 0;                               // start sending
  }
}

// ============================================================================
//                              FALL DETECTION
// ============================================================================
static const char *fallStateName(uint8_t s)
{
  switch (s) {
    case STATE_NORMAL:          return "NORMAL";
    case STATE_FREE_FALL:       return "FREE_FALL";
    case STATE_IMPACT_DETECTED: return "IMPACT_DETECTED";
    case STATE_FALL_CONFIRMED:  return "FALL_CONFIRMED";
    default:                    return "UNKNOWN";
  }
}

static bool isStableSample(float g, float gyro)
{
  return (g >= STABLE_G_MIN) && (g <= STABLE_G_MAX) && (gyro < STABLE_GYRO_MAX_DPS);
}

static void resetFallDetector()
{
  fallState         = STATE_NORMAL;
  freeFallStartTime = 0;
  impactTime        = 0;
  stableStartTime   = 0;
  stableRunning     = false;
  peakG             = 0.0f;
  peakGyro          = 0.0f;
}

static void updateFallDetection(float g, float gyro, uint32_t nowMs)
{
  switch (fallState) {

    case STATE_NORMAL:
      if (g < FREE_FALL_THRESHOLD_G) {
        fallState = STATE_FREE_FALL;
        freeFallStartTime = nowMs;
        Serial.printf("[FALL] FREE_FALL detected (%.2f G)\n", g);
      }
      break;

    case STATE_FREE_FALL:
      if (g >= IMPACT_THRESHOLD_G || gyro >= GYRO_IMPACT_THRESHOLD_DPS) {
        fallState     = STATE_IMPACT_DETECTED;
        impactTime    = nowMs;
        stableRunning = false;
        peakG         = g;
        peakGyro      = gyro;
        Serial.printf("[FALL] IMPACT_DETECTED (%.2f G, %.1f deg/s) - confirming...\n", g, gyro);
        captureImpactSpeed(nowMs);
      } else if ((nowMs - freeFallStartTime) > FALL_WINDOW_MS) {
        Serial.println("[FALL] Free-fall timed out (no impact). Back to NORMAL.");
        resetFallDetector();
      }
      break;

    case STATE_IMPACT_DETECTED:
      if (g > peakG)       peakG = g;
      if (gyro > peakGyro) peakGyro = gyro;

      // 1) Wait for the confirmation time (ignores impact ringing)
      if ((nowMs - impactTime) < CONFIRMATION_TIME_MS) break;

      // 2) After that, the device must stay still for STABLE_PERIOD_MS
      if (!isStableSample(g, gyro)) {
        Serial.printf("[FALL] Movement after impact (%.2f G, %.1f deg/s). FALSE EVENT -> NORMAL.\n",
                      g, gyro);
        resetFallDetector();
        break;
      }

      if (!stableRunning) {
        stableRunning   = true;
        stableStartTime = nowMs;
        Serial.println("[FALL] Post-impact stability check started...");
      } else if ((nowMs - stableStartTime) >= STABLE_PERIOD_MS) {
        fallState = STATE_FALL_CONFIRMED;
        Serial.println("[FALL] *** FALL_CONFIRMED ***");
        Serial.printf("[FALL] Peak: %.2f G, %.1f deg/s\n", peakG, peakGyro);
      }
      break;

    case STATE_FALL_CONFIRMED:
    default:
      break;
  }
}

// ============================================================================
//                                  SIM800L
// ============================================================================
static void flushSim()
{
  while (SIM800L.available() > 0) {
    SIM800L.read();
  }
}

static void appendToBuffer(char *buf, size_t bufSize, size_t &idx, char c)
{
  if (idx >= bufSize - 1) {            // buffer full: keep the newest half
    size_t keep = bufSize / 2;
    memmove(buf, buf + idx - keep, keep);
    idx = keep;
  }
  buf[idx++] = c;
  buf[idx] = '\0';
}

static void printModemResponse(const char *buf)
{
  for (const char *p = buf; *p; p++) {
    if (*p != '\r') Serial.write((uint8_t)*p);
  }
  Serial.println();
}

// Reads modem bytes until "expected" is seen, an ERROR arrives (if
// stopOnError) or the timeout expires. GPS is kept alive meanwhile.
static bool readModemUntil(const char *expected, uint32_t timeoutMs,
                           char *buf, size_t bufSize, bool stopOnError)
{
  size_t idx = 0;
  buf[0] = '\0';
  uint32_t start = millis();

  while ((millis() - start) < timeoutMs) {
    feedGPS();
    while (SIM800L.available() > 0) {
      appendToBuffer(buf, bufSize, idx, (char)SIM800L.read());
    }
    if (strstr(buf, expected) != NULL) return true;
    if (stopOnError && strstr(buf, "ERROR") != NULL) return false;
    delay(2);
  }
  return false;
}

// Sends one AT command (terminated with CR), returns true on "OK".
static bool sendATCommandBuf(const char *cmd, uint32_t timeoutMs, char *resp, size_t respSize)
{
  flushSim();
  Serial.print(">> ");
  Serial.println(cmd);

  SIM800L.print(cmd);
  SIM800L.write((uint8_t)'\r');

  bool ok = readModemUntil("OK", timeoutMs, resp, respSize, true);
  printModemResponse(resp);
  return ok;
}

static bool sendATCommand(const char *cmd, uint32_t timeoutMs)
{
  char resp[256];
  return sendATCommandBuf(cmd, timeoutMs, resp, sizeof(resp));
}

// Quiet check: does the module answer "AT" with "OK"?
static bool probeSIM800L(uint8_t tries)
{
  char resp[128];
  for (uint8_t i = 0; i < tries; i++) {
    flushSim();
    SIM800L.print("AT");
    SIM800L.write((uint8_t)'\r');
    if (readModemUntil("OK", 1000, resp, sizeof(resp), false)) return true;
    waitWithGps(300);
  }
  return false;
}

// Tested initialization sequence with printed responses.
static bool initSIM800L()
{
  char resp[256];
  bool atOk   = false;
  bool cmgfOk = false;

  Serial.println("---- SIM800L INITIALIZATION ----");

  for (uint8_t i = 0; i < 5 && !atOk; i++) {
    atOk = sendATCommand("AT", 1000);
    if (!atOk) waitWithGps(500);
  }
  if (!atOk) {
    Serial.println("SIM800L did not answer AT. Check power (4.0 V), GND and TX/RX wiring.");
  }

  sendATCommand("ATE0", 1000);   // echo off (PATCH)

  sendATCommand("AT+CPIN?", 3000);
  sendATCommand("AT+CSQ", 2000);

  if (sendATCommandBuf("AT+CREG?", 2000, resp, sizeof(resp))) {
    if (strstr(resp, ",1") != NULL || strstr(resp, ",5") != NULL) {
      Serial.println("[INFO] Network registered.");
    } else {
      Serial.println("[WARN] Not registered on the network yet.");
    }
  }

  cmgfOk = sendATCommand("AT+CMGF=1", 2000);
  if (!cmgfOk) Serial.println("ERROR: AT+CMGF=1 failed.");

  if (!sendATCommand("AT+CSCS=\"GSM\"", 2000)) {
    Serial.println("ERROR: AT+CSCS=\"GSM\" failed.");
  }

  Serial.println("--------------------------------");
  return (atOk && cmgfOk);
}

// Confirmed working SMS procedure:
//   AT+CMGF=1 -> AT+CSCS="GSM" -> AT+CMGS="number" -> wait '>' ->
//   text -> CTRL+Z -> wait "+CMGS:" and "OK"
static int8_t sendSMS(const char *number, const char *message)
{
  char resp[512];
  char cmgs[48];

  Serial.println("---- SENDING SMS ----");

  // Make sure the module is alive
  if (!probeSIM800L(3)) {
    Serial.println("SIM800L not responding.");
    Serial.println("SMS NOT SENT.");
    return SMS_RESULT_FAILED;
  }

  sendATCommand("ATE0", 1000);   // make sure echo is off (module may have reset) (PATCH)

  if (!sendATCommand("AT+CMGF=1", 2000)) {
    Serial.println("ERROR: AT+CMGF=1 failed.");
    Serial.println("SMS NOT SENT.");
    return SMS_RESULT_FAILED;
  }

  if (!sendATCommand("AT+CSCS=\"GSM\"", 2000)) {
    Serial.println("ERROR: AT+CSCS=\"GSM\" failed (continuing).");
  }

  // Start the message
  flushSim();
  int cl = snprintf(cmgs, sizeof(cmgs), "AT+CMGS=\"%s\"", number);
  if (cl <= 0 || cl >= (int)sizeof(cmgs)) {
    Serial.println("Recipient number too long. SMS NOT SENT.");
    return SMS_RESULT_FAILED;
  }
  Serial.print(">> ");
  Serial.println(cmgs);
  SIM800L.print(cmgs);
  SIM800L.write((uint8_t)'\r');

  if (!readModemUntil(">", SMS_PROMPT_TIMEOUT_MS, resp, sizeof(resp), true)) {
    printModemResponse(resp);
    Serial.println("SMS prompt not received.");
    Serial.println("SMS NOT SENT.");
    SIM800L.write((uint8_t)27);   // ESC - cancel any pending SMS input
    waitWithGps(200);
    flushSim();
    return SMS_RESULT_FAILED;
  }
  Serial.println("SMS prompt '>' received.");

  // Message body, then CTRL+Z
  SIM800L.print(message);
  SIM800L.write((uint8_t)26);
  Serial.println("Message sent to modem, waiting for network confirmation...");

  // Wait up to 60 s for "+CMGS:" followed by "OK", or an error
  size_t idx = 0;
  resp[0] = '\0';
  uint32_t start = millis();
  uint32_t lastDot = start;

  while ((millis() - start) < SMS_FINAL_TIMEOUT_MS) {
    feedGPS();
    while (SIM800L.available() > 0) {
      appendToBuffer(resp, sizeof(resp), idx, (char)SIM800L.read());
    }

    if (strstr(resp, "+CMS ERROR") != NULL) {
      printModemResponse(resp);
      Serial.println("SMS SEND ERROR");
      return SMS_RESULT_FAILED;
    }

    char *cmgsResp = strstr(resp, "+CMGS:");
    if (cmgsResp != NULL && strstr(cmgsResp, "OK") != NULL) {
      printModemResponse(cmgsResp);
      Serial.println("SMS SENT SUCCESSFULLY");
      return SMS_RESULT_SENT;
    }

    if (strstr(resp, "ERROR") != NULL) {
      printModemResponse(resp);
      Serial.println("SMS SEND ERROR");
      return SMS_RESULT_FAILED;
    }

    if (millis() - lastDot >= 2000) {
      lastDot = millis();
      Serial.print(".");
    }
    delay(5);
  }

  Serial.println();
  Serial.println("No final response within 60 s. SMS status UNKNOWN.");
  return SMS_RESULT_UNKNOWN;
}

// ============================================================================
//                         CONFIG CHECK HELPERS
// ============================================================================
static bool cfgIsPlaceholder(const char *s)
{
  return (s == NULL) || (s[0] == '\0') || (strncmp(s, "YOUR_", 5) == 0);
}

static bool cfgHas(const char *s)
{
  return (s != NULL) && (s[0] != '\0');
}

// International number: optional '+', then 6..19 digits.
static bool smsNumberValid(const char *n)
{
  if (n == NULL) return false;
  size_t len = strlen(n);
  if (len < 7 || len > 20) return false;
  size_t i = (n[0] == '+') ? 1 : 0;
  for (; i < len; i++) {
    if (n[i] < '0' || n[i] > '9') return false;
  }
  return true;
}

// ============================================================================
//                      TELEGRAM (Bot API over HTTPS, own task)
// ============================================================================
// The Bot API "sendMessage" call is made directly with WiFiClientSecure so that
//  - the request is POSTed exactly ONCE per attempt (no hidden re-posting),
//  - a definite rejection can be told apart from "no answer" (delivery UNKNOWN,
//    which is never retried -> no duplicate Telegram alerts),
//  - no extra library (ArduinoJson / UniversalTelegramBot) is required.
// All of it runs in telegramTask() on core 0; loop() only queues a message.
// Neither the bot token nor the Wi-Fi password is ever printed.

// ---- message building (called from loop(), before the message is queued) ----
static bool tgAppend(char *out, size_t outSize, size_t &idx, const char *s)
{
  size_t l = strlen(s);
  if (idx + l >= outSize) return false;           // all-or-nothing, never cut mid-field
  memcpy(out + idx, s, l + 1);
  idx += l;
  return true;
}

static bool tgIsMdSpecial(char c)
{
  return (c != '\0') && (strchr("_*[]()~`>#+-=|{}.!\\", c) != NULL);
}

// Appends text; in MarkdownV2 mode every reserved character is escaped.
static bool tgAppendEsc(char *out, size_t outSize, size_t &idx, const char *s, bool md)
{
  if (!md) return tgAppend(out, outSize, idx, s);
  size_t need = 0;
  for (const char *p = s; *p; p++) need += tgIsMdSpecial(*p) ? 2 : 1;
  if (idx + need >= outSize) return false;
  for (const char *p = s; *p; p++) {
    if (tgIsMdSpecial(*p)) out[idx++] = '\\';
    out[idx++] = *p;
  }
  out[idx] = '\0';
  return true;
}

// md = true  -> MarkdownV2 (bold headings, escaped data, clickable link)
// md = false -> plain text with the same layout (fallback only)
static bool buildTelegramMessage(char *out, size_t outSize, bool md, bool alcohol,
                                 bool gpsOk, double lat, double lon, uint32_t staleS,
                                 bool speedOk, float speedKmph)
{
  size_t n = 0;
  bool ok = true;
  const char *B = md ? "*" : "";
  char tmp[220];
  out[0] = '\0';

  ok &= tgAppend(out, outSize, n, "\xF0\x9F\x9A\xA8\xE2\x9A\xA0\xEF\xB8\x8F ");               // 🚨⚠️
  ok &= tgAppend(out, outSize, n, B);
  ok &= tgAppend(out, outSize, n, "EMERGENCY ACCIDENT ALERT");
  ok &= tgAppend(out, outSize, n, B);
  ok &= tgAppend(out, outSize, n, " \xE2\x9A\xA0\xEF\xB8\x8F\xF0\x9F\x9A\xA8\n\n");           // ⚠️🚨

  ok &= tgAppend(out, outSize, n, "\xF0\x9F\x86\x98 ");                                        // 🆘
  ok &= tgAppend(out, outSize, n, B);
  ok &= tgAppend(out, outSize, n, md ? "Accident Confirmed\\!" : "Accident Confirmed!");
  ok &= tgAppend(out, outSize, n, B);
  ok &= tgAppend(out, outSize, n, "\n\n");

  if (cfgHas(VEHICLE_NUMBER)) {
    ok &= tgAppend(out, outSize, n, "\xF0\x9F\x9A\x97 ");                                      // 🚗
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "Vehicle Number:");
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, " ");
    ok &= tgAppendEsc(out, outSize, n, VEHICLE_NUMBER, md);
    ok &= tgAppend(out, outSize, n, "\n\n");
  }
  if (cfgHas(DRIVER_NAME)) {
    ok &= tgAppend(out, outSize, n, "\xF0\x9F\x91\xA4 ");                                      // 👤
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "Driver Name:");
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, " ");
    ok &= tgAppendEsc(out, outSize, n, DRIVER_NAME, md);
    ok &= tgAppend(out, outSize, n, "\n\n");
  }
  if (cfgHas(BLOOD_GROUP)) {
    ok &= tgAppend(out, outSize, n, "\xF0\x9F\xA9\xB8 ");                                      // 🩸
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "Blood Group:");
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, " ");
    ok &= tgAppendEsc(out, outSize, n, BLOOD_GROUP, md);
    ok &= tgAppend(out, outSize, n, "\n\n");
  }
  if (speedOk) {
    snprintf(tmp, sizeof(tmp), "%.0f km/h", speedKmph);
    ok &= tgAppend(out, outSize, n, "\xE2\x9A\xA1 ");                                          // ⚡
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "Speed at Impact:");
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, " ");
    ok &= tgAppendEsc(out, outSize, n, tmp, md);
    ok &= tgAppend(out, outSize, n, "\n\n");
  }
  {
    ok &= tgAppend(out, outSize, n, "\xF0\x9F\x8D\xBA ");                                      // 🍺
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "Alcohol:");
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, " ");
    ok &= tgAppend(out, outSize, n, alcohol ? "Detected" : "Not detected");
    ok &= tgAppend(out, outSize, n, "\n\n");
  }

  if (gpsOk) {
    char url[72];
    snprintf(url, sizeof(url), "https://maps.google.com/?q=%.6f,%.6f", lat, lon);
    ok &= tgAppend(out, outSize, n, "\xF0\x9F\x93\x8D ");                                      // 📍
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "GPS Location:");
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, " ");
    if (md) {
      ok &= tgAppend(out, outSize, n, "[Open in Google Maps](");   // URL has no ')' or '\\' -> no escaping needed
      ok &= tgAppend(out, outSize, n, url);
      ok &= tgAppend(out, outSize, n, ")");
    } else {
      ok &= tgAppend(out, outSize, n, url);
    }
    ok &= tgAppend(out, outSize, n, "\n");
    snprintf(tmp, sizeof(tmp), "%.6f, %.6f", lat, lon);
    ok &= tgAppend(out, outSize, n, "\xF0\x9F\xA7\xAD ");                                      // 🧭
    ok &= tgAppendEsc(out, outSize, n, tmp, md);
    ok &= tgAppend(out, outSize, n, "\n");
    if (staleS > 0) {
      snprintf(tmp, sizeof(tmp), "Last known position, %lu s old", (unsigned long)staleS);
      ok &= tgAppend(out, outSize, n, "\xF0\x9F\x95\x92 ");                                    // 🕒
      ok &= tgAppend(out, outSize, n, md ? "_" : "");
      ok &= tgAppendEsc(out, outSize, n, tmp, md);
      ok &= tgAppend(out, outSize, n, md ? "_" : "");
      ok &= tgAppend(out, outSize, n, "\n");
    }
    ok &= tgAppend(out, outSize, n, "\n");
  } else {
    ok &= tgAppend(out, outSize, n, "\xF0\x9F\x93\x8D ");                                      // 📍
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "Location unavailable");
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "\n\n");
  }

  if (cfgHas(GUARDIAN_CONTACT)) {
    if (cfgHas(GUARDIAN_NAME)) snprintf(tmp, sizeof(tmp), "%s - %s", GUARDIAN_NAME, GUARDIAN_CONTACT);
    else                       snprintf(tmp, sizeof(tmp), "%s", GUARDIAN_CONTACT);
    ok &= tgAppend(out, outSize, n, "\xF0\x9F\x93\x9E ");                                      // 📞
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "Guardian Contact:");
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, " ");
    ok &= tgAppendEsc(out, outSize, n, tmp, md);
    ok &= tgAppend(out, outSize, n, "\n\n");
  }
  if (cfgHas(DRIVER_ADDRESS)) {
    ok &= tgAppend(out, outSize, n, "\xF0\x9F\x8F\xA0 ");                                      // 🏠
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, "Driver Address:");
    ok &= tgAppend(out, outSize, n, B); ok &= tgAppend(out, outSize, n, " ");
    ok &= tgAppendEsc(out, outSize, n, DRIVER_ADDRESS, md);
    ok &= tgAppend(out, outSize, n, "\n");
  }
  return ok;
}

// ---- request building / sending (telegramTask only) ----
static bool tgJsonAppend(size_t &idx, const char *s)
{
  for (; *s; s++) {
    unsigned char c = (unsigned char)*s;
    char esc[8];
    switch (c) {
      case '"':  strcpy(esc, "\\\""); break;
      case '\\': strcpy(esc, "\\\\"); break;
      case '\n': strcpy(esc, "\\n");  break;
      case '\r': strcpy(esc, "\\r");  break;
      case '\t': strcpy(esc, "\\t");  break;
      default:
        if (c < 0x20) snprintf(esc, sizeof(esc), "\\u%04X", (unsigned)c);
        else        { esc[0] = (char)c; esc[1] = '\0'; }
        break;
    }
    if (!tgAppend(tgBody, TG_BODY_MAX, idx, esc)) return false;
  }
  return true;
}

// One HTTPS POST. Returns one of the TGP_* codes.
static uint8_t tgPostOnce(const char *text, bool markdown)
{
  size_t n = 0;
  bool ok = true;
  tgBody[0] = '\0';
  ok &= tgAppend(tgBody, TG_BODY_MAX, n, "{\"chat_id\":\"");
  ok &= tgJsonAppend(n, CHAT_ID);
  ok &= tgAppend(tgBody, TG_BODY_MAX, n, "\",\"text\":\"");
  ok &= tgJsonAppend(n, text);
  ok &= tgAppend(tgBody, TG_BODY_MAX, n, markdown ? "\",\"parse_mode\":\"MarkdownV2\"}" : "\"}");
  if (!ok) {
    Serial.println("[TG] ERROR: request body too large. Not sent.");
    return TGP_REJECTED;
  }

  char hdr[320];
  int hl = snprintf(hdr, sizeof(hdr),
                    "POST /bot%s/sendMessage HTTP/1.1\r\n"
                    "Host: api.telegram.org\r\n"
                    "Content-Type: application/json\r\n"
                    "Content-Length: %u\r\n"
                    "Connection: close\r\n\r\n",
                    BOT_TOKEN, (unsigned)n);
  if (hl <= 0 || hl >= (int)sizeof(hdr)) {
    Serial.println("[TG] ERROR: bot token too long for the request header. Not sent.");
    return TGP_REJECTED;
  }

  WiFiClientSecure client;
  if (TELEGRAM_ROOT_CA_PEM[0] != '\0') client.setCACert(TELEGRAM_ROOT_CA_PEM);
  else                                 client.setInsecure();   // encrypted, server NOT verified

  if (!client.connect("api.telegram.org", 443)) {
    Serial.println("[TG] Could not open the TLS connection to api.telegram.org (nothing sent).");
    return TGP_RETRYABLE;
  }
  // A short/failed write means an incomplete HTTP request: Telegram cannot act on it.
  if (client.write((const uint8_t *)hdr, (size_t)hl) != (size_t)hl ||
      client.write((const uint8_t *)tgBody, n) != n) {
    Serial.println("[TG] Write to Telegram failed before the request completed (nothing sent).");
    client.stop();
    return TGP_RETRYABLE;
  }

  // The request is complete from here on: an unclear outcome = delivery UNKNOWN.
  char resp[1100];
  size_t rl = 0;
  resp[0] = '\0';
  uint32_t start = millis();
  bool done = false;
  while (!done && (millis() - start) < TG_RESPONSE_TIMEOUT_MS) {
    while (client.available() > 0 && rl < sizeof(resp) - 1) {
      int c = client.read();
      if (c < 0) break;
      resp[rl++] = (char)c;
    }
    resp[rl] = '\0';
    if (strstr(resp, "\"ok\":true") != NULL || strstr(resp, "\"ok\":false") != NULL) done = true;
    else if (rl >= sizeof(resp) - 1) done = true;
    else if (!client.connected() && client.available() == 0) done = true;
    if (!done) vTaskDelay(pdMS_TO_TICKS(20));
  }
  client.stop();

  int code = 0;
  if (strncmp(resp, "HTTP/", 5) == 0) {
    const char *sp = strchr(resp, ' ');
    if (sp != NULL) code = atoi(sp + 1);
  }

  if (strstr(resp, "\"ok\":true") != NULL) {
    Serial.printf("[TG] HTTP %d - Telegram alert DELIVERED.\n", code);
    return TGP_SENT;
  }

  char desc[96];
  desc[0] = '\0';
  const char *d = strstr(resp, "\"description\":\"");
  if (d != NULL) {
    d += 15;
    size_t i = 0;
    while (*d != '\0' && *d != '"' && i < sizeof(desc) - 1) desc[i++] = *d++;
    desc[i] = '\0';
  }

  if (code == 0 || code == 200) {
    Serial.println("[TG] No clear answer from Telegram - delivery UNKNOWN (NOT retrying, to avoid a duplicate).");
    return TGP_UNKNOWN;
  }
  Serial.printf("[TG] Telegram rejected the request: HTTP %d %s\n", code, desc);
  if (code == 400 && strstr(desc, "parse entities") != NULL) return TGP_PARSE_ERR;
  if (code == 429 || code >= 500) return TGP_RETRYABLE;
  if (code == 401) Serial.println("[TG] HTTP 401: the BOT_TOKEN is wrong or revoked.");
  if (code == 400 || code == 403) Serial.println("[TG] Check CHAT_ID and that you pressed START in the bot's chat.");
  return TGP_REJECTED;
}

static bool tgWaitWifi(uint32_t timeoutMs)
{
  uint32_t start = millis();
  if (WiFi.status() != WL_CONNECTED) WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    if ((millis() - start) >= timeoutMs) return false;
    vTaskDelay(pdMS_TO_TICKS(250));
  }
  return true;
}

// Certificate date checks need a valid clock. Only used when a root CA is set.
static bool tgEnsureTime()
{
  if (TELEGRAM_ROOT_CA_PEM[0] == '\0') return true;
  if (time(nullptr) > 1700000000) return true;
  configTime(0, 0, "pool.ntp.org", "time.google.com");
  uint32_t start = millis();
  while (time(nullptr) <= 1700000000) {
    if ((millis() - start) > 15000) return false;
    vTaskDelay(pdMS_TO_TICKS(250));
  }
  return true;
}

// Delivers tgMessage once. Retries ONLY after definite failures; an unclear
// outcome is final (TG_UNKNOWN). Returns TG_SENT / TG_FAILED / TG_UNKNOWN.
static uint8_t tgDeliver()
{
  bool useMarkdown = true;
  uint8_t attempt = 0;

  while (attempt < TG_MAX_ATTEMPTS) {
    attempt++;
    Serial.printf("[TG] Delivery attempt %u of %u\n", (unsigned)attempt, (unsigned)TG_MAX_ATTEMPTS);

    if (!tgWaitWifi(TG_WIFI_WAIT_MS)) {
      Serial.println("[TG] Wi-Fi not connected.");
      if (attempt < TG_MAX_ATTEMPTS) vTaskDelay(pdMS_TO_TICKS(TG_RETRY_DELAY_MS));
      continue;
    }
    if (!tgEnsureTime()) {
      Serial.println("[TG] Clock sync failed (needed for certificate check).");
      if (attempt < TG_MAX_ATTEMPTS) vTaskDelay(pdMS_TO_TICKS(TG_RETRY_DELAY_MS));
      continue;
    }

    uint8_t r = tgPostOnce(useMarkdown ? tgMessage : tgPlain, useMarkdown);
    if (r == TGP_SENT)     return TG_SENT;
    if (r == TGP_UNKNOWN)  return TG_UNKNOWN;
    if (r == TGP_REJECTED) return TG_FAILED;
    if (r == TGP_PARSE_ERR) {
      if (!useMarkdown) return TG_FAILED;
      Serial.println("[TG] Markup rejected - re-sending once as plain text (the first one was refused).");
      useMarkdown = false;
      attempt--;                 // this was a definite rejection, not a real attempt
      continue;
    }
    // TGP_RETRYABLE
    if (attempt < TG_MAX_ATTEMPTS) vTaskDelay(pdMS_TO_TICKS(TG_RETRY_DELAY_MS));
  }
  Serial.println("[TG] Telegram alert FAILED (all attempts used).");
  return TG_FAILED;
}

static void telegramTask(void *arg)
{
  (void)arg;
  uint32_t lastKick = millis();
  bool wasUp = false;

  for (;;) {
    if (tgState.load() == TG_QUEUED) {
      tgState.store(TG_SENDING);
      uint8_t result = tgDeliver();
      tgState.store(result);
      continue;
    }

    // Idle: log Wi-Fi changes and re-join the network if it was lost.
    bool up = (WiFi.status() == WL_CONNECTED);
    if (up != wasUp) {
      wasUp = up;
      Serial.println(up ? "[WIFI] Connected." : "[WIFI] Disconnected - will keep trying.");
      lastKick = millis();
    }
    if (!up && (millis() - lastKick) >= TG_WIFI_KICK_MS) {
      lastKick = millis();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

// Non-blocking: only starts the Wi-Fi connection and the Telegram task.
static void telegramInit()
{
  tgConfigured = !cfgIsPlaceholder(WIFI_SSID) && !cfgIsPlaceholder(BOT_TOKEN) &&
                 !cfgIsPlaceholder(CHAT_ID) && (strncmp(WIFI_PASSWORD, "YOUR_", 5) != 0);
  if (!tgConfigured) {
    tgState.store(TG_DISABLED);
    Serial.println("[SKIP] Telegram: Wi-Fi/bot settings are still placeholders (SMS alerts unaffected).");
    return;
  }

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  tgState.store(TG_IDLE);
  BaseType_t created = xTaskCreatePinnedToCore(telegramTask, "telegram", 12288, NULL, 1, NULL, 0);
  if (created != pdPASS) {
    tgConfigured = false;
    tgState.store(TG_DISABLED);
    Serial.println("[FAIL] Telegram task could not be created (SMS alerts unaffected).");
    return;
  }
  Serial.printf("[OK] Telegram task started (Wi-Fi connects in the background). TLS verification: %s\n",
                (TELEGRAM_ROOT_CA_PEM[0] != '\0') ? "ON (custom root CA)" : "OFF (encrypted, server not verified)");
}

// Called once per accident event. Never blocks.
static void queueTelegram(bool alcohol, bool gpsOk, double lat, double lon, uint32_t staleS,
                          bool speedOk, float speedKmph)
{
  if (telegramRequested) return;       // one Telegram alert per accident event
  telegramRequested = true;

  if (!tgConfigured) {
    Serial.println("[TG] Telegram disabled/not configured - skipped.");
    return;
  }
  uint8_t st = tgState.load();
  if (st == TG_QUEUED || st == TG_SENDING) {
    Serial.println("[TG] Previous Telegram alert is still being delivered - this one is NOT queued.");
    return;
  }

  bool full = buildTelegramMessage(tgMessage, TG_MSG_MAX, true,  alcohol, gpsOk, lat, lon, staleS, speedOk, speedKmph);
  buildTelegramMessage(tgPlain, TG_MSG_MAX, false, alcohol, gpsOk, lat, lon, staleS, speedOk, speedKmph);
  if (!full) Serial.println("[TG] WARNING: some alert fields did not fit the message buffer.");

  Serial.println("---- TELEGRAM TEXT (plain view) ----");
  Serial.println(tgPlain);
  Serial.println("------------------------------------");

  tgState.store(TG_QUEUED);            // hand over to the Telegram task
  Serial.println("[TG] Alert queued (sent in the background; SMS continues independently).");
}

// ============================================================================
//                           ACCIDENT SMS PROCEDURE
// ============================================================================
// ---- SMS text: lines are packed into 160-char messages. Critical lines come
// first (location, vehicle, driver, blood group, guardian). Nothing is ever
// cut: if the text does not fit one SMS it continues in a further SMS. ----
static void smsPackLine(const char *line)
{
  size_t len = strlen(line);
  if (len == 0) return;
  if (len > SMS_PART_MAX) {
    smsBuildOverflow = true;
    Serial.println("[SMS] ERROR: one line is longer than 160 characters - NOT sent (shorten the configured text).");
    return;
  }
  if (smsPartCount > 0) {
    char *cur = smsParts[smsPartCount - 1];
    size_t curLen = strlen(cur);
    if (curLen + 1 + len <= SMS_PART_MAX) {
      cur[curLen] = '\n';
      memcpy(cur + curLen + 1, line, len + 1);
      return;
    }
  }
  if (smsPartCount >= SMS_MAX_PARTS) {
    smsBuildOverflow = true;
    Serial.println("[SMS] ERROR: alert text needs more than 4 SMS - a line was dropped (shorten the configured text).");
    return;
  }
  char *p = smsParts[smsPartCount];
  const char *contHdr = "ACCIDENT ALERT (cont.)\n";
  if (smsPartCount > 0 && (strlen(contHdr) + len) <= SMS_PART_MAX) {
    strcpy(p, contHdr);
    strcat(p, line);
  } else {
    memcpy(p, line, len + 1);
  }
  smsPartCount++;
}

static void smsPackField(const char *label, const char *value)
{
  char line[200];
  int n = snprintf(line, sizeof(line), "%s%s", label, value);
  if (n < 0 || n >= (int)sizeof(line)) {
    smsBuildOverflow = true;
    Serial.printf("[SMS] ERROR: '%s' text is too long - field NOT included (shorten it).\n", label);
    return;
  }
  smsPackLine(line);
}

static void buildSmsParts(bool alcohol, bool gpsOk, double lat, double lon, uint32_t staleS,
                          bool speedOk, float speedKmph)
{
  char line[200];
  smsPartCount = 0;
  smsBuildOverflow = false;
  for (uint8_t i = 0; i < SMS_MAX_PARTS; i++) smsParts[i][0] = '\0';

  smsPackLine("ACCIDENT ALERT");

  if (gpsOk) {
    if (staleS > 0) {
      snprintf(line, sizeof(line), "Last known location (%lus ago):", (unsigned long)staleS);
      smsPackLine(line);
    }
    snprintf(line, sizeof(line), "https://maps.google.com/?q=%.6f,%.6f", lat, lon);
    smsPackLine(line);
  } else {
    smsPackLine("GPS location unavailable.");
  }

  if (cfgHas(VEHICLE_NUMBER)) smsPackField("Veh: ", VEHICLE_NUMBER);
  if (cfgHas(DRIVER_NAME))    smsPackField("Driver: ", DRIVER_NAME);
  if (cfgHas(BLOOD_GROUP))    smsPackField("Blood: ", BLOOD_GROUP);
  if (cfgHas(GUARDIAN_CONTACT)) {
    if (cfgHas(GUARDIAN_NAME)) snprintf(line, sizeof(line), "%s %s", GUARDIAN_NAME, GUARDIAN_CONTACT);
    else                       snprintf(line, sizeof(line), "%s", GUARDIAN_CONTACT);
    smsPackField("Guardian: ", line);
  }
  if (speedOk) {
    snprintf(line, sizeof(line), "Speed: %.0f km/h", speedKmph);
    smsPackLine(line);
  }
  smsPackLine(alcohol ? "Alcohol: DETECTED" : "Alcohol: NO");
}

static void resetSmsJobs()
{
  for (uint8_t r = 0; r < SMS_RECIPIENT_COUNT; r++) {
    for (uint8_t p = 0; p < SMS_MAX_PARTS; p++) {
      smsJob[r][p] = smsRecipientValid[r] ? SMS_RESULT_FAILED : SMS_RESULT_SKIPPED;
    }
  }
}

static bool smsRetryNeeded()
{
  for (uint8_t r = 0; r < SMS_RECIPIENT_COUNT; r++) {
    for (uint8_t p = 0; p < smsPartCount; p++) {
      if (smsJob[r][p] == SMS_RESULT_FAILED) return true;
    }
  }
  return false;
}

static void printSmsSummary()
{
  Serial.println("---- SMS SUMMARY ----");
  for (uint8_t r = 0; r < SMS_RECIPIENT_COUNT; r++) {
    if (!smsRecipientValid[r]) {
      Serial.printf("Recipient %u: SKIPPED (number not configured)\n", (unsigned)(r + 1));
      continue;
    }
    uint8_t sent = 0, failed = 0, unknown = 0;
    for (uint8_t p = 0; p < smsPartCount; p++) {
      if (smsJob[r][p] == SMS_RESULT_SENT) sent++;
      else if (smsJob[r][p] == SMS_RESULT_UNKNOWN) unknown++;
      else failed++;
    }
    Serial.printf("Recipient %u: %u/%u SMS sent, %u failed, %u unknown\n",
                  (unsigned)(r + 1), (unsigned)sent, (unsigned)smsPartCount,
                  (unsigned)failed, (unsigned)unknown);
  }
  Serial.println("---------------------");
}

static const char *smsOledStatus()
{
  bool anySent = false, anyFailed = false, anyUnknown = false;
  for (uint8_t r = 0; r < SMS_RECIPIENT_COUNT; r++) {
    for (uint8_t p = 0; p < smsPartCount; p++) {
      int8_t v = smsJob[r][p];
      if (v == SMS_RESULT_SENT) anySent = true;
      else if (v == SMS_RESULT_FAILED) anyFailed = true;
      else if (v == SMS_RESULT_UNKNOWN) anyUnknown = true;
    }
  }
  if (!anyFailed && !anyUnknown) return anySent ? "SMS SENT" : "NO SMS NUMBER";
  if (anySent) return "SMS PARTIAL";
  return anyUnknown ? "SMS UNSURE" : "SMS NOT SENT";
}

// Up to SMS_MAX_ATTEMPTS tries for ONE (recipient, part); never retries UNKNOWN.
static int8_t sendSmsJob(uint8_t r, uint8_t p)
{
  int8_t result = SMS_RESULT_FAILED;
  for (uint8_t attempt = 1; attempt <= SMS_MAX_ATTEMPTS; attempt++) {
    Serial.printf("SMS to recipient %u, part %u/%u, attempt %u of %u\n",
                  (unsigned)(r + 1), (unsigned)(p + 1), (unsigned)smsPartCount,
                  (unsigned)attempt, (unsigned)SMS_MAX_ATTEMPTS);

    result = sendSMS(smsNumbers[r], smsParts[p]);

    if (result == SMS_RESULT_SENT) break;
    if (result == SMS_RESULT_UNKNOWN) {
      Serial.println("Not retrying to avoid duplicate SMS messages.");
      break;
    }
    if (attempt < SMS_MAX_ATTEMPTS) {
      Serial.println("Retrying in 5 s...");
      waitWithGps(SMS_RETRY_DELAY_MS);
    }
  }
  return result;
}

static void handleAccident()
{
  Serial.println();
  Serial.println("==========================================");
  Serial.println("ACCIDENT CONFIRMED - EMERGENCY PROCEDURE");
  Serial.println("==========================================");

  // Duplicate protection
  if (smsSent && (millis() - lastSmsSentTime) < SMS_COOLDOWN_MS) {
    Serial.println("SMS cooldown active. SMS suppressed.");
    return;
  }

  // ---- Once per accident event: freeze alcohol / GPS / speed and build both alerts ----
  if (!eventSnapshotBuilt) {
    // 1) Capture alcohol status at the moment of the accident
    bool alcoholAtFall = alcoholDetected;
    Serial.printf("Alcohol status captured: %s\n", alcoholAtFall ? "DETECTED" : "NOT DETECTED");

    // 2) GPS: use stored position if recent, otherwise wait up to 10 s,
    //    otherwise fall back to the last known position
    gpsStaleAgeS = 0;
    feedGPS();
    bool gpsOk = gpsPositionRecent();
    if (gpsOk) {
      Serial.printf("Using stored GPS position (age %lu ms).\n",
                    (unsigned long)(millis() - lastGPSFixTime));
    } else {
      Serial.println("No recent GPS fix. Waiting up to 10 s for GPS...");
      gpsOk = waitForGpsFix(GPS_WAIT_MAX_MS);
      if (gpsOk) {
        Serial.println("GPS fix obtained.");
      } else if (lastGPSFixTime != 0) {
        gpsOk = true;
        gpsStaleAgeS = (millis() - lastGPSFixTime) / 1000UL;
        if (gpsStaleAgeS == 0) gpsStaleAgeS = 1;
        Serial.printf("Using LAST KNOWN position (%lu s old).\n", (unsigned long)gpsStaleAgeS);
      } else {
        Serial.println("GPS never had a fix. Sending alerts without location.");
      }
    }

    double lat = lastLatitude;
    double lon = lastLongitude;

    // 3) Telegram first: it only queues a message for the background task,
    //    so it cannot delay or block the SMS attempts below.
    queueTelegram(alcoholAtFall, gpsOk, lat, lon, gpsStaleAgeS, impactSpeedValid, impactSpeedKmph);

    // 4) Build the SMS text once (retries re-send exactly the same text)
    buildSmsParts(alcoholAtFall, gpsOk, lat, lon, gpsStaleAgeS, impactSpeedValid, impactSpeedKmph);

    for (uint8_t r = 0; r < SMS_RECIPIENT_COUNT; r++) {
      smsRecipientValid[r] = smsNumberValid(smsNumbers[r]);
    }
    resetSmsJobs();
    eventSnapshotBuilt = true;

    Serial.println("---- SMS TEXT ----");
    for (uint8_t p = 0; p < smsPartCount; p++) {
      Serial.printf("[part %u/%u, %u chars]\n%s\n", (unsigned)(p + 1), (unsigned)smsPartCount,
                    (unsigned)strlen(smsParts[p]), smsParts[p]);
    }
    Serial.println("------------------");
    if (smsPartCount > 1) {
      Serial.printf("NOTE: alert text is split into %u SMS per recipient (160-char limit, nothing is cut).\n",
                    (unsigned)smsPartCount);
    }
  }

  // 5) Send every (recipient, part) that has not been delivered yet. Each one is
  //    independent: a failure never stops the next recipient.
  bool firstJob = true;
  for (uint8_t r = 0; r < SMS_RECIPIENT_COUNT; r++) {
    if (!smsRecipientValid[r]) {
      Serial.printf("SMS recipient %u is not configured - skipped.\n", (unsigned)(r + 1));
      continue;
    }
    for (uint8_t p = 0; p < smsPartCount; p++) {
      if (smsJob[r][p] != SMS_RESULT_FAILED) continue;     // already SENT / UNKNOWN / SKIPPED

      if (!firstJob) waitWithGps(1000);                    // short gap between messages
      firstJob = false;

      int8_t result = sendSmsJob(r, p);
      smsJob[r][p] = result;
      if (result == SMS_RESULT_SENT) {
        smsSent = true;
        lastSmsSentTime = millis();
      } else if (result == SMS_RESULT_UNKNOWN) {
        smsUnknown = true;
        SIM800L.write((uint8_t)27);        // ESC: make sure the modem leaves any pending SMS input
        waitWithGps(500);
        flushSim();
      }
    }
  }

  printSmsSummary();
  if (smsRetryNeeded()) {
    Serial.println("Some SMS were NOT confirmed as sent.");
  }
  Serial.printf("Cooldown started (%lu s). System stays in FALL_CONFIRMED.\n",
                (unsigned long)(SMS_COOLDOWN_MS / 1000UL));
  Serial.println("==========================================");
  Serial.println();
}

// Runs once per confirmed fall; re-arms the detector after the cooldown.
// If an SMS definitely failed it is re-sent after the cooldown (only the failed
// ones, at most SMS_MAX_RETRY_ROUNDS times). Telegram is never re-queued.
static void serviceConfirmedFall()
{
  if (fallState != STATE_FALL_CONFIRMED) return;

  if (!accidentHandled) {
    accidentHandled = true;
    startBeep();   // 2 s beep when the fall is confirmed
    oledShowAlert("ACCIDENT!", "Sending alerts...", 0);
    handleAccident();
    oledShowAlert("ACCIDENT!", smsOledStatus(), 5000);
    accidentHandledTime = millis();
    return;
  }

  if ((millis() - accidentHandledTime) >= SMS_COOLDOWN_MS) {
    if (smsRetryNeeded() && smsRetryRounds < SMS_MAX_RETRY_ROUNDS) {
      smsRetryRounds++;
      Serial.printf("[SYSTEM] Some SMS were not sent. Retry round %u of %u (only failed ones)...\n",
                    (unsigned)smsRetryRounds, (unsigned)SMS_MAX_RETRY_ROUNDS);
      startBeep();
      oledShowAlert("ACCIDENT!", "Sending alerts...", 0);
      handleAccident();
      oledShowAlert("ACCIDENT!", smsOledStatus(), 5000);
      accidentHandledTime = millis();
      return;
    }
    if (smsRetryNeeded()) {
      Serial.println("[SYSTEM] SMS retry limit reached - giving up on the unsent messages.");
    }

    Serial.println("[SYSTEM] Cooldown finished. Fall detection re-armed.");
    accidentHandled    = false;
    smsSent            = false;
    smsUnknown         = false;
    eventSnapshotBuilt = false;
    telegramRequested  = false;
    smsRetryRounds     = 0;
    smsPartCount       = 0;
    resetSmsJobs();
    resetFallDetector();
  }
}

// ============================================================================
//                                 DIAGNOSTICS
// ============================================================================
static void printDiagnostics()
{
  Serial.printf("[DIAG] State: %s | Accel: %.2f G | Gyro: %.1f deg/s | MPU: %s | SIM: %s | "
                "GPS chars: %lu | Heap: %lu | Up: %lu s\n",
                fallStateName((uint8_t)fallState),
                latestG, latestGyro,
                mpuOk ? "OK" : "FAIL",
                simOk ? "OK" : "FAIL",
                (unsigned long)gps.charsProcessed(),
                (unsigned long)ESP.getFreeHeap(),
                (unsigned long)(millis() / 1000UL));
}

// ============================================================================
//                                   SETUP
// ============================================================================
void setup()
{
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("==========================================");
  Serial.println("ESP32 ACCIDENT DETECTION SYSTEM");
  Serial.println("==========================================");
  Serial.println("MPU6050 + NEO-6M + MQ-3 + SIM800L + Telegram");
  Serial.println();

  // ---- MPU6050 ----
  startI2C(false);
  mpuOk = mpuInit();
  if (mpuOk) {
    Serial.println("[OK] MPU6050");
  } else {
    Serial.println("[FAIL] MPU6050 (will keep retrying)");
  }

  // ---- OLED (shares the I2C bus already started for the MPU6050) ----
  oledInit();

  // ---- MQ-3 (GPIO 35 is input-only: plain INPUT, no internal pull-up) ----
  pinMode(MQ3_PIN, INPUT);
  alcoholRaw        = false;   // PATCH: ignored during warm-up, see updateAlcohol()
  alcoholDetected   = false;
  alcoholChangeTime = millis();
  Serial.println("[OK] MQ-3");

  // ---- Buzzer (silent at start) ----
  pinMode(BUZZER_PIN, OUTPUT);
  buzzerWrite(false);
  Serial.println("[OK] BUZZER");

  // ---- GPS (UART2) ----
  GPS.setRxBufferSize(1024);
  GPS.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("[OK] GPS");

  // ---- SIM800L (UART1) ----
  SIM800L.setRxBufferSize(1024);
  SIM800L.begin(SIM_BAUD, SERIAL_8N1, SIM_RX_PIN, SIM_TX_PIN);
  delay(500);
  bool simAnswers = probeSIM800L(5);
  if (simAnswers) {
    Serial.println("[OK] SIM800L");
  } else {
    Serial.println("[FAIL] SIM800L (no answer to AT)");
  }
  Serial.println();

  simOk = initSIM800L();
  Serial.println();

  // ---- Alert channel configuration (no secrets are printed) ----
  for (uint8_t r = 0; r < SMS_RECIPIENT_COUNT; r++) {
    smsRecipientValid[r] = smsNumberValid(smsNumbers[r]);
    Serial.printf("[%s] SMS recipient %u %s\n", smsRecipientValid[r] ? "OK" : "SKIP",
                  (unsigned)(r + 1), smsRecipientValid[r] ? "configured" : "NOT configured (will be skipped)");
  }
  resetSmsJobs();
  if (!cfgHas(VEHICLE_NUMBER) || !cfgHas(DRIVER_NAME) || !cfgHas(BLOOD_GROUP) || !cfgHas(GUARDIAN_CONTACT)) {
    Serial.println("[WARN] Driver/vehicle/guardian details are empty in USER CONFIGURATION - alerts will omit them.");
  }

  // ---- Wi-Fi + Telegram (starts in the background, never blocks) ----
  telegramInit();
  Serial.println();

  resetFallDetector();
  armTime = millis() + MPU_STARTUP_IGNORE_MS;

  Serial.println("SYSTEM READY");
  oledShowStatusNow();
  Serial.println();
}

// ============================================================================
//                                    LOOP
// ============================================================================
void loop()
{
  // 1) GPS is decoded continuously
  feedGPS();

  uint32_t now = millis();

  updateBuzzer();
  updateGpsStatus();
  updateAlcohol(now);

  // 2) MPU6050 sampling + fall state machine
  if (mpuOk) {
    if ((now - lastMpuSample) >= MPU_SAMPLE_INTERVAL_MS) {
      lastMpuSample = now;

      float g = 0.0f, gyro = 0.0f;
      if (readMPU6050(g, gyro)) {
        mpuFailCount = 0;
        latestG = g;
        latestGyro = gyro;
        if ((int32_t)(now - armTime) >= 0) {
          updateFallDetection(g, gyro, now);
        }
      } else {
        if (mpuFailCount < 255) mpuFailCount++;
        if (fallState != STATE_FALL_CONFIRMED) resetFallDetector();
        if (mpuFailCount >= 50) {
          mpuOk = false;
          lastMpuRetry = now;
          Serial.println("[ERROR] MPU6050 communication lost. Retrying every 5 s.");
        }
      }
    }
  } else if ((now - lastMpuRetry) >= 5000) {
    lastMpuRetry = now;
    startI2C(true);
    if (mpuInit()) {
      mpuOk = true;
      mpuFailCount = 0;
      armTime = millis() + MPU_STARTUP_IGNORE_MS;
      Serial.println("[OK] MPU6050 recovered.");
    }
  }

  // 3) Accident handling / cooldown / re-arm
  serviceConfirmedFall();

  updateOled(millis());

  // 4) Periodic prints (never every loop)
  now = millis();
  if ((now - lastGpsPrint) >= GPS_PRINT_INTERVAL_MS) {
    lastGpsPrint = now;
    printGpsStatus();
  }
  if ((now - lastMq3Print) >= MQ3_PRINT_INTERVAL_MS) {
    lastMq3Print = now;
    Serial.printf("MQ-3: %s\n", alcoholDetected ? "ALCOHOL DETECTED" : "NO ALCOHOL");
  }
  if ((now - lastDiagPrint) >= DIAG_PRINT_INTERVAL_MS) {
    lastDiagPrint = now;
    printDiagnostics();
  }

  delay(1);   // yield to the RTOS / watchdog
}
