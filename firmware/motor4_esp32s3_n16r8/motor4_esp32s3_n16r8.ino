// ============================================================================
//  PROJECT        : Predictive Motor Vibration Monitor & Wi-Fi Event Logger
//  FIRMWARE       : v4.2-NTC (7-Col TCP CSV + NTC Temp OLED/Serial + Stop Cmd)
//  BOARD          : ESP32-S3-N16R8 (OPI PSRAM, 240MHz, RGB LED GPIO48)
//  MODEL          : Edge Impulse Library (<MOTOR4_inferencing.h>) @ 200Hz (5-class: 0g..20g)
//  SENSOR         : BMI160 on SPI (SCK=4, MOSI=7, MISO=12, CS=10, 400kHz, OSR4, +-8g / +-250dps)
//  TEMP SENSOR    : NTC 10k Voltage Divider on ADC1 GPIO8 (NTC -> 3.3V, 10k -> GND, 100nF cap)
//  DISPLAY        : 1.3" SH1106 128x64 OLED on Wire (SDA=5, SCL=6, Addr=0x3C)
//  LOGGER         : 7-Col TCP Stream to PC Receiver + NVS Persistence
//  SERIAL CMDS    : B=LockBase | Z=ClearBase | R=StartRec | S=StopRec | IP / IP <a.b.c.d>=Target | V=Version
//  NOTE           : Send commands with Newline (\n) or Both NL & CR at 115200 baud
// ============================================================================

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <U8g2lib.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <MOTOR4_inferencing.h>

// =============================================================
//  1. پیکربندی سخت‌افزار، شبکه و پارامترهای پایش پیش‌بینانه
// =============================================================
namespace Config {
  constexpr const char* FW_NAME    = "MOTOR41_BM160_TEMP";
  constexpr const char* FW_VERSION = "v4.2-NTC";

  constexpr int      BMI_SCK        = 4;
  constexpr int      BMI_MOSI       = 7;
  constexpr int      BMI_MISO       = 12;
  constexpr int      BMI_CS         = 10;
  constexpr uint32_t BMI_SPI_HZ     = 400000UL;
  constexpr uint16_t SAMPLE_HZ      = 200;
  constexpr uint32_t SAMPLE_US      = 1000000UL / SAMPLE_HZ; // 5000 us

  constexpr float    ACC_SCALE_G    = 1.0f / 4096.0f; // +-8g
  constexpr float    GYRO_SCALE_DPS = 1.0f / 131.2f;  // +-250 dps

  // سنسور دمای NTC 10k روی GPIO 8 (NTC به 3.3V و مقاومت 10k به GND)
  constexpr int      NTC_PIN                = 8;
  constexpr float    NTC_R_FIXED            = 10000.0f;
  constexpr float    NTC_R0                 = 10000.0f;
  constexpr float    NTC_T0                 = 298.15f;
  constexpr float    NTC_BETA               = 3950.0f;
  constexpr bool     NTC_TO_GND             = false;
  constexpr float    NTC_OFFSET_C           = 0.0f;
  constexpr float    NTC_EMA_ALPHA          = 0.25f;
  constexpr uint32_t NTC_SAMPLE_INTERVAL_MS = 50;
  constexpr uint32_t NTC_REPORT_INTERVAL_MS = 1000;

  // فیلتر ضدپرش / حذف گلیچ SPI پیش از ورود به بافر مدل و دیتالاگر
  constexpr float    MAX_ACC_ABS_G     = 4.0f;
  constexpr float    MAX_GYRO_ABS_DPS  = 245.0f;
  constexpr float    MAX_STEP_ACC_G    = 0.45f;
  constexpr float    MAX_STEP_GYRO_DPS = 18.0f;

  // پنجره فیلتر میانه روی خروجی خام هر پنجره مدل
  constexpr int      MEDIAN_WINDOW_SIZE = 5;

  constexpr int      OLED_SDA       = 5;
  constexpr int      OLED_SCL       = 6;
  constexpr uint8_t  OLED_ADDR      = 0x3C;
  constexpr uint32_t OLED_PERIOD_MS = 200; // ~5 FPS

  constexpr uint8_t  RGB_LED_PIN    = 48;

  constexpr const char* WIFI_SSID   = "Your user";
  constexpr const char* WIFI_PASS   = "your password";
  constexpr const char* PC_IP       = "your IP";
  constexpr uint16_t    PC_PORT     = Port number;

  constexpr uint32_t PRE_SEC_PSRAM  = 45;
  constexpr uint32_t PRE_SEC_SRAM   = 10;
  constexpr float    ACT_HI_FACTOR  = 1.5f;
  constexpr float    ACT_LO_FACTOR  = 0.5f;
  constexpr uint32_t HOLD_MS        = 2000;
  constexpr uint32_t TAIL_SEC       = 150;
  constexpr uint32_t COOL_SEC       = 180;
  constexpr uint32_t MAN_SEC        = 180;
  constexpr uint32_t EVAL_MS        = 250;
  constexpr uint8_t  BASE_WIN_LEN   = 80; // 80 * 250ms = 20s

  // آستانه‌های هیسترزیس برای خروج مطمئن‌تر حتی وقتی موتور از قبل روشن است
  constexpr float    STANDBY_ENTER_G = 0.012f;
  constexpr float    STANDBY_EXIT_G  = 0.018f;

  constexpr uint32_t STARTUP_MS     = 3000;
  constexpr float    EMA_ALPHA      = 0.25f;
  constexpr float    TREND_ALPHA    = 0.25f;
  constexpr float    IDLE_DECAY     = 0.25f;
  constexpr float    TREND_DEADBAND = 0.25f;
  constexpr float    MAX_GRAMS      = 30.0f;
}

constexpr size_t WINDOW_SAMPLES    = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
constexpr size_t MODEL_AXES_COUNT  = EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME;
constexpr size_t LOGGER_AXES_COUNT = 6; // ax, ay, az, gx, gy, gz
constexpr size_t STEP_SAMPLES      = (EI_CLASSIFIER_SLICE_SIZE > 0) ? EI_CLASSIFIER_SLICE_SIZE : (WINDOW_SAMPLES / 4);

static_assert(MODEL_AXES_COUNT == 6,
              "Model must be configured with all 6 axes (ax, ay, az, gx, gy, gz)");

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
SPIClass bmiSpi(FSPI);
Preferences prefs;
WiFiClient netClient;
portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;

// =============================================================
//  2. ساختارهای وضعیت و پیش‌بینی
// =============================================================
enum class ForecastStage : uint8_t {
  OPTIMAL = 0,
  EARLY_WEAR,
  DEGRADING,
  CRITICAL
};

enum class TrendDirection : int8_t {
  TREND_FALLING = -1,
  TREND_STEADY  = 0,
  TREND_RISING  = 1
};

struct ImuDiagnostics {
  uint32_t spiErrors    = 0;
  uint32_t rangeErrors  = 0;
  uint32_t chipIdFails  = 0;
  uint8_t  chipIdBoot   = 0x00;
};

struct WindowAxisStats {
  float mean[6]       = {0.0f};
  float peakToPeak[6] = {0.0f};
  float lastSample[6] = {0.0f};
  float maxAccelPp    = 0.0f;
  float maxGyroPp     = 0.0f;
  float combinedRms   = 0.0f;
};

struct PredictiveState {
  volatile bool           ready           = false;
  volatile bool           idle            = false;
  volatile bool           warmingUp       = false;
  volatile bool           oledReady       = false;
  volatile float          estGrams        = 0.0f;
  volatile float          prevGrams       = 0.0f;
  volatile float          slopeGramsPs    = 0.0f;
  volatile float          healthPct       = 100.0f;
  volatile float          topConf         = 0.0f;
  volatile float          rmsActivity     = 0.0f;
  volatile float          tempC           = NAN;
  volatile ForecastStage  stage           = ForecastStage::OPTIMAL;
  volatile TrendDirection trend           = TrendDirection::TREND_STEADY;
  char                    topClass[16]    = "0g";
  char                    forecastHint[24]= "STABLE";
};

struct LoggerState {
  float*      ringBuf      = nullptr;
  uint32_t    ringCapacity = 0;
  const char* ringStorage  = "NONE";
  volatile uint32_t writePos = 0;

  char        pcIp[16]     = "10.252.47.76";
  bool        hasBaseline  = false;
  float       baselineRms  = 0.0f;

  bool        recording    = false;
  bool        manualMode   = false;
  char        trigTag[8]   = "-";
  int         partCounter  = 0;
  uint32_t    recStartMs   = 0;
  uint32_t    readPos      = 0;
  uint32_t    sentSamples  = 0;
  uint32_t    lostSamples  = 0;
  uint32_t    lastStopMs   = 0;
  uint32_t    calmAccumMs  = 0;
  uint32_t    highSinceMs  = 0;
  uint32_t    lowSinceMs   = 0;
};

static ImuDiagnostics  imuDiag;
static PredictiveState predState;
static LoggerState     logger;

// وضعیت خواندن غیرمسدودکننده سنسور دمای NTC روی GPIO 8
static uint32_t        lastNtcSampleMs = 0;
static uint32_t        lastNtcReportMs = 0;
static uint32_t        ntcMvSum        = 0;
static uint16_t        ntcMvCount      = 0;
static float           ntcFilteredC    = NAN;
static volatile float  latestTempC     = -999.0f;

// وضعیت فیلتر ضدپرش پیش از ورود به بافرها
static bool  hasPrevFilterSample = false;
static float prevFiltered6[6]    = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};

// بافرهای ۶ محوره برای استنتاج روی هسته 1
static float    modelRing[WINDOW_SAMPLES * MODEL_AXES_COUNT];
static float    modelFrame[WINDOW_SAMPLES * MODEL_AXES_COUNT];
static uint32_t totalModelSamples = 0;
static uint32_t inferenceWindowId = 0;

// بافر فیلتر میانه برای weightedGrams
static float    rawGHistory[Config::MEDIAN_WINDOW_SIZE] = {0.0f};
static int      rawGHistoryCount = 0;
static int      rawGHistoryIdx   = 0;

// متغیرهای فیلتر زمانی و روند پیش‌بینی
static float    smoothedGrams     = 0.0f;
static float    smoothedSlope     = 0.0f;
static uint32_t lastPredMs        = 0;
static uint32_t activeRunStartMs  = 0;
static bool     inStandby         = true;
static bool     filterInitialized = false;

// تاریخچه خط پایه
static float    baseRmsHistory[Config::BASE_WIN_LEN];
static bool     baseRunHistory[Config::BASE_WIN_LEN];
static uint8_t  baseHistoryIdx    = 0;

// =============================================================
//  2.5 خواندن غیرمسدودکننده دمای NTC 10k روی GPIO 8
// =============================================================
static float computeNtcTempC(float v_mv) {
  if (v_mv <= 5.0f || v_mv >= 3295.0f) {
    return -999.0f;
  }

  const float r_ntc = Config::NTC_TO_GND
      ? (Config::NTC_R_FIXED * (v_mv / (3300.0f - v_mv)))
      : (Config::NTC_R_FIXED * ((3300.0f - v_mv) / v_mv));

  const float inv_T = (1.0f / Config::NTC_T0) + (1.0f / Config::NTC_BETA) * logf(r_ntc / Config::NTC_R0);
  return ((1.0f / inv_T) - 273.15f) + Config::NTC_OFFSET_C;
}

static void initMotorTempSensor() {
  const uint32_t initMv = analogReadMilliVolts(Config::NTC_PIN);
  const float initTemp = computeNtcTempC(static_cast<float>(initMv));
  if (initTemp > -900.0f) {
    ntcFilteredC = initTemp;
    latestTempC = initTemp;
  } else {
    latestTempC = initTemp;
  }
  predState.tempC = latestTempC;
  lastNtcSampleMs = millis();
  lastNtcReportMs = millis();
}

static void updateMotorTempNonBlocking() {
  const uint32_t nowMs = millis();

  if ((nowMs - lastNtcSampleMs) >= Config::NTC_SAMPLE_INTERVAL_MS || ntcMvCount == 0) {
    lastNtcSampleMs = nowMs;
    ntcMvSum += analogReadMilliVolts(Config::NTC_PIN);
    ntcMvCount++;
  }

  if ((nowMs - lastNtcReportMs) >= Config::NTC_REPORT_INTERVAL_MS && ntcMvCount > 0) {
    lastNtcReportMs = nowMs;
    const float avgMv = static_cast<float>(ntcMvSum) / static_cast<float>(ntcMvCount);
    ntcMvSum = 0;
    ntcMvCount = 0;

    const float rawTemp = computeNtcTempC(avgMv);
    if (rawTemp <= -900.0f) {
      latestTempC = rawTemp;
      predState.tempC = rawTemp;
      return;
    }

    if (isnan(ntcFilteredC)) {
      ntcFilteredC = rawTemp;
    } else {
      ntcFilteredC = Config::NTC_EMA_ALPHA * rawTemp + (1.0f - Config::NTC_EMA_ALPHA) * ntcFilteredC;
    }
    latestTempC = ntcFilteredC;
    predState.tempC = ntcFilteredC;
  }
}

static void printFirmwareBanner() {
  Serial.println("=================================================================");
  Serial.printf("[FW] %s | Version: %s | Build: %s %s\n",
                Config::FW_NAME, Config::FW_VERSION, __DATE__, __TIME__);
  Serial.printf("[HW] BMI160 @ %uHz | NTC GPIO%d (T=%.2fC) | Target=%s:%u\n",
                Config::SAMPLE_HZ, Config::NTC_PIN, latestTempC, logger.pcIp, Config::PC_PORT);
  Serial.println("[CMD] B=LockBase | Z=ClearBase | R=StartRec | S=StopRec | IP | V=Version");
  Serial.println("=================================================================");
}

// =============================================================
//  3. خواندن، فیلتر ضدپرش و اعتبارسنجی BMI160 روی SPI
// =============================================================
static constexpr uint8_t BMI_REG_CHIP_ID     = 0x00;
static constexpr uint8_t BMI_REG_ERR         = 0x02;
static constexpr uint8_t BMI_REG_DATA_GYRO_X = 0x0C;
static constexpr uint8_t BMI_REG_ACC_CONF    = 0x40;
static constexpr uint8_t BMI_REG_ACC_RANGE   = 0x41;
static constexpr uint8_t BMI_REG_GYR_CONF    = 0x42;
static constexpr uint8_t BMI_REG_GYR_RANGE   = 0x43;
static constexpr uint8_t BMI_REG_CMD         = 0x7E;

static void bmiWriteReg(uint8_t reg, uint8_t val) {
  bmiSpi.beginTransaction(SPISettings(Config::BMI_SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(Config::BMI_CS, LOW);
  bmiSpi.transfer(reg & 0x7F);
  bmiSpi.transfer(val);
  digitalWrite(Config::BMI_CS, HIGH);
  bmiSpi.endTransaction();
}

static uint8_t bmiReadReg(uint8_t reg) {
  bmiSpi.beginTransaction(SPISettings(Config::BMI_SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(Config::BMI_CS, LOW);
  bmiSpi.transfer(reg | 0x80);
  const uint8_t val = bmiSpi.transfer(0x00);
  digitalWrite(Config::BMI_CS, HIGH);
  bmiSpi.endTransaction();
  return val;
}

static void bmiReadBurst(uint8_t startReg, uint8_t* buf, size_t len) {
  bmiSpi.beginTransaction(SPISettings(Config::BMI_SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWrite(Config::BMI_CS, LOW);
  bmiSpi.transfer(startReg | 0x80);
  for (size_t i = 0; i < len; i++) {
    buf[i] = bmiSpi.transfer(0x00);
  }
  digitalWrite(Config::BMI_CS, HIGH);
  bmiSpi.endTransaction();
}

static uint8_t readImuRawBurst(float out6[6]) {
  uint8_t raw[12];
  bmiReadBurst(BMI_REG_DATA_GYRO_X, raw, sizeof(raw));

  const int16_t rawGx = static_cast<int16_t>((static_cast<uint16_t>(raw[1])  << 8) | raw[0]);
  const int16_t rawGy = static_cast<int16_t>((static_cast<uint16_t>(raw[3])  << 8) | raw[2]);
  const int16_t rawGz = static_cast<int16_t>((static_cast<uint16_t>(raw[5])  << 8) | raw[4]);
  const int16_t rawAx = static_cast<int16_t>((static_cast<uint16_t>(raw[7])  << 8) | raw[6]);
  const int16_t rawAy = static_cast<int16_t>((static_cast<uint16_t>(raw[9])  << 8) | raw[8]);
  const int16_t rawAz = static_cast<int16_t>((static_cast<uint16_t>(raw[11]) << 8) | raw[10]);

  out6[0] = rawAx * Config::ACC_SCALE_G;
  out6[1] = rawAy * Config::ACC_SCALE_G;
  out6[2] = rawAz * Config::ACC_SCALE_G;
  out6[3] = rawGx * Config::GYRO_SCALE_DPS;
  out6[4] = rawGy * Config::GYRO_SCALE_DPS;
  out6[5] = rawGz * Config::GYRO_SCALE_DPS;

  for (int i = 0; i < 3; i++) {
    if (!isfinite(out6[i]) || fabsf(out6[i]) > 8.2f) return 2;
  }
  for (int i = 3; i < 6; i++) {
    if (!isfinite(out6[i]) || fabsf(out6[i]) > 260.0f) return 2;
  }

  bool allZero = true;
  for (int i = 0; i < 6; i++) {
    if (out6[i] != 0.0f) {
      allZero = false;
      break;
    }
  }
  if (allZero) return 2;

  return 0;
}

static bool setupImuSensor() {
  pinMode(Config::BMI_CS, OUTPUT);
  digitalWrite(Config::BMI_CS, HIGH);

  bmiSpi.begin(Config::BMI_SCK, Config::BMI_MISO, Config::BMI_MOSI, Config::BMI_CS);
  delay(20);

  bmiWriteReg(BMI_REG_CMD, 0xB6);
  delay(80);
  (void)bmiReadReg(BMI_REG_CHIP_ID);
  delay(15);

  imuDiag.chipIdBoot = bmiReadReg(BMI_REG_CHIP_ID);
  if (imuDiag.chipIdBoot == 0x00 || imuDiag.chipIdBoot == 0xFF) {
    imuDiag.chipIdFails++;
    return false;
  }

  bmiWriteReg(BMI_REG_CMD, 0x15); // Gyro normal mode
  delay(90);
  bmiWriteReg(BMI_REG_CMD, 0x11); // Accel normal mode
  delay(80);

  bmiWriteReg(BMI_REG_ACC_CONF, 0x09);
  delay(5);
  bmiWriteReg(BMI_REG_ACC_RANGE, 0x08);
  delay(5);
  bmiWriteReg(BMI_REG_GYR_CONF, 0x09);
  delay(5);
  bmiWriteReg(BMI_REG_GYR_RANGE, 0x03);
  delay(80);

  float warmupSample[6];
  for (int i = 0; i < 20; i++) {
    (void)readImuRawBurst(warmupSample);
    delay(5);
  }

  const uint8_t errReg = bmiReadReg(BMI_REG_ERR);
  Serial.printf("[IMU] BMI160 Ready | ChipID=0x%02X | ERR=0x%02X | SPI=%luHz | Rate=%uHz OSR4 | InitAcc=[%.2f,%.2f,%.2f]g\n",
                imuDiag.chipIdBoot,
                errReg,
                static_cast<unsigned long>(Config::BMI_SPI_HZ),
                Config::SAMPLE_HZ,
                warmupSample[0], warmupSample[1], warmupSample[2]);
  return true;
}

static inline float rejectSpiGlitch(float cur, float prev, float maxStep, float absLimit) {
  if (!isfinite(cur) || fabsf(cur) > absLimit) {
    return prev;
  }
  if (fabsf(cur - prev) > maxStep) {
    return prev;
  }
  return cur;
}

static bool applyPreModelGlitchFilter(const float raw6[6], float clean6[6]) {
  if (!hasPrevFilterSample) {
    const float gNorm = sqrtf(raw6[0] * raw6[0] + raw6[1] * raw6[1] + raw6[2] * raw6[2]);
    if (gNorm < 0.80f || gNorm > 1.25f) {
      return false;
    }
    for (int i = 0; i < 6; i++) {
      clean6[i] = raw6[i];
      prevFiltered6[i] = raw6[i];
    }
    hasPrevFilterSample = true;
    return true;
  }

  for (int i = 0; i < 3; i++) {
    clean6[i] = rejectSpiGlitch(raw6[i], prevFiltered6[i], Config::MAX_STEP_ACC_G, Config::MAX_ACC_ABS_G);
    prevFiltered6[i] = clean6[i];
  }
  for (int i = 3; i < 6; i++) {
    clean6[i] = rejectSpiGlitch(raw6[i], prevFiltered6[i], Config::MAX_STEP_GYRO_DPS, Config::MAX_GYRO_ABS_DPS);
    prevFiltered6[i] = clean6[i];
  }
  return true;
}

static bool sampleImuWithRetry(float clean6[6]) {
  float raw6[6];
  uint8_t errCode = 2;
  for (int retry = 0; retry < 3; retry++) {
    errCode = readImuRawBurst(raw6);
    if (errCode == 0) {
      if (applyPreModelGlitchFilter(raw6, clean6)) {
        return true;
      }
      return false;
    }
    delayMicroseconds(200);
  }
  if (errCode == 1) imuDiag.spiErrors++;
  else imuDiag.rangeErrors++;
  return false;
}

static void monitorImuConnection() {
  static uint32_t lastCheckMs = 0;
  const uint32_t nowMs = millis();
  if (nowMs - lastCheckMs < 5000) return;
  lastCheckMs = nowMs;

  const uint8_t currentId = bmiReadReg(BMI_REG_CHIP_ID);
  if (currentId != imuDiag.chipIdBoot) {
    imuDiag.chipIdFails++;
  }
}

// =============================================================
//  4. بافر حلقه‌ای دیتالاگر، NVS و تزریق نمونه پاک‌شده ۶ محوره
// =============================================================
static void setupLoggerStorage() {
  prefs.begin("motor_arc", false);
  logger.hasBaseline = prefs.getBool("bok", false);
  logger.baselineRms = prefs.getFloat("bact", 0.0f);

  String savedIp = prefs.getString("pc_ip", Config::PC_IP);
  savedIp.trim();
  IPAddress validIp;
  if (validIp.fromString(savedIp)) {
    strlcpy(logger.pcIp, savedIp.c_str(), sizeof(logger.pcIp));
  } else {
    strlcpy(logger.pcIp, Config::PC_IP, sizeof(logger.pcIp));
  }

  const uint32_t psramCount = Config::SAMPLE_HZ * Config::PRE_SEC_PSRAM;
  const uint32_t sramCount  = Config::SAMPLE_HZ * Config::PRE_SEC_SRAM;

  if (psramFound()) {
    logger.ringBuf = static_cast<float*>(ps_malloc(psramCount * LOGGER_AXES_COUNT * sizeof(float)));
    if (logger.ringBuf != nullptr) {
      logger.ringCapacity = psramCount;
      logger.ringStorage  = "PSRAM";
    }
  }
  if (logger.ringBuf == nullptr) {
    logger.ringBuf = static_cast<float*>(malloc(sramCount * LOGGER_AXES_COUNT * sizeof(float)));
    if (logger.ringBuf != nullptr) {
      logger.ringCapacity = sramCount;
      logger.ringStorage  = "SRAM";
    }
  }

  Serial.printf("[LOGGER] Storage=%s (%lu samples) | Target=%s:%u | Base=%s (%.4fg)\n",
                logger.ringStorage,
                static_cast<unsigned long>(logger.ringCapacity),
                logger.pcIp,
                Config::PC_PORT,
                logger.hasBaseline ? "LOCKED" : "NONE",
                logger.baselineRms);
}

static inline void ingestCleanSample(const float clean6[6]) {
  const size_t modelSlot = (totalModelSamples % WINDOW_SAMPLES) * MODEL_AXES_COUNT;
  memcpy(&modelRing[modelSlot], clean6, MODEL_AXES_COUNT * sizeof(float));
  totalModelSamples++;

  if (logger.ringBuf != nullptr && logger.ringCapacity > 0) {
    portENTER_CRITICAL(&ringMux);
    const size_t arcSlot = (logger.writePos % logger.ringCapacity) * LOGGER_AXES_COUNT;
    memcpy(logger.ringBuf + arcSlot, clean6, LOGGER_AXES_COUNT * sizeof(float));
    logger.writePos++;
    portEXIT_CRITICAL(&ringMux);
  }
}

// =============================================================
//  5. استنتاج ۶ محوره MOTOR4، فیلتر میانه، عیب‌یابی و روند
// =============================================================
static float pushAndGetMedianG(float val) {
  rawGHistory[rawGHistoryIdx] = val;
  rawGHistoryIdx = (rawGHistoryIdx + 1) % Config::MEDIAN_WINDOW_SIZE;
  if (rawGHistoryCount < Config::MEDIAN_WINDOW_SIZE) {
    rawGHistoryCount++;
  }

  float sortedBuf[Config::MEDIAN_WINDOW_SIZE];
  for (int i = 0; i < rawGHistoryCount; i++) {
    sortedBuf[i] = rawGHistory[i];
  }

  for (int i = 1; i < rawGHistoryCount; i++) {
    const float key = sortedBuf[i];
    int j = i - 1;
    while (j >= 0 && sortedBuf[j] > key) {
      sortedBuf[j + 1] = sortedBuf[j];
      j--;
    }
    sortedBuf[j + 1] = key;
  }

  return sortedBuf[rawGHistoryCount / 2];
}

static WindowAxisStats analyzeSixAxisWindow(const float* win6Axis, size_t sampleCount) {
  WindowAxisStats stats;
  float minVal[6];
  float maxVal[6];

  for (int c = 0; c < 6; c++) {
    minVal[c] = win6Axis[c];
    maxVal[c] = win6Axis[c];
    stats.mean[c] = 0.0f;
  }

  for (size_t i = 0; i < sampleCount; i++) {
    const float* p = win6Axis + i * 6;
    for (int c = 0; c < 6; c++) {
      const float v = p[c];
      stats.mean[c] += v;
      if (v < minVal[c]) minVal[c] = v;
      if (v > maxVal[c]) maxVal[c] = v;
    }
  }

  const float* tailPtr = win6Axis + (sampleCount - 1) * 6;
  for (int c = 0; c < 6; c++) {
    stats.mean[c] /= sampleCount;
    stats.peakToPeak[c] = maxVal[c] - minVal[c];
    stats.lastSample[c] = tailPtr[c];
  }

  stats.maxAccelPp = fmaxf(stats.peakToPeak[0], fmaxf(stats.peakToPeak[1], stats.peakToPeak[2]));
  stats.maxGyroPp  = fmaxf(stats.peakToPeak[3], fmaxf(stats.peakToPeak[4], stats.peakToPeak[5]));

  float sqSum = 0.0f;
  constexpr float GYRO_NORM_DPS = 100.0f;
  for (size_t i = 0; i < sampleCount; i++) {
    const float* p = win6Axis + i * 6;
    for (int c = 0; c < 3; c++) {
      const float dAcc = p[c] - stats.mean[c];
      sqSum += dAcc * dAcc;
    }
    for (int c = 3; c < 6; c++) {
      const float dGyro = (p[c] - stats.mean[c]) / GYRO_NORM_DPS;
      sqSum += dGyro * dGyro;
    }
  }
  stats.combinedRms = sqrtf(sqSum / (sampleCount * 6.0f));
  return stats;
}

static int fetchModelWindowData(size_t offset, size_t length, float* outPtr) {
  if ((offset + length) > (WINDOW_SAMPLES * MODEL_AXES_COUNT)) {
    return EIDSP_OUT_OF_BOUNDS;
  }
  memcpy(outPtr, modelFrame + offset, length * sizeof(float));
  return 0;
}

static float labelToMassGrams(const char* label) {
  return static_cast<float>(atof(label));
}

static ForecastStage evaluateStageFromGrams(float grams) {
  if (grams < 2.5f)  return ForecastStage::OPTIMAL;
  if (grams < 7.5f)  return ForecastStage::EARLY_WEAR;
  if (grams < 15.0f) return ForecastStage::DEGRADING;
  return ForecastStage::CRITICAL;
}

static const char* stageName(ForecastStage stage) {
  switch (stage) {
    case ForecastStage::OPTIMAL:    return "OPTIMAL";
    case ForecastStage::EARLY_WEAR: return "EARLY WEAR";
    case ForecastStage::DEGRADING:  return "DEGRADING";
    case ForecastStage::CRITICAL:   return "CRITICAL";
    default:                        return "OPTIMAL";
  }
}

static float gramsToHealthIndex(float grams) {
  float hi = 100.0f * (1.0f - (grams / Config::MAX_GRAMS));
  if (hi < 0.0f) hi = 0.0f;
  if (hi > 100.0f) hi = 100.0f;
  return hi;
}

static void buildPredictiveForecast(float grams, float slopePerSec, ForecastStage stage, char* outHint, size_t outLen) {
  if (slopePerSec > Config::TREND_DEADBAND && stage != ForecastStage::CRITICAL) {
    const float target = (stage == ForecastStage::OPTIMAL) ? 2.5f :
                         (stage == ForecastStage::EARLY_WEAR) ? 7.5f : 15.0f;
    const float remain = target - grams;
    if (remain > 0.1f) {
      const float etaSec = remain / slopePerSec;
      if (etaSec < 120.0f) {
        snprintf(outHint, outLen, "NEXT STAGE ~%.0fs", etaSec);
        return;
      }
    }
    snprintf(outHint, outLen, "DRIFTING UP");
    return;
  }

  if (slopePerSec < -Config::TREND_DEADBAND) {
    snprintf(outHint, outLen, "RECOVERING");
    return;
  }

  switch (stage) {
    case ForecastStage::OPTIMAL:    snprintf(outHint, outLen, "BALANCED / LOW RISK"); break;
    case ForecastStage::EARLY_WEAR: snprintf(outHint, outLen, "WATCH UNBALANCE");     break;
    case ForecastStage::DEGRADING:  snprintf(outHint, outLen, "PLAN MAINTENANCE");    break;
    case ForecastStage::CRITICAL:   snprintf(outHint, outLen, "HIGH LOAD ALERT");     break;
  }
}

static void syncStatusRgbLed(bool standby, ForecastStage stage) {
  if (standby) {
    neopixelWrite(Config::RGB_LED_PIN, 0, 0, 12);
    return;
  }
  switch (stage) {
    case ForecastStage::OPTIMAL:    neopixelWrite(Config::RGB_LED_PIN, 0, 25, 0);  break;
    case ForecastStage::EARLY_WEAR: neopixelWrite(Config::RGB_LED_PIN, 18, 22, 0); break;
    case ForecastStage::DEGRADING:  neopixelWrite(Config::RGB_LED_PIN, 28, 12, 0); break;
    case ForecastStage::CRITICAL:   neopixelWrite(Config::RGB_LED_PIN, 28, 0, 0);  break;
  }
}

static void emitDiagnosticFlags(uint32_t winId,
                                float dynRms,
                                float rawGrams,
                                float topProb,
                                const WindowAxisStats& stats) {
  const float rawTopGrams = labelToMassGrams(predState.topClass);
  const float gNorm = sqrtf(stats.mean[0] * stats.mean[0] +
                            stats.mean[1] * stats.mean[1] +
                            stats.mean[2] * stats.mean[2]);

  if (dynRms < Config::STANDBY_ENTER_G && rawTopGrams >= 5.0f && topProb >= 0.70f) {
    Serial.printf("   [DIAG win=#%lu] Low-motion window (6ax=%.4f < %.3f) classified as %s (%.0f%%, rawG=%.1fg) | T=%.2fC | mean=[%.3f,%.3f,%.3f]g [%.2f,%.2f,%.2f]dps | |g|=%.3fg\n",
                  static_cast<unsigned long>(winId),
                  dynRms, Config::STANDBY_ENTER_G,
                  predState.topClass, topProb * 100.0f, rawGrams,
                  latestTempC,
                  stats.mean[0], stats.mean[1], stats.mean[2],
                  stats.mean[3], stats.mean[4], stats.mean[5],
                  gNorm);
  } else if (dynRms >= Config::STANDBY_ENTER_G && dynRms < 0.06f && rawTopGrams >= 10.0f && topProb >= 0.75f) {
    Serial.printf("   [DIAG win=#%lu] Mild-motion window (6ax=%.4f) jumped to %s (%.0f%%, rawG=%.1fg) | T=%.2fC | ppA=%.3fg ppG=%.2fdps\n",
                  static_cast<unsigned long>(winId),
                  dynRms, predState.topClass, topProb * 100.0f, rawGrams,
                  latestTempC,
                  stats.maxAccelPp, stats.maxGyroPp);
  }
}

static void runPredictiveInference() {
  if (totalModelSamples < WINDOW_SAMPLES) return;

  const uint32_t oldestIdx = (totalModelSamples - WINDOW_SAMPLES) % WINDOW_SAMPLES;
  for (size_t s = 0; s < WINDOW_SAMPLES; s++) {
    const size_t srcOffset = ((oldestIdx + s) % WINDOW_SAMPLES) * MODEL_AXES_COUNT;
    memcpy(modelFrame + s * MODEL_AXES_COUNT, modelRing + srcOffset, MODEL_AXES_COUNT * sizeof(float));
  }

  const uint32_t currentWinId = ++inferenceWindowId;
  const WindowAxisStats winStats = analyzeSixAxisWindow(modelFrame, WINDOW_SAMPLES);
  const float dynRms = winStats.combinedRms;
  predState.rmsActivity = dynRms;

  signal_t eiSignal;
  eiSignal.total_length = WINDOW_SAMPLES * MODEL_AXES_COUNT;
  eiSignal.get_data     = &fetchModelWindowData;

  ei_impulse_result_t eiResult = {0};
  const uint32_t startMs = millis();
  const EI_IMPULSE_ERROR status = run_classifier(&eiSignal, &eiResult, false);
  const uint32_t elapsedMs = millis() - startMs;

  if (status != EI_IMPULSE_OK) {
    Serial.printf("[EI win=#%lu] Classifier error: %d\n",
                  static_cast<unsigned long>(currentWinId), status);
    return;
  }

  float weightedGrams = 0.0f;
  size_t bestClassIdx = 0;
  char probSummary[128] = {0};
  size_t probPos = 0;

  for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    const float prob = eiResult.classification[i].value;
    weightedGrams += prob * labelToMassGrams(eiResult.classification[i].label);
    if (prob > eiResult.classification[bestClassIdx].value) {
      bestClassIdx = i;
    }
    if (probPos < sizeof(probSummary) - 1) {
      probPos += snprintf(probSummary + probPos, sizeof(probSummary) - probPos,
                          "%s%s:%.0f%%",
                          (i > 0) ? " " : "",
                          eiResult.classification[i].label,
                          prob * 100.0f);
    }
  }

  const float medianGrams = pushAndGetMedianG(weightedGrams);

  if (inStandby) {
    if (dynRms > Config::STANDBY_EXIT_G) {
      inStandby = false;
      activeRunStartMs = millis();
      lastPredMs = activeRunStartMs;
    }
  } else {
    if (dynRms < Config::STANDBY_ENTER_G) {
      inStandby = true;
    }
  }

  const uint32_t nowMs = millis();

  if (inStandby) {
    smoothedSlope = 0.0f;
    smoothedGrams = (1.0f - Config::IDLE_DECAY) * smoothedGrams;
    if (smoothedGrams < 0.05f) smoothedGrams = 0.0f;
    lastPredMs = nowMs;

    predState.prevGrams    = predState.estGrams;
    predState.estGrams     = smoothedGrams;
    predState.slopeGramsPs = 0.0f;
    predState.stage        = evaluateStageFromGrams(smoothedGrams);
    predState.trend        = TrendDirection::TREND_STEADY;
    predState.healthPct    = gramsToHealthIndex(smoothedGrams);
    predState.topConf      = eiResult.classification[bestClassIdx].value;
    strlcpy(predState.topClass, eiResult.classification[bestClassIdx].label, sizeof(predState.topClass));
    strlcpy(predState.forecastHint, "MOTOR STANDBY", sizeof(predState.forecastHint));
    predState.warmingUp    = false;
  } else {
    const bool warmup = ((nowMs - activeRunStartMs) < Config::STARTUP_MS);

    if (!filterInitialized) {
      smoothedGrams = medianGrams;
      smoothedSlope = 0.0f;
      lastPredMs = nowMs;
      filterInitialized = true;
    } else {
      const float dtSec = fmaxf((nowMs - lastPredMs) / 1000.0f, 0.05f);
      const float nextGrams = (1.0f - Config::EMA_ALPHA) * smoothedGrams + Config::EMA_ALPHA * medianGrams;
      const float rawSlope = (nextGrams - smoothedGrams) / dtSec;
      smoothedSlope = (1.0f - Config::TREND_ALPHA) * smoothedSlope + Config::TREND_ALPHA * rawSlope;
      smoothedGrams = nextGrams;
      lastPredMs = nowMs;
    }

    predState.prevGrams    = predState.estGrams;
    predState.estGrams     = smoothedGrams;
    predState.slopeGramsPs = smoothedSlope;
    predState.stage        = evaluateStageFromGrams(smoothedGrams);
    predState.topConf      = eiResult.classification[bestClassIdx].value;
    strlcpy(predState.topClass, eiResult.classification[bestClassIdx].label, sizeof(predState.topClass));

    if (smoothedSlope > Config::TREND_DEADBAND) predState.trend = TrendDirection::TREND_RISING;
    else if (smoothedSlope < -Config::TREND_DEADBAND) predState.trend = TrendDirection::TREND_FALLING;
    else predState.trend = TrendDirection::TREND_STEADY;

    predState.healthPct = gramsToHealthIndex(smoothedGrams);

    if (warmup) {
      strlcpy(predState.forecastHint, "WARMUP STABILIZING", sizeof(predState.forecastHint));
    } else {
      char hintBuf[24];
      buildPredictiveForecast(smoothedGrams, smoothedSlope, predState.stage, hintBuf, sizeof(hintBuf));
      strlcpy(predState.forecastHint, hintBuf, sizeof(predState.forecastHint));
    }

    predState.warmingUp = warmup;
  }

  predState.idle  = inStandby;
  predState.ready = true;

  syncStatusRgbLed(inStandby, predState.stage);
  monitorImuConnection();

  const unsigned long secNow = static_cast<unsigned long>(millis() / 1000);
  Serial.printf("[%lus win=#%lu] T=%.2fC | 6ax=%.4f | rawG=%.1fg medG=%.1fg Est=%.1fg (%s %.0f%%) | %s | dG/dt=%+.2fg/s | HI=%.0f%% | %lums\n",
                secNow,
                static_cast<unsigned long>(currentWinId),
                latestTempC,
                dynRms,
                weightedGrams,
                medianGrams,
                predState.estGrams,
                eiResult.classification[bestClassIdx].label,
                eiResult.classification[bestClassIdx].value * 100.0f,
                inStandby ? "STANDBY" : (predState.warmingUp ? "WARMUP" : stageName(predState.stage)),
                predState.slopeGramsPs,
                predState.healthPct,
                static_cast<unsigned long>(elapsedMs));

  Serial.printf("   CLEAN mean=[%.3f, %.3f, %.3f]g [%.2f, %.2f, %.2f]dps | last6=[%.3f, %.3f, %.3f, %.1f, %.1f, %.1f] | ppA=%.3fg ppG=%.2fdps | Probs=[%s]\n",
                winStats.mean[0], winStats.mean[1], winStats.mean[2],
                winStats.mean[3], winStats.mean[4], winStats.mean[5],
                winStats.lastSample[0], winStats.lastSample[1], winStats.lastSample[2],
                winStats.lastSample[3], winStats.lastSample[4], winStats.lastSample[5],
                winStats.maxAccelPp, winStats.maxGyroPp,
                probSummary);

  emitDiagnosticFlags(currentWinId, dynRms, weightedGrams,
                      eiResult.classification[bestClassIdx].value, winStats);
}

// =============================================================
//  6. نمایشگر OLED SH1106 با نمای پیش‌بینی روند و سلامت
// =============================================================
static void drawPredictiveDisplay() {
  char line[36];
  oled.setFont(u8g2_font_6x10_tr);
  oled.drawStr(0, 10, "FORECAST MON");
  snprintf(line, sizeof(line), "%lus", static_cast<unsigned long>(millis() / 1000));
  oled.drawStr(128 - oled.getStrWidth(line), 10, line);

  if (!predState.ready) {
    oled.setFont(u8g2_font_10x20_tr);
    oled.drawStr(0, 36, "init...");
    return;
  }

  if (predState.idle && predState.estGrams < 0.15f) {
    oled.setFont(u8g2_font_10x20_tr);
    oled.drawStr(0, 36, "STANDBY");
    oled.setFont(u8g2_font_6x10_tr);
    snprintf(line, sizeof(line), "%s | T:%.1fC",
             logger.recording ? "REC" : "IDLE",
             latestTempC);
    oled.drawStr(0, 62, line);
    return;
  }

  const float grams = predState.estGrams;
  const char* arrow = (predState.trend == TrendDirection::TREND_RISING) ? "^" :
                      ((predState.trend == TrendDirection::TREND_FALLING) ? "v" : "=");

  oled.setFont(u8g2_font_10x20_tr);
  snprintf(line, sizeof(line), "%.1fg", grams);
  oled.drawStr(0, 34, line);

  oled.setFont(u8g2_font_6x10_tr);
  snprintf(line, sizeof(line), "%s %s",
           predState.idle ? "IDLE" : (predState.warmingUp ? "WARMUP" : stageName(predState.stage)),
           arrow);
  oled.drawStr(58, 23, line);

  snprintf(line, sizeof(line), "%s", predState.forecastHint);
  oled.drawStr(58, 34, line);

  oled.drawFrame(0, 40, 128, 10);
  int fillWidth = static_cast<int>((grams / Config::MAX_GRAMS) * 124.0f + 0.5f);
  if (fillWidth < 2 && grams > 0.2f) fillWidth = 2;
  if (fillWidth > 124) fillWidth = 124;
  oled.drawBox(2, 42, fillWidth, 6);

  snprintf(line, sizeof(line), "HI:%.0f%% T:%.1fC %s",
           predState.healthPct,
           latestTempC,
           logger.recording ? "REC" : "");
  oled.drawStr(0, 62, line);
}

static void displayTask(void* param) {
  (void)param;
  Wire.begin(Config::OLED_SDA, Config::OLED_SCL);
  bool displayUp = false;
  uint32_t lastScanMs = 0;

  for (;;) {
    if (!displayUp && (millis() - lastScanMs >= 1000)) {
      lastScanMs = millis();
      Wire.beginTransmission(Config::OLED_ADDR);
      if (Wire.endTransmission() == 0) {
        oled.begin();
        displayUp = true;
        predState.oledReady = true;
        Serial.println("[OLED] SH1106 ready");
      }
    }

    if (displayUp) {
      oled.clearBuffer();
      drawPredictiveDisplay();
      oled.sendBuffer();
    }

    vTaskDelay(pdMS_TO_TICKS(Config::OLED_PERIOD_MS));
  }
}

// =============================================================
//  7. دیتالاگر رویداد روی Wi-Fi و فرمان‌های سریال (هسته 0)
// =============================================================
static void lockBaselineFromWindow() {
  if (logger.recording) {
    Serial.println("[LOGGER] Busy recording event");
    return;
  }
  float sum = 0.0f;
  int count = 0;
  for (uint8_t i = 0; i < Config::BASE_WIN_LEN; i++) {
    if (baseRunHistory[i]) {
      sum += baseRmsHistory[i];
      count++;
    }
  }
  if (count < 40) {
    Serial.printf("[LOGGER] Need >=10s steady run (current %ds)\n", (count * 250) / 1000);
    return;
  }

  logger.baselineRms = sum / count;
  logger.hasBaseline = true;
  prefs.putFloat("bact", logger.baselineRms);
  prefs.putBool("bok", true);
  Serial.printf("[LOGGER] Baseline saved: %.4f\n", logger.baselineRms);
}

static bool updateTargetIp(const char* rawIp) {
  String text(rawIp);
  text.trim();
  IPAddress ip;
  if (!ip.fromString(text)) {
    Serial.printf("[LOGGER] Invalid IP: '%s'\n", text.c_str());
    return false;
  }

  strlcpy(logger.pcIp, text.c_str(), sizeof(logger.pcIp));
  prefs.putString("pc_ip", logger.pcIp);
  if (netClient.connected()) {
    netClient.stop();
  }
  Serial.printf("[LOGGER] Target PC IP updated: %s\n", logger.pcIp);
  return true;
}

static void startEventStream(const char* tag, bool manual) {
  if (logger.recording || logger.ringBuf == nullptr) return;

  portENTER_CRITICAL(&ringMux);
  const uint32_t wNow = logger.writePos;
  logger.readPos = manual ? wNow : ((wNow > logger.ringCapacity) ? (wNow - logger.ringCapacity) : 0);
  portEXIT_CRITICAL(&ringMux);

  logger.recording   = true;
  logger.manualMode  = manual;
  logger.recStartMs  = millis();
  logger.sentSamples = 0;
  logger.lostSamples = 0;
  logger.partCounter = 0;
  logger.calmAccumMs = 0;
  logger.highSinceMs = 0;
  logger.lowSinceMs  = 0;
  strlcpy(logger.trigTag, tag, sizeof(logger.trigTag));

  Serial.printf("[LOGGER] Event start (%s) | T=%.2fC\n", logger.trigTag, latestTempC);
}

static void stopEventStream() {
  if (!logger.recording) return;

  if (netClient.connected()) {
    char footer[64];
    const int len = snprintf(footer, sizeof(footer), "END,n=%lu,drop=%lu\n",
                             static_cast<unsigned long>(logger.sentSamples),
                             static_cast<unsigned long>(logger.lostSamples));
    netClient.write(reinterpret_cast<const uint8_t*>(footer), len);
  }
  netClient.stop();

  Serial.printf("[LOGGER] Event stop (%s) | T=%.2fC | sent=%lu drop=%lu\n",
                logger.trigTag,
                latestTempC,
                static_cast<unsigned long>(logger.sentSamples),
                static_cast<unsigned long>(logger.lostSamples));

  logger.recording  = false;
  logger.lastStopMs = millis();
}

static void writeStreamHeader() {
  uint32_t wNow = 0;
  portENTER_CRITICAL(&ringMux);
  wNow = logger.writePos;
  portEXIT_CRITICAL(&ringMux);

  const uint32_t preMs = (wNow > logger.readPos)
                         ? ((wNow - logger.readPos) * (1000UL / Config::SAMPLE_HZ))
                         : 0;
  char header[128];
  const int len = snprintf(header, sizeof(header),
                           "EVT,v1,hz=%u,pre=%lu,part=%d,trig=%s,base=%.4f,up=%lu\n",
                           Config::SAMPLE_HZ,
                           static_cast<unsigned long>(preMs),
                           logger.partCounter,
                           logger.trigTag,
                           logger.hasBaseline ? logger.baselineRms : 0.0f,
                           static_cast<unsigned long>(logger.recStartMs / 1000));
  netClient.write(reinterpret_cast<const uint8_t*>(header), len);
}

static void processSerialCommand(const String& rawLine) {
  String cmd = rawLine;
  cmd.trim();
  if (cmd.length() == 0) return;

  String upper = cmd;
  upper.toUpperCase();

  if (upper == "B") {
    lockBaselineFromWindow();
  } else if (upper == "Z") {
    logger.hasBaseline = false;
    prefs.putBool("bok", false);
    Serial.println("[LOGGER] Baseline cleared");
  } else if (upper == "R") {
    if (!logger.recording) startEventStream("MAN", true);
    else Serial.println("[LOGGER] Already recording");
  } else if (upper == "S" || upper == "STOP") {
    if (logger.recording) stopEventStream();
    else Serial.println("[LOGGER] Not recording");
  } else if (upper == "V" || upper == "INFO") {
    printFirmwareBanner();
  } else if (upper == "I" || upper == "IP") {
    Serial.printf("[LOGGER] Target IP: %s:%u\n", logger.pcIp, Config::PC_PORT);
  } else if (upper.startsWith("I ") || upper.startsWith("IP ")) {
    const int sp = cmd.indexOf(' ');
    if (sp > 0) updateTargetIp(cmd.substring(sp + 1).c_str());
  } else {
    Serial.printf("[LOGGER] Commands: B, Z, R, S, IP, IP <a.b.c.d>, V (got '%s')\n", cmd.c_str());
  }
}

static void pollSerialInput() {
  static String lineBuf;
  while (Serial.available() > 0) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      if (lineBuf.length() > 0) {
        processSerialCommand(lineBuf);
        lineBuf = "";
      }
    } else if (lineBuf.length() < 63) {
      lineBuf += ch;
    }
  }
}

static void checkCaptureConditions(bool wifiUp) {
  const uint32_t nowMs = millis();
  if (logger.lastStopMs != 0 && (nowMs - logger.lastStopMs) < (Config::COOL_SEC * 1000UL)) {
    return;
  }

  const float curRms = predState.rmsActivity;
  const bool steadyRun = (predState.ready && !predState.idle && !predState.warmingUp);

  baseRmsHistory[baseHistoryIdx] = curRms;
  baseRunHistory[baseHistoryIdx] = steadyRun;
  baseHistoryIdx = (baseHistoryIdx + 1) % Config::BASE_WIN_LEN;

  if (logger.recording) {
    if (logger.manualMode) {
      if ((nowMs - logger.recStartMs) >= (Config::MAN_SEC * 1000UL)) {
        stopEventStream();
      }
      return;
    }

    const bool withinBand = !logger.hasBaseline ||
                            (curRms >= logger.baselineRms * Config::ACT_LO_FACTOR &&
                             curRms <= logger.baselineRms * Config::ACT_HI_FACTOR);
    if (withinBand && predState.stage == ForecastStage::OPTIMAL) {
      logger.calmAccumMs += Config::EVAL_MS;
      if (logger.calmAccumMs >= (Config::TAIL_SEC * 1000UL)) {
        stopEventStream();
      }
    } else {
      logger.calmAccumMs = 0;
    }
    return;
  }

  if (!steadyRun || !wifiUp) return;

  if (predState.stage == ForecastStage::CRITICAL ||
      (predState.stage == ForecastStage::DEGRADING && predState.slopeGramsPs >= 0.0f)) {
    startEventStream("WARN", false);
    return;
  }

  if (logger.hasBaseline && logger.baselineRms > 0.0f) {
    if (curRms > logger.baselineRms * Config::ACT_HI_FACTOR) {
      if (logger.highSinceMs == 0) logger.highSinceMs = nowMs;
      if ((nowMs - logger.highSinceMs) >= Config::HOLD_MS) {
        startEventStream("ACT_HI", false);
      }
    } else {
      logger.highSinceMs = 0;
    }

    if (curRms < logger.baselineRms * Config::ACT_LO_FACTOR) {
      if (logger.lowSinceMs == 0) logger.lowSinceMs = nowMs;
      if ((nowMs - logger.lowSinceMs) >= Config::HOLD_MS) {
        startEventStream("ACT_LO", false);
      }
    } else {
      logger.lowSinceMs = 0;
    }
  }
}

static void loggerTask(void* param) {
  (void)param;
  delay(400);
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  WiFi.setSleep(false);
  WiFi.begin(Config::WIFI_SSID, Config::WIFI_PASS);

  static char  csvPacket[2048];
  static float chunkBuffer[20 * LOGGER_AXES_COUNT];
  uint32_t lastWifiRetryMs = 0;
  uint32_t lastTcpRetryMs  = 0;
  uint32_t lastEvalMs      = 0;
  bool     wifiConnectedOnce = false;

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(50));
    pollSerialInput();

    const bool wifiOk = (WiFi.status() == WL_CONNECTED);
    if (!wifiOk) {
      wifiConnectedOnce = false;
      if ((millis() - lastWifiRetryMs) >= 10000) {
        lastWifiRetryMs = millis();
        WiFi.reconnect();
      }
    } else if (!wifiConnectedOnce) {
      wifiConnectedOnce = true;
      Serial.printf("[WiFi] Connected (%s)\n", WiFi.localIP().toString().c_str());
    }

    if (logger.recording && logger.ringBuf != nullptr) {
      portENTER_CRITICAL(&ringMux);
      const uint32_t wNow = logger.writePos;
      const int32_t lag = static_cast<int32_t>(wNow - logger.readPos);
      if (lag > static_cast<int32_t>(logger.ringCapacity)) {
        logger.lostSamples += static_cast<uint32_t>(lag - static_cast<int32_t>(logger.ringCapacity));
        logger.readPos = wNow - logger.ringCapacity;
      }
      portEXIT_CRITICAL(&ringMux);

      IPAddress serverIp;
      if (wifiOk && serverIp.fromString(logger.pcIp) &&
          !netClient.connected() && ((millis() - lastTcpRetryMs) >= 5000)) {
        lastTcpRetryMs = millis();
        if (netClient.connect(serverIp, Config::PC_PORT)) {
          netClient.setTimeout(2);
          writeStreamHeader();
          logger.partCounter++;
        }
      }

      if (wifiOk && netClient.connected()) {
        uint32_t count = 0;
        portENTER_CRITICAL(&ringMux);
        const uint32_t available = static_cast<uint32_t>(static_cast<int32_t>(logger.writePos - logger.readPos));
        count = (available > 20) ? 20 : available;
        for (uint32_t i = 0; i < count; i++) {
          const size_t slot = ((logger.readPos + i) % logger.ringCapacity) * LOGGER_AXES_COUNT;
          memcpy(chunkBuffer + i * LOGGER_AXES_COUNT, logger.ringBuf + slot, LOGGER_AXES_COUNT * sizeof(float));
        }
        logger.readPos += count;
        portEXIT_CRITICAL(&ringMux);

        if (count > 0) {
          const float curTempC = latestTempC;
          int pos = 0;
          for (uint32_t i = 0; i < count; i++) {
            const float* row = chunkBuffer + i * LOGGER_AXES_COUNT;
            pos += snprintf(csvPacket + pos, sizeof(csvPacket) - pos,
                            "%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f\n",
                            row[0], row[1], row[2], row[3], row[4], row[5], curTempC);
          }
          const size_t sentBytes = netClient.write(reinterpret_cast<const uint8_t*>(csvPacket), pos);
          if (sentBytes == static_cast<size_t>(pos)) {
            logger.sentSamples += count;
          } else {
            netClient.stop();
          }
        }
      }
    }

    if ((millis() - lastEvalMs) >= Config::EVAL_MS) {
      lastEvalMs = millis();
      checkCaptureConditions(wifiOk);
    }
  }
}

// =============================================================
//  8. نقطه ورود برنامه (هسته 1)
// =============================================================
void setup() {
  Serial.begin(115200);
  delay(250);

  initMotorTempSensor();
  syncStatusRgbLed(true, ForecastStage::OPTIMAL);
  setupLoggerStorage();
  printFirmwareBanner();

  if (!setupImuSensor()) {
    Serial.println("[IMU] BMI160 initialization failed (SCK=4, MOSI=7, MISO=12, CS=10)");
  }

  xTaskCreatePinnedToCore(displayTask, "oled_ui", 4096, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(loggerTask,  "arc_net", 6144, nullptr, 1, nullptr, 0);
}

void loop() {
  updateMotorTempNonBlocking();

  static uint32_t lastTickUs = micros();
  static uint32_t stepCount  = 0;

  const uint32_t nowUs = micros();
  if ((nowUs - lastTickUs) < Config::SAMPLE_US) {
    return;
  }
  lastTickUs += Config::SAMPLE_US;
  if ((nowUs - lastTickUs) >= Config::SAMPLE_US) {
    lastTickUs = nowUs;
  }

  float clean6[6];
  if (sampleImuWithRetry(clean6)) {
    ingestCleanSample(clean6);
    stepCount++;

    if (totalModelSamples >= WINDOW_SAMPLES && (stepCount % STEP_SAMPLES == 0)) {
      runPredictiveInference();
    }
  }
}
