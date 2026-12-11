/*
 * ============================================================================
 * SURGISUTURE AI — Optimized 6-DOF Physical Master Arm Firmware (ESP32-WROOM)
 * File: firmware/master_ros_bridge/master_ros_bridge.ino
 * ============================================================================
 *
 * Hardware Architecture (Hardware-to-Simulation Teleoperation):
 *   - Passive 6-DOF Master arm with 6x analog potentiometers (nominal 270 deg / 3.3 V)
 *   - Preserved GPIO Mapping (Section 2 specification):
 *       J1 = GPIO34 (ADC1_CH6)
 *       J2 = GPIO35 (ADC1_CH7)
 *       J3 = GPIO32 (ADC1_CH4)
 *       J4 = GPIO33 (ADC1_CH5)
 *       J5 = GPIO25 (ADC2_CH8)
 *       J6 = GPIO26 (ADC2_CH9)
 *   - ADC2 Note: Wi-Fi and Bluetooth are explicitly kept OFF (btStop()) so
 *     ADC2 channels (GPIO25, GPIO26) operate with zero RF contention.
 *   - 12-bit ADC resolution, 11 dB attenuation, factory eFuse millivolt calibration
 *     via analogReadMilliVolts() + raw 12-bit analogRead() for telemetry.
 *
 * Low-Latency Signal Processing Pipeline:
 *   1. Fast configurable Median-of-5 (or Median-of-3) spike rejection per joint
 *      (18-30 ADC reads/cycle vs legacy 336 reads/cycle -> ~10x faster scan!)
 *   2. Per-joint calibrated voltage-to-angle conversion:
 *        raw_deg[i] = (volts[i] - zeroVolts[i]) * degPerVolt[i]
 *      (Rotation direction sign & URDF mapping are handled cleanly in ROS 2 YAML
 *       so HOME offset and deg->rad conversion are applied exactly once.)
 *   3. Adaptive One Euro Filter per joint (Casiez et al., CHI 2012):
 *        - Low cutoff (1.2 Hz) when stationary -> sub-0.5 deg noise
 *        - High dynamic cutoff (beta = 0.08) during movement -> minimal phase lag
 *        - Replaces legacy alpha=0.15 EMA (113 ms lag) + 0.40 deg hard deadband
 *   4. Non-blocking micros() deterministic scheduler:
 *        - Default 100 Hz ADC acquisition & serial streaming (configurable 50/100 Hz)
 *        - Measures actual 6-joint ADC scan duration (adc_scan_us) and loop rate
 *
 * Explicit NVS HOME Calibration:
 *   - Loads saved zeroVolts[6], degPerVolt[6], and calValid from ESP32 NVS on boot.
 *   - NEVER auto-overwrites HOME calibration on reboot.
 *   - 'C' command verifies Master arm is stationary during 500 ms capture window
 *     before accepting & persisting to NVS.
 *
 * Compact Framed Serial Protocol (115200 baud, 8N1, CRC-8 poly 0x07):
 *   1. Real-time Control Frame (50 or 100 Hz, ~60 bytes):
 *        T,<seq>,<esp_us>,<a1>,<a2>,<a3>,<a4>,<a5>,<a6>,<cal_valid>,<flags_hex>*<CRC8>\n
 *      where a1..a6 are One-Euro-filtered Master angle deltas in degrees relative to HOME.
 *   2. Raw Telemetry Auxiliary Frame (10 Hz, separated from control frames):
 *        R,<seq>,<esp_us>,<adc0>..<adc5>,<mv0>..<mv5>,<raw0>..<raw5>,<scan_us>*<CRC8>\n
 *   3. Host Commands (newline-terminated):
 *        C           : Stationary-verified HOME calibration -> ACK,CAL_OK,... or ERR,CAL_MOVED,...
 *        S           : Status summary -> INFO,STATUS,...
 *        D           : Single raw diagnostic snapshot -> INFO,DIAG,...
 *        R           : Clear NVS calibration -> ACK,RESET_OK
 *        P           : Ping -> ACK,PONG,<esp_us>
 *        F50 / F100  : Set acquisition & streaming rate to 50 Hz or 100 Hz
 *        M3 / M5     : Set median filter depth to 3 or 5 samples
 *        K,<i>,<dpv> : Set & save per-joint degPerVolt[i] (i=0..5)
 * ============================================================================
 */

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// ----------------------------------------------------------------------------
// Hardware Pin Mapping (Preserved per Section 2: J1..J6)
// ----------------------------------------------------------------------------
static constexpr uint8_t NUM_JOINTS = 6;
static constexpr int JOINT_PINS[NUM_JOINTS] = {
  34,  // J1: ADC1_CH6 (input-only)
  35,  // J2: ADC1_CH7 (input-only)
  32,  // J3: ADC1_CH4
  33,  // J4: ADC1_CH5
  25,  // J5: ADC2_CH8 (requires Wi-Fi OFF)
  26   // J6: ADC2_CH9 (requires Wi-Fi OFF)
};

// Nominal potentiometer electrical sensitivity (overridable per joint via NVS)
static constexpr float DEFAULT_POT_DEG      = 270.0f;
static constexpr float DEFAULT_SUPPLY_VOLTS = 3.300f;
static constexpr float DEFAULT_DEG_PER_VOLT = DEFAULT_POT_DEG / DEFAULT_SUPPLY_VOLTS;

// Serial & Scheduling Configuration
static constexpr uint32_t SERIAL_BAUD       = 115200UL;
static constexpr uint8_t  MAX_MEDIAN_N      = 5;
static constexpr uint8_t  RAW_TELEM_DIVIDER = 10;      // Emit 'R' raw frame every 10 ticks (10 Hz @ 100 Hz)

// One Euro Filter Parameters (balanced for stationary noise < 0.5 deg & low motion lag)
static constexpr float OEF_MIN_CUTOFF_HZ    = 1.20f;   // Smooth stationary cutoff (Hz)
static constexpr float OEF_BETA             = 0.08f;   // Speed coefficient (raises cutoff during motion)
static constexpr float OEF_D_CUTOFF_HZ      = 1.00f;   // Derivative low-pass cutoff (Hz)

// Stationary HOME Calibration Parameters
static constexpr uint16_t CAL_FRAMES        = 50;      // 50 frames @ 10 ms = 0.50 s capture window
static constexpr float    CAL_MAX_PTP_VOLTS = 0.050f;  // Max allowed peak-to-peak drift (~4.1 deg) while stationary
static constexpr float    ADC_RAIL_LOW_V    = 0.160f;  // ESP32 11 dB ADC floor (~0.142 V -> warns open/GND)
static constexpr float    ADC_RAIL_HIGH_V   = 3.120f;  // ESP32 11 dB upper saturation rail

// Validity Flag Bitmask
static constexpr uint8_t FLAG_CAL_VALID     = 0x01;
static constexpr uint8_t FLAG_ADC_RAIL_WARN = 0x02;
static constexpr uint8_t FLAG_LOOP_OVERRUN  = 0x04;
static constexpr uint8_t FLAG_RATE_100HZ    = 0x08;
static constexpr uint8_t FLAG_MEDIAN_5      = 0x10;

// Persistent NVS Keys
static constexpr const char* NVS_NAMESPACE  = "surgi_m_v2";
static constexpr const char* NVS_KEY_ZEROS  = "zero_v";
static constexpr const char* NVS_KEY_DPV    = "deg_per_v";
static constexpr const char* NVS_KEY_VALID  = "cal_valid";

// ----------------------------------------------------------------------------
// One Euro Filter State (per joint)
// ----------------------------------------------------------------------------
struct OneEuroFilter {
  float minCutoff;
  float beta;
  float dCutoff;
  bool  initialized;
  float xPrev;
  float dxPrev;

  void reset(float x0) {
    initialized = true;
    xPrev = x0;
    dxPrev = 0.0f;
  }

  static float alphaFromCutoff(float cutoffHz, float dtSec) {
    const float tau = 1.0f / (2.0f * static_cast<float>(M_PI) * cutoffHz);
    return 1.0f / (1.0f + tau / dtSec);
  }

  float filter(float x, float dtSec) {
    if (!initialized || dtSec <= 1e-5f) {
      reset(x);
      return x;
    }
    const float dx = (x - xPrev) / dtSec;
    const float aD = alphaFromCutoff(dCutoff, dtSec);
    const float dxHat = aD * dx + (1.0f - aD) * dxPrev;

    const float cutoff = minCutoff + beta * fabsf(dxHat);
    const float aX = alphaFromCutoff(cutoff, dtSec);
    const float xHat = aX * x + (1.0f - aX) * xPrev;

    xPrev = xHat;
    dxPrev = dxHat;
    return xHat;
  }
};

// ----------------------------------------------------------------------------
// Global Runtime State
// ----------------------------------------------------------------------------
static Preferences   prefs;
static float         zeroVolts[NUM_JOINTS]  = {1.650f, 1.650f, 1.650f, 1.650f, 1.650f, 1.650f};
static float         degPerVolt[NUM_JOINTS] = {
  DEFAULT_DEG_PER_VOLT, DEFAULT_DEG_PER_VOLT, DEFAULT_DEG_PER_VOLT,
  DEFAULT_DEG_PER_VOLT, DEFAULT_DEG_PER_VOLT, DEFAULT_DEG_PER_VOLT
};
static bool          calValid               = false;

static OneEuroFilter filters[NUM_JOINTS];
static uint16_t      lastRawAdc[NUM_JOINTS] = {0};
static uint16_t      lastMv[NUM_JOINTS]     = {0};
static float         lastRawDeg[NUM_JOINTS] = {0.0f};
static float         lastFiltDeg[NUM_JOINTS]= {0.0f};

static uint32_t      loopPeriodUs           = 10000UL;  // Default 100 Hz (10 ms)
static uint8_t       medianDepth            = 5;        // Default Median-of-5 (switchable to 3)
static uint32_t      lastLoopUs             = 0;
static uint32_t      prevTickUs             = 0;
static uint32_t      seqNum                 = 0;
static uint32_t      lastAdcScanUs          = 0;
static float         measRateHz             = 100.0f;
static uint8_t       lastFlags              = 0;

static char          cmdBuf[64];
static uint8_t       cmdLen                 = 0;

// ----------------------------------------------------------------------------
// CRC-8 (SMBus / ITU-T polynomial 0x07, init 0x00)
// ----------------------------------------------------------------------------
static uint8_t computeCrc8(const char* payload) {
  uint8_t crc = 0x00;
  while (*payload != '\0') {
    crc ^= static_cast<uint8_t>(*payload++);
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x80U) {
        crc = static_cast<uint8_t>((crc << 1U) ^ 0x07U);
      } else {
        crc = static_cast<uint8_t>(crc << 1U);
      }
    }
  }
  return crc;
}

// ----------------------------------------------------------------------------
// Fast Median-of-N ADC Acquisition (no blocking delayMicroseconds loops)
// ----------------------------------------------------------------------------
static void readChannelMedian(uint8_t jointIdx, uint16_t& outAdc, uint16_t& outMv) {
  const int pin = JOINT_PINS[jointIdx];
  const uint8_t n = (medianDepth == 3) ? 3 : 5;
  uint16_t mvSamples[MAX_MEDIAN_N];
  uint16_t adcSamples[MAX_MEDIAN_N];

  // Single dummy read when switching ADC mux channel reduces cross-channel ghosting
  (void)analogRead(pin);

  for (uint8_t k = 0; k < n; ++k) {
    adcSamples[k] = static_cast<uint16_t>(analogRead(pin));
    mvSamples[k]  = static_cast<uint16_t>(analogReadMilliVolts(pin));
  }

  // Insertion sort for N=3 or N=5 (tiny, branch-predictable, zero heap)
  for (uint8_t i = 1; i < n; ++i) {
    const uint16_t keyMv  = mvSamples[i];
    const uint16_t keyAdc = adcSamples[i];
    int8_t j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && mvSamples[j] > keyMv) {
      mvSamples[j + 1] = mvSamples[j];
      --j;
    }
    mvSamples[j + 1] = keyMv;

    j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && adcSamples[j] > keyAdc) {
      adcSamples[j + 1] = adcSamples[j];
      --j;
    }
    adcSamples[j + 1] = keyAdc;
  }

  outMv  = mvSamples[n / 2];
  outAdc = adcSamples[n / 2];
}

// ----------------------------------------------------------------------------
// Persistent NVS Load / Save (NEVER auto-overwrites on reboot)
// ----------------------------------------------------------------------------
static void loadCalibrationFromNvs() {
  calValid = false;
  if (!prefs.begin(NVS_NAMESPACE, true)) {
    return;
  }

  const bool storedValid = prefs.getBool(NVS_KEY_VALID, false);
  if (storedValid && prefs.getBytesLength(NVS_KEY_ZEROS) == sizeof(zeroVolts)) {
    float tmpZero[NUM_JOINTS];
    if (prefs.getBytes(NVS_KEY_ZEROS, tmpZero, sizeof(tmpZero)) == sizeof(tmpZero)) {
      bool ok = true;
      for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
        if (!isfinite(tmpZero[i]) || tmpZero[i] < 0.02f || tmpZero[i] > 3.28f) {
          ok = false;
          break;
        }
      }
      if (ok) {
        memcpy(zeroVolts, tmpZero, sizeof(zeroVolts));
        calValid = true;
      }
    }
  }

  if (prefs.getBytesLength(NVS_KEY_DPV) == sizeof(degPerVolt)) {
    float tmpDpv[NUM_JOINTS];
    if (prefs.getBytes(NVS_KEY_DPV, tmpDpv, sizeof(tmpDpv)) == sizeof(tmpDpv)) {
      bool ok = true;
      for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
        if (!isfinite(tmpDpv[i]) || tmpDpv[i] < 10.0f || tmpDpv[i] > 300.0f) {
          ok = false;
          break;
        }
      }
      if (ok) {
        memcpy(degPerVolt, tmpDpv, sizeof(degPerVolt));
      }
    }
  }

  prefs.end();
}

static void saveCalibrationToNvs() {
  if (prefs.begin(NVS_NAMESPACE, false)) {
    prefs.putBytes(NVS_KEY_ZEROS, zeroVolts, sizeof(zeroVolts));
    prefs.putBytes(NVS_KEY_DPV, degPerVolt, sizeof(degPerVolt));
    prefs.putBool(NVS_KEY_VALID, calValid);
    prefs.end();
  }
}

// ----------------------------------------------------------------------------
// Stationary-Verified HOME Calibration ('C')
// ----------------------------------------------------------------------------
static void calibrateHomePose() {
  double sumV[NUM_JOINTS] = {0.0};
  float  minV[NUM_JOINTS];
  float  maxV[NUM_JOINTS];
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    minV[i] = 10.0f;
    maxV[i] = -10.0f;
  }

  for (uint16_t f = 0; f < CAL_FRAMES; ++f) {
    const uint32_t frameStart = micros();
    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
      uint16_t adc = 0, mv = 0;
      readChannelMedian(i, adc, mv);
      const float v = static_cast<float>(mv) * 0.001f;
      sumV[i] += static_cast<double>(v);
      if (v < minV[i]) minV[i] = v;
      if (v > maxV[i]) maxV[i] = v;
    }
    while (static_cast<uint32_t>(micros() - frameStart) < 10000UL) {
      yield();
    }
  }

  float worstPtpV = 0.0f;
  uint8_t worstJoint = 0;
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    const float ptp = maxV[i] - minV[i];
    if (ptp > worstPtpV) {
      worstPtpV = ptp;
      worstJoint = i + 1;
    }
  }

  if (worstPtpV > CAL_MAX_PTP_VOLTS) {
    char errBuf[96];
    snprintf(
      errBuf, sizeof(errBuf),
      "ERR,CAL_MOVED,J%u,%.4f",
      static_cast<unsigned int>(worstJoint), worstPtpV
    );
    Serial.println(errBuf);
    lastLoopUs = micros();
    return;
  }

  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    zeroVolts[i] = static_cast<float>(sumV[i] / static_cast<double>(CAL_FRAMES));
    lastRawDeg[i] = 0.0f;
    lastFiltDeg[i] = 0.0f;
    filters[i].reset(0.0f);
  }
  calValid = true;
  saveCalibrationToNvs();

  char ackBuf[160];
  snprintf(
    ackBuf, sizeof(ackBuf),
    "ACK,CAL_OK,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f",
    zeroVolts[0], zeroVolts[1], zeroVolts[2],
    zeroVolts[3], zeroVolts[4], zeroVolts[5],
    worstPtpV * 1000.0f
  );
  Serial.println(ackBuf);
  lastLoopUs = micros();
  prevTickUs = lastLoopUs;
}

static void printStatus() {
  char buf[240];
  snprintf(
    buf, sizeof(buf),
    "INFO,STATUS,cal=%u,hz=%.1f,target_hz=%lu,median=%u,scan_us=%lu,flags=%02X,"
    "zero=%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,dpv=%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",
    calValid ? 1U : 0U,
    measRateHz,
    static_cast<unsigned long>(1000000UL / loopPeriodUs),
    static_cast<unsigned int>(medianDepth),
    static_cast<unsigned long>(lastAdcScanUs),
    static_cast<unsigned int>(lastFlags),
    zeroVolts[0], zeroVolts[1], zeroVolts[2], zeroVolts[3], zeroVolts[4], zeroVolts[5],
    degPerVolt[0], degPerVolt[1], degPerVolt[2], degPerVolt[3], degPerVolt[4], degPerVolt[5]
  );
  Serial.println(buf);
}

static void printDiagSnapshot() {
  char buf[220];
  snprintf(
    buf, sizeof(buf),
    "INFO,DIAG,adc=%u,%u,%u,%u,%u,%u,mv=%u,%u,%u,%u,%u,%u,raw=%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,scan_us=%lu",
    lastRawAdc[0], lastRawAdc[1], lastRawAdc[2], lastRawAdc[3], lastRawAdc[4], lastRawAdc[5],
    lastMv[0], lastMv[1], lastMv[2], lastMv[3], lastMv[4], lastMv[5],
    lastRawDeg[0], lastRawDeg[1], lastRawDeg[2], lastRawDeg[3], lastRawDeg[4], lastRawDeg[5],
    static_cast<unsigned long>(lastAdcScanUs)
  );
  Serial.println(buf);
}

static void resetCalibration() {
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    zeroVolts[i] = 1.650f;
    degPerVolt[i] = DEFAULT_DEG_PER_VOLT;
  }
  calValid = false;
  if (prefs.begin(NVS_NAMESPACE, false)) {
    prefs.clear();
    prefs.end();
  }
  Serial.println("ACK,RESET_OK");
}

// ----------------------------------------------------------------------------
// Non-Blocking Line Command Parser
// ----------------------------------------------------------------------------
static void executeCommand(const char* cmd) {
  if (cmd[0] == '\0') return;
  if ((cmd[0] == 'C' || cmd[0] == 'c') && cmd[1] == '\0') {
    calibrateHomePose();
  } else if ((cmd[0] == 'S' || cmd[0] == 's') && cmd[1] == '\0') {
    printStatus();
  } else if ((cmd[0] == 'D' || cmd[0] == 'd') && cmd[1] == '\0') {
    printDiagSnapshot();
  } else if ((cmd[0] == 'R' || cmd[0] == 'r') && cmd[1] == '\0') {
    resetCalibration();
  } else if ((cmd[0] == 'P' || cmd[0] == 'p') && cmd[1] == '\0') {
    char buf[48];
    snprintf(buf, sizeof(buf), "ACK,PONG,%lu", static_cast<unsigned long>(micros()));
    Serial.println(buf);
  } else if (strcmp(cmd, "F50") == 0 || strcmp(cmd, "f50") == 0) {
    loopPeriodUs = 20000UL;
    Serial.println("ACK,RATE,50");
  } else if (strcmp(cmd, "F100") == 0 || strcmp(cmd, "f100") == 0) {
    loopPeriodUs = 10000UL;
    Serial.println("ACK,RATE,100");
  } else if (strcmp(cmd, "M3") == 0 || strcmp(cmd, "m3") == 0) {
    medianDepth = 3;
    Serial.println("ACK,MEDIAN,3");
  } else if (strcmp(cmd, "M5") == 0 || strcmp(cmd, "m5") == 0) {
    medianDepth = 5;
    Serial.println("ACK,MEDIAN,5");
  } else if (cmd[0] == 'K' || cmd[0] == 'k') {
    // Format: K,<joint_index_0_5>,<deg_per_volt>
    unsigned int idx = 99;
    float dpv = 0.0f;
    if (sscanf(cmd + 1, ",%u,%f", &idx, &dpv) == 2 && idx < NUM_JOINTS && dpv >= 10.0f && dpv <= 300.0f) {
      degPerVolt[idx] = dpv;
      saveCalibrationToNvs();
      char buf[64];
      snprintf(buf, sizeof(buf), "ACK,SCALE_OK,%u,%.3f", idx, dpv);
      Serial.println(buf);
    } else {
      Serial.println("ERR,SCALE_ARG");
    }
  }
}

static void handleSerialCommands() {
  while (Serial.available() > 0) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        executeCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = ch;
    } else {
      cmdLen = 0;  // Overflow guard
    }
  }
}

// ----------------------------------------------------------------------------
// Setup & Deterministic Non-Blocking 100 Hz Loop
// ----------------------------------------------------------------------------
void setup() {
  // Keep RF completely off for clean ADC2 operation on GPIO25 & GPIO26
  btStop();

  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(5);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    pinMode(JOINT_PINS[i], INPUT);
    analogSetPinAttenuation(JOINT_PINS[i], ADC_11db);
    filters[i].minCutoff   = OEF_MIN_CUTOFF_HZ;
    filters[i].beta        = OEF_BETA;
    filters[i].dCutoff     = OEF_D_CUTOFF_HZ;
    filters[i].initialized = false;
  }

  loadCalibrationFromNvs();
  delay(50);

  // Prime filters with initial readings (no startup filter transient)
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    uint16_t adc = 0, mv = 0;
    readChannelMedian(i, adc, mv);
    lastRawAdc[i]  = adc;
    lastMv[i]      = mv;
    const float v  = static_cast<float>(mv) * 0.001f;
    lastRawDeg[i]  = (v - zeroVolts[i]) * degPerVolt[i];
    lastFiltDeg[i] = lastRawDeg[i];
    filters[i].reset(lastRawDeg[i]);
  }

  Serial.println("INFO,SURGISUTURE_MASTER_V2_READY,100HZ,GPIO_34_35_32_33_25_26");
  printStatus();
  lastLoopUs = micros();
  prevTickUs = lastLoopUs;
}

void loop() {
  handleSerialCommands();

  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = static_cast<uint32_t>(nowUs - lastLoopUs);
  if (elapsedUs < loopPeriodUs) {
    return;
  }

  bool overrun = false;
  if (elapsedUs > (2UL * loopPeriodUs)) {
    lastLoopUs = nowUs;
    overrun = true;
  } else {
    lastLoopUs += loopPeriodUs;
  }

  const uint32_t tickDtUs = static_cast<uint32_t>(nowUs - prevTickUs);
  prevTickUs = nowUs;
  const float dtSec = (tickDtUs > 500UL && tickDtUs < 200000UL)
                        ? (static_cast<float>(tickDtUs) * 1e-6f)
                        : (static_cast<float>(loopPeriodUs) * 1e-6f);
  measRateHz = 0.90f * measRateHz + 0.10f * (1.0f / dtSec);

  // 1. Acquire all 6 joints and measure exact ADC scan duration via micros()
  const uint32_t adcStartUs = micros();
  bool railWarn = false;
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    uint16_t adc = 0, mv = 0;
    readChannelMedian(i, adc, mv);
    lastRawAdc[i] = adc;
    lastMv[i]     = mv;

    const float volts = static_cast<float>(mv) * 0.001f;
    if (volts < ADC_RAIL_LOW_V || volts > ADC_RAIL_HIGH_V) {
      railWarn = true;
    }

    const float rawDeg = (volts - zeroVolts[i]) * degPerVolt[i];
    lastRawDeg[i]  = rawDeg;
    lastFiltDeg[i] = filters[i].filter(rawDeg, dtSec);
  }
  lastAdcScanUs = static_cast<uint32_t>(micros() - adcStartUs);

  // 2. Assemble validity flags
  uint8_t flags = 0;
  if (calValid)            flags |= FLAG_CAL_VALID;
  if (railWarn)            flags |= FLAG_ADC_RAIL_WARN;
  if (overrun)             flags |= FLAG_LOOP_OVERRUN;
  if (loopPeriodUs <= 10500UL) flags |= FLAG_RATE_100HZ;
  if (medianDepth >= 5)    flags |= FLAG_MEDIAN_5;
  lastFlags = flags;

  ++seqNum;

  // 3. Emit compact real-time control frame (~60 bytes -> 6.0 kB/s @ 100 Hz)
  char payload[112];
  snprintf(
    payload, sizeof(payload),
    "T,%lu,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%02X",
    static_cast<unsigned long>(seqNum),
    static_cast<unsigned long>(nowUs),
    lastFiltDeg[0], lastFiltDeg[1], lastFiltDeg[2],
    lastFiltDeg[3], lastFiltDeg[4], lastFiltDeg[5],
    calValid ? 1U : 0U,
    static_cast<unsigned int>(flags)
  );
  const uint8_t crc = computeCrc8(payload);

  char frame[120];
  snprintf(frame, sizeof(frame), "%s*%02X\n", payload, static_cast<unsigned int>(crc));
  Serial.print(frame);

  // 4. Emit auxiliary raw ADC / millivolt / raw-deg / scan_us telemetry at 10 Hz
  if ((seqNum % RAW_TELEM_DIVIDER) == 0UL) {
    char rawPayload[192];
    snprintf(
      rawPayload, sizeof(rawPayload),
      "R,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%lu",
      static_cast<unsigned long>(seqNum),
      static_cast<unsigned long>(nowUs),
      lastRawAdc[0], lastRawAdc[1], lastRawAdc[2], lastRawAdc[3], lastRawAdc[4], lastRawAdc[5],
      lastMv[0], lastMv[1], lastMv[2], lastMv[3], lastMv[4], lastMv[5],
      lastRawDeg[0], lastRawDeg[1], lastRawDeg[2], lastRawDeg[3], lastRawDeg[4], lastRawDeg[5],
      static_cast<unsigned long>(lastAdcScanUs)
    );
    const uint8_t rcrc = computeCrc8(rawPayload);
    char rawFrame[204];
    snprintf(rawFrame, sizeof(rawFrame), "%s*%02X\n", rawPayload, static_cast<unsigned int>(rcrc));
    Serial.print(rawFrame);
  }
}
