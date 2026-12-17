/*
 * ============================================================================
 * SURGISUTURE AI — Physical 4-DOF Master Arm Firmware (ESP32-WROOM)
 * File: firmware/ESP32_Master_4DOF/ESP32_Master_4DOF.ino
 * ============================================================================
 *
 * Purpose:
 *   Reads the 4 active Master arm potentiometers (J1, J2, J3, J6) using 12-bit
 *   factory-calibrated millivolt acquisition, adaptive One Euro filtering,
 *   ADC rail-saturation detection, non-blocking stationary-verified HOME
 *   capture, and CRC16-CCITT framed serial streaming at 50 Hz (115200 baud).
 *
 * Operator-Verified 4-DOF Hardware Pin Mapping (2026-12-16):
 *   - J1 (joint_1, Base Yaw):          GPIO34 (ADC1_CH6, input-only)
 *   - J2 (joint_2, Shoulder Pitch):    GPIO35 (ADC1_CH7, input-only)
 *   - J3 (joint_3, Elbow Pitch):       GPIO32 (ADC1_CH4)
 *   - J6 (joint_6, End-Effector Roll): GPIO25 (ADC2_CH8 — Wi-Fi/BT strictly OFF!)
 *   - Removed joints J4 (GPIO33) and J5: permanently disabled.
 *   - Gripper: kept separate (not counted as an arm positioning DOF).
 *
 * Preserved Safety & Signal Processing Architecture (from M3DOF_2.0.0):
 *   - Fast Median-of-5 spike rejection per joint (zero heap allocation).
 *   - Adaptive One Euro filter per joint (low rest noise, minimal motion lag).
 *   - Non-blocking stationary-verified HOME capture (500 ms, worst ptp <= 50 mV).
 *   - Explicit arm-lock ($SET_ARM_LOCK) blocking HOME/scale edits while armed.
 *   - Explicit ADC saturation/open-circuit detection (0.160..3.120 V).
 *   - Dedicated NVS namespace ("surgi_m4_v1") so historical 3-DOF cal is untouched.
 *   - Never auto-overwrites permanent NVS HOME calibration on reboot.
 * ============================================================================
 */

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace
{

// ----------------------------------------------------------------------------
// Hardware & Acquisition Constants (Canonical Order: J1, J2, J3, J6)
// ----------------------------------------------------------------------------
constexpr const char* kFwVersion       = "M4DOF_2.0.0";
constexpr uint8_t     kNumJoints       = 4;
constexpr int         kJointPins[kNumJoints] = {
  34,  // J1: ADC1_CH6 (input-only)
  35,  // J2: ADC1_CH7 (input-only)
  32,  // J3: ADC1_CH4
  25   // J6: ADC2_CH8 (requires Wi-Fi/BT OFF; operator verified 2026-12-16)
};

constexpr uint32_t kSerialBaud         = 115200UL;
constexpr uint32_t kDefaultPeriodUs    = 20000UL;  // 50 Hz default
constexpr uint8_t  kMedianSamples      = 5;
constexpr uint32_t kStatusPeriodMs     = 500UL;    // 2 Hz HARDWARE_STATUS

// Nominal potentiometer electrical sensitivity (overridable per joint in NVS)
constexpr float kDefaultPotDeg         = 270.0f;
constexpr float kDefaultSupplyV        = 3.300f;
constexpr float kDefaultDegPerVolt     = kDefaultPotDeg / kDefaultSupplyV;

// ADC electrical validity window (ESP32 11 dB attenuation practical linear range)
constexpr float kAdcValidMinV          = 0.160f;
constexpr float kAdcValidMaxV          = 3.120f;

// Adaptive One Euro Filter (low-latency tuned for physical Slave with own ramp)
constexpr float kOefMinCutoffHz        = 1.50f;
constexpr float kOefBeta               = 0.08f;
constexpr float kOefDCutoffHz          = 1.00f;

// Non-blocking HOME capture parameters (25 ticks @ 50 Hz = 500 ms)
constexpr uint16_t kHomeCaptureTicks   = 25;
constexpr float    kHomeMaxPtpVolts    = 0.050f;

// Flags bitmask in $MASTER_STATE
constexpr uint8_t kFlagCalValid        = 0x01;
constexpr uint8_t kFlagSatWarn         = 0x02;
constexpr uint8_t kFlagLoopOverrun     = 0x04;
constexpr uint8_t kFlagArmLocked       = 0x08;
constexpr uint8_t kFlagCaptureBusy     = 0x10;

// Persistent NVS keys (versioned namespace for 4-DOF so 3-DOF NVS is never corrupted)
constexpr const char* kNvsNamespace    = "surgi_m4_v1";
constexpr const char* kNvsKeyZeroV     = "zero_v";
constexpr const char* kNvsKeyDpv       = "deg_per_v";
constexpr const char* kNvsKeyValid     = "cal_valid";

// ----------------------------------------------------------------------------
// Adaptive One Euro Filter (per joint)
// ----------------------------------------------------------------------------
struct OneEuroFilter
{
  float minCutoff{kOefMinCutoffHz};
  float beta{kOefBeta};
  float dCutoff{kOefDCutoffHz};
  bool  initialized{false};
  float xPrev{0.0f};
  float dxPrev{0.0f};

  void reset(float x0)
  {
    initialized = true;
    xPrev = x0;
    dxPrev = 0.0f;
  }

  static float alphaFromCutoff(float cutoffHz, float dtSec)
  {
    const float tau = 1.0f / (2.0f * static_cast<float>(M_PI) * cutoffHz);
    return 1.0f / (1.0f + tau / dtSec);
  }

  float filter(float x, float dtSec)
  {
    if (!initialized || dtSec <= 1e-5f) {
      reset(x);
      return x;
    }
    const float dx    = (x - xPrev) / dtSec;
    const float aD    = alphaFromCutoff(dCutoff, dtSec);
    const float dxHat = aD * dx + (1.0f - aD) * dxPrev;

    const float cutoff = minCutoff + beta * fabsf(dxHat);
    const float aX     = alphaFromCutoff(cutoff, dtSec);
    const float xHat   = aX * x + (1.0f - aX) * xPrev;

    xPrev = xHat;
    dxPrev = dxHat;
    return xHat;
  }
};

// ----------------------------------------------------------------------------
// Non-Blocking HOME Capture State
// ----------------------------------------------------------------------------
struct HomeCaptureCtx
{
  bool     active{false};
  uint32_t reqSeq{0};
  uint16_t count{0};
  double   sumV[kNumJoints]{0.0, 0.0, 0.0, 0.0};
  float    minV[kNumJoints]{10.0f, 10.0f, 10.0f, 10.0f};
  float    maxV[kNumJoints]{-10.0f, -10.0f, -10.0f, -10.0f};
  uint8_t  satSeenMask{0};
};

// ----------------------------------------------------------------------------
// Global Runtime State
// ----------------------------------------------------------------------------
Preferences    gPrefs;
float          gZeroVolts[kNumJoints]  = {1.650f, 1.650f, 1.650f, 1.650f};
float          gDegPerVolt[kNumJoints] = {
  kDefaultDegPerVolt, kDefaultDegPerVolt, kDefaultDegPerVolt, kDefaultDegPerVolt
};
bool           gCalValid               = false;
bool           gArmLocked              = false;  // True while Slave is armed/teleoperating

OneEuroFilter  gFilters[kNumJoints];
uint16_t       gLastAdc[kNumJoints]    = {0, 0, 0, 0};
uint16_t       gLastMv[kNumJoints]     = {0, 0, 0, 0};
float          gLastFiltDeg[kNumJoints]= {0.0f, 0.0f, 0.0f, 0.0f};
uint8_t        gSatMask                = 0;
uint8_t        gFlags                  = 0;

HomeCaptureCtx gHomeCap;

uint32_t       gLoopPeriodUs           = kDefaultPeriodUs;
uint32_t       gLastLoopUs             = 0;
uint32_t       gPrevTickUs             = 0;
uint32_t       gLastStatusMs           = 0;
uint32_t       gSeqNum                 = 0;
uint32_t       gCrcErrors              = 0;
float          gMeasRateHz             = 50.0f;

constexpr size_t kLineBufSize          = 180;
char           gLineBuf[kLineBufSize];
size_t         gLineLen                = 0;

// ----------------------------------------------------------------------------
// CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF)
// ----------------------------------------------------------------------------
uint16_t computeCrc16(const uint8_t* data, size_t len)
{
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8U;
    for (uint8_t b = 0; b < 8; ++b) {
      if ((crc & 0x8000U) != 0U) {
        crc = static_cast<uint16_t>((crc << 1U) ^ 0x1021U);
      } else {
        crc = static_cast<uint16_t>(crc << 1U);
      }
    }
  }
  return crc;
}

void sendFramed(const char* payload)
{
  const size_t len = strlen(payload);
  const uint16_t crc = computeCrc16(reinterpret_cast<const uint8_t*>(payload), len);
  char frame[256];
  const int n = snprintf(frame, sizeof(frame), "$%s*%04X\n", payload, static_cast<unsigned int>(crc));
  if (n > 0 && static_cast<size_t>(n) < sizeof(frame)) {
    Serial.write(reinterpret_cast<const uint8_t*>(frame), static_cast<size_t>(n));
  }
}

// ----------------------------------------------------------------------------
// Fast Median-of-5 ADC Acquisition (12-bit + factory eFuse millivolts)
// ----------------------------------------------------------------------------
void readJointMedian(uint8_t j, uint16_t& outAdc, uint16_t& outMv)
{
  const int pin = kJointPins[j];
  uint16_t adcS[kMedianSamples];
  uint16_t mvS[kMedianSamples];

  // Single dummy read clears mux ghosting across ADC1/ADC2 switches
  (void)analogRead(pin);

  for (uint8_t k = 0; k < kMedianSamples; ++k) {
    adcS[k] = static_cast<uint16_t>(analogRead(pin));
    mvS[k]  = static_cast<uint16_t>(analogReadMilliVolts(pin));
  }

  // Insertion sort (N=5, zero heap)
  for (uint8_t i = 1; i < kMedianSamples; ++i) {
    const uint16_t kMv = mvS[i];
    int8_t p = static_cast<int8_t>(i) - 1;
    while (p >= 0 && mvS[p] > kMv) {
      mvS[p + 1] = mvS[p];
      --p;
    }
    mvS[p + 1] = kMv;

    const uint16_t kAdc = adcS[i];
    p = static_cast<int8_t>(i) - 1;
    while (p >= 0 && adcS[p] > kAdc) {
      adcS[p + 1] = adcS[p];
      --p;
    }
    adcS[p + 1] = kAdc;
  }

  outAdc = adcS[kMedianSamples / 2];
  outMv  = mvS[kMedianSamples / 2];
}

// ----------------------------------------------------------------------------
// Persistent NVS Load / Save (NEVER auto-overwritten on boot)
// ----------------------------------------------------------------------------
void loadCalibrationFromNvs()
{
  gCalValid = false;
  if (!gPrefs.begin(kNvsNamespace, true)) {
    return;
  }

  const bool storedValid = gPrefs.getBool(kNvsKeyValid, false);
  if (storedValid && gPrefs.getBytesLength(kNvsKeyZeroV) == sizeof(gZeroVolts)) {
    float tmpZ[kNumJoints];
    if (gPrefs.getBytes(kNvsKeyZeroV, tmpZ, sizeof(tmpZ)) == sizeof(tmpZ)) {
      bool ok = true;
      for (uint8_t i = 0; i < kNumJoints; ++i) {
        if (!isfinite(tmpZ[i]) || tmpZ[i] < kAdcValidMinV || tmpZ[i] > kAdcValidMaxV) {
          ok = false;
          break;
        }
      }
      if (ok) {
        memcpy(gZeroVolts, tmpZ, sizeof(gZeroVolts));
        gCalValid = true;
      }
    }
  }

  if (gPrefs.getBytesLength(kNvsKeyDpv) == sizeof(gDegPerVolt)) {
    float tmpD[kNumJoints];
    if (gPrefs.getBytes(kNvsKeyDpv, tmpD, sizeof(tmpD)) == sizeof(tmpD)) {
      bool ok = true;
      for (uint8_t i = 0; i < kNumJoints; ++i) {
        if (!isfinite(tmpD[i]) || tmpD[i] < 10.0f || tmpD[i] > 300.0f) {
          ok = false;
          break;
        }
      }
      if (ok) {
        memcpy(gDegPerVolt, tmpD, sizeof(gDegPerVolt));
      }
    }
  }

  gPrefs.end();
}

void saveCalibrationToNvs()
{
  if (gPrefs.begin(kNvsNamespace, false)) {
    gPrefs.putBytes(kNvsKeyZeroV, gZeroVolts, sizeof(gZeroVolts));
    gPrefs.putBytes(kNvsKeyDpv, gDegPerVolt, sizeof(gDegPerVolt));
    gPrefs.putBool(kNvsKeyValid, gCalValid);
    gPrefs.end();
  }
}

// ----------------------------------------------------------------------------
// Outgoing Protocol Frames (Canonical 4-DOF Order: J1, J2, J3, J6)
// ----------------------------------------------------------------------------
void sendHardwareStatus()
{
  // state_id: 2=DISARMED/READY, 4=CALIBRATION
  const uint8_t stateId = gHomeCap.active ? 4U : 2U;
  char payload[160];
  snprintf(
    payload, sizeof(payload),
    "HARDWARE_STATUS,MASTER,%s,%lu,%u,%u,%02X,%02X,%.1f,%lu",
    kFwVersion,
    static_cast<unsigned long>(gSeqNum),
    static_cast<unsigned int>(stateId),
    gCalValid ? 1U : 0U,
    static_cast<unsigned int>(gSatMask),
    static_cast<unsigned int>(gFlags),
    gMeasRateHz,
    static_cast<unsigned long>(gCrcErrors));
  sendFramed(payload);
}

void sendCalibrationStatus()
{
  char payload[192];
  snprintf(
    payload, sizeof(payload),
    "CALIBRATION_STATUS,MASTER,%u,%u,%u,%u,%u,%.3f,%.3f,%.3f,%.3f",
    gCalValid ? 1U : 0U,
    static_cast<unsigned int>(lroundf(gZeroVolts[0] * 1000.0f)),
    static_cast<unsigned int>(lroundf(gZeroVolts[1] * 1000.0f)),
    static_cast<unsigned int>(lroundf(gZeroVolts[2] * 1000.0f)),
    static_cast<unsigned int>(lroundf(gZeroVolts[3] * 1000.0f)),
    gDegPerVolt[0], gDegPerVolt[1], gDegPerVolt[2], gDegPerVolt[3]);
  sendFramed(payload);
}

void sendFault(uint32_t seq, const char* code)
{
  char payload[96];
  snprintf(
    payload, sizeof(payload),
    "FAULT,MASTER,%lu,%s",
    static_cast<unsigned long>(seq),
    code);
  sendFramed(payload);
}

void sendMasterState(uint32_t nowUs)
{
  // 18 CSV fields: MASTER_STATE,seq,esp_us,d1,d2,d3,d6,mv1,mv2,mv3,mv6,adc1,adc2,adc3,adc6,cal_valid,sat_mask,flags
  char payload[220];
  snprintf(
    payload, sizeof(payload),
    "MASTER_STATE,%lu,%lu,%.2f,%.2f,%.2f,%.2f,%u,%u,%u,%u,%u,%u,%u,%u,%u,%02X,%02X",
    static_cast<unsigned long>(gSeqNum),
    static_cast<unsigned long>(nowUs),
    gLastFiltDeg[0], gLastFiltDeg[1], gLastFiltDeg[2], gLastFiltDeg[3],
    static_cast<unsigned int>(gLastMv[0]),
    static_cast<unsigned int>(gLastMv[1]),
    static_cast<unsigned int>(gLastMv[2]),
    static_cast<unsigned int>(gLastMv[3]),
    static_cast<unsigned int>(gLastAdc[0]),
    static_cast<unsigned int>(gLastAdc[1]),
    static_cast<unsigned int>(gLastAdc[2]),
    static_cast<unsigned int>(gLastAdc[3]),
    gCalValid ? 1U : 0U,
    static_cast<unsigned int>(gSatMask),
    static_cast<unsigned int>(gFlags));
  sendFramed(payload);
}

// ----------------------------------------------------------------------------
// Non-Blocking HOME Capture Lifecycle
// ----------------------------------------------------------------------------
void startHomeCapture(uint32_t reqSeq)
{
  if (gArmLocked) {
    sendFault(reqSeq, "CAL_REJECTED_ARM_LOCKED");
    return;
  }
  gHomeCap.active = true;
  gHomeCap.reqSeq = reqSeq;
  gHomeCap.count  = 0;
  gHomeCap.satSeenMask = 0;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    gHomeCap.sumV[i] = 0.0;
    gHomeCap.minV[i] = 10.0f;
    gHomeCap.maxV[i] = -10.0f;
  }
}

void stepHomeCapture(const float volts[kNumJoints], uint8_t satMask)
{
  if (!gHomeCap.active) {
    return;
  }
  if (gArmLocked) {
    gHomeCap.active = false;
    sendFault(gHomeCap.reqSeq, "CAL_ABORTED_ARM_LOCKED");
    return;
  }

  gHomeCap.satSeenMask |= satMask;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    gHomeCap.sumV[i] += static_cast<double>(volts[i]);
    if (volts[i] < gHomeCap.minV[i]) gHomeCap.minV[i] = volts[i];
    if (volts[i] > gHomeCap.maxV[i]) gHomeCap.maxV[i] = volts[i];
  }
  ++gHomeCap.count;

  if (gHomeCap.count < kHomeCaptureTicks) {
    return;
  }

  gHomeCap.active = false;

  if (gHomeCap.satSeenMask != 0U) {
    sendFault(gHomeCap.reqSeq, "CAL_REJECTED_ADC_SATURATED");
    return;
  }

  float worstPtp = 0.0f;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    const float ptp = gHomeCap.maxV[i] - gHomeCap.minV[i];
    if (ptp > worstPtp) worstPtp = ptp;
  }

  if (worstPtp > kHomeMaxPtpVolts) {
    sendFault(gHomeCap.reqSeq, "CAL_REJECTED_UNSTABLE");
    return;
  }

  for (uint8_t i = 0; i < kNumJoints; ++i) {
    gZeroVolts[i]   = static_cast<float>(gHomeCap.sumV[i] / static_cast<double>(gHomeCap.count));
    gLastFiltDeg[i] = 0.0f;
    gFilters[i].reset(0.0f);
  }
  gCalValid = true;
  saveCalibrationToNvs();
  sendCalibrationStatus();
}

// ----------------------------------------------------------------------------
// Non-Blocking CRC16 Command Parser
// ----------------------------------------------------------------------------
bool parseU32(const char* tok, uint32_t& out)
{
  if (tok == nullptr || *tok == '\0') return false;
  char* end = nullptr;
  const unsigned long v = strtoul(tok, &end, 10);
  if (end == tok || *end != '\0') return false;
  out = static_cast<uint32_t>(v);
  return true;
}

bool parseFloat(const char* tok, float& out)
{
  if (tok == nullptr || *tok == '\0') return false;
  char* end = nullptr;
  const float v = strtof(tok, &end);
  if (end == tok || *end != '\0' || !isfinite(v)) return false;
  out = v;
  return true;
}

void handleFramedLine(char* line)
{
  const size_t len = strlen(line);
  if (len < 8 || line[0] != '$') {
    ++gCrcErrors;
    return;
  }

  char* star = strrchr(line, '*');
  if (star == nullptr || strlen(star + 1) != 4) {
    ++gCrcErrors;
    return;
  }

  char* crcEnd = nullptr;
  const unsigned long rxCrc = strtoul(star + 1, &crcEnd, 16);
  if (crcEnd != (star + 5) || rxCrc > 0xFFFFUL) {
    ++gCrcErrors;
    return;
  }

  *star = '\0';
  char* body = line + 1;
  const uint16_t expCrc = computeCrc16(reinterpret_cast<const uint8_t*>(body), strlen(body));
  if (static_cast<uint16_t>(rxCrc) != expCrc) {
    ++gCrcErrors;
    return;
  }

  char* saveptr = nullptr;
  char* cmd = strtok_r(body, ",", &saveptr);
  if (cmd == nullptr) {
    ++gCrcErrors;
    return;
  }

  if (strcmp(cmd, "ID_REQ") == 0) {
    sendHardwareStatus();
    sendCalibrationStatus();
  } else if (strcmp(cmd, "HEARTBEAT") == 0) {
    uint32_t seq = 0;
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), seq);
    char payload[64];
    snprintf(payload, sizeof(payload), "HEARTBEAT,MASTER,%lu,%lu",
             static_cast<unsigned long>(seq), static_cast<unsigned long>(millis()));
    sendFramed(payload);
  } else if (strcmp(cmd, "CAPTURE_HOME") == 0) {
    uint32_t seq = 0;
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), seq);
    startHomeCapture(seq);
  } else if (strcmp(cmd, "CALIBRATION_STATUS") == 0) {
    sendCalibrationStatus();
  } else if (strcmp(cmd, "SET_ARM_LOCK") == 0) {
    uint32_t seq = 0, locked = 0;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), locked)) {
      gArmLocked = (locked != 0U);
      sendHardwareStatus();
    }
  } else if (strcmp(cmd, "SET_SCALE") == 0) {
    uint32_t seq = 0, jIdx = 0;
    float dpv = 0.0f;
    if (gArmLocked) {
      sendFault(0, "SCALE_REJECTED_ARM_LOCKED");
    } else if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
               parseU32(strtok_r(nullptr, ",", &saveptr), jIdx) &&
               parseFloat(strtok_r(nullptr, ",", &saveptr), dpv) &&
               jIdx < kNumJoints && dpv >= 10.0f && dpv <= 300.0f) {
      gDegPerVolt[jIdx] = dpv;
      saveCalibrationToNvs();
      sendCalibrationStatus();
    } else {
      sendFault(seq, "SCALE_BAD_ARGS");
    }
  } else if (strcmp(cmd, "RESET_CAL") == 0) {
    uint32_t seq = 0;
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), seq);
    if (gArmLocked) {
      sendFault(seq, "RESET_REJECTED_ARM_LOCKED");
    } else {
      gCalValid = false;
      for (uint8_t i = 0; i < kNumJoints; ++i) {
        gZeroVolts[i] = 1.650f;
        gDegPerVolt[i] = kDefaultDegPerVolt;
      }
      if (gPrefs.begin(kNvsNamespace, false)) {
        gPrefs.clear();
        gPrefs.end();
      }
      sendCalibrationStatus();
    }
  } else if (strcmp(cmd, "SET_RATE") == 0) {
    uint32_t seq = 0, hz = 50;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), hz) &&
        (hz == 50U || hz == 100U)) {
      gLoopPeriodUs = 1000000UL / hz;
      sendHardwareStatus();
    }
  }
}

void pollSerial()
{
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      gLineBuf[gLineLen] = '\0';
      if (gLineLen > 0) {
        handleFramedLine(gLineBuf);
      }
      gLineLen = 0;
    } else if (gLineLen + 1 < kLineBufSize) {
      gLineBuf[gLineLen++] = c;
    } else {
      gLineLen = 0;
      ++gCrcErrors;
    }
  }
}

}  // namespace

// ----------------------------------------------------------------------------
// Arduino Setup & Main Loop
// ----------------------------------------------------------------------------
void setup()
{
  // Mandatory: keep Bluetooth/Wi-Fi OFF so ADC2_CH8 (GPIO25 / J6) works cleanly
  btStop();

  Serial.begin(kSerialBaud);
  Serial.setTimeout(2);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    pinMode(kJointPins[i], INPUT);
    analogSetPinAttenuation(kJointPins[i], ADC_11db);
    gFilters[i].initialized = false;
  }

  loadCalibrationFromNvs();
  delay(30);

  // Prime filters with initial readings (zero startup transient)
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    uint16_t adc = 0, mv = 0;
    readJointMedian(i, adc, mv);
    gLastAdc[i] = adc;
    gLastMv[i]  = mv;
    const float v = static_cast<float>(mv) * 0.001f;
    const float deg = (v - gZeroVolts[i]) * gDegPerVolt[i];
    gLastFiltDeg[i] = deg;
    gFilters[i].reset(deg);
  }

  gLastLoopUs   = micros();
  gPrevTickUs   = gLastLoopUs;
  gLastStatusMs = millis();

  sendHardwareStatus();
  sendCalibrationStatus();
}

void loop()
{
  pollSerial();

  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = static_cast<uint32_t>(nowUs - gLastLoopUs);
  if (elapsedUs < gLoopPeriodUs) {
    return;
  }

  bool overrun = false;
  if (elapsedUs > (2UL * gLoopPeriodUs)) {
    gLastLoopUs = nowUs;
    overrun = true;
  } else {
    gLastLoopUs += gLoopPeriodUs;
  }

  const uint32_t dtUs = static_cast<uint32_t>(nowUs - gPrevTickUs);
  gPrevTickUs = nowUs;
  const float dtSec = (dtUs > 1000UL && dtUs < 200000UL)
                        ? (static_cast<float>(dtUs) * 1e-6f)
                        : (static_cast<float>(gLoopPeriodUs) * 1e-6f);
  gMeasRateHz = 0.90f * gMeasRateHz + 0.10f * (1.0f / dtSec);

  float volts[kNumJoints];
  uint8_t satMask = 0;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    uint16_t adc = 0, mv = 0;
    readJointMedian(i, adc, mv);
    gLastAdc[i] = adc;
    gLastMv[i]  = mv;
    volts[i]    = static_cast<float>(mv) * 0.001f;

    if (volts[i] < kAdcValidMinV || volts[i] > kAdcValidMaxV) {
      satMask |= static_cast<uint8_t>(1U << i);
    }

    const float rawDeg = (volts[i] - gZeroVolts[i]) * gDegPerVolt[i];
    gLastFiltDeg[i] = gFilters[i].filter(rawDeg, dtSec);
  }
  gSatMask = satMask;

  // Step non-blocking HOME capture if active
  stepHomeCapture(volts, satMask);

  uint8_t flags = 0;
  if (gCalValid)       flags |= kFlagCalValid;
  if (satMask != 0U)   flags |= kFlagSatWarn;
  if (overrun)         flags |= kFlagLoopOverrun;
  if (gArmLocked)      flags |= kFlagArmLocked;
  if (gHomeCap.active) flags |= kFlagCaptureBusy;
  gFlags = flags;

  ++gSeqNum;
  sendMasterState(nowUs);

  const uint32_t nowMs = millis();
  if (static_cast<uint32_t>(nowMs - gLastStatusMs) >= kStatusPeriodMs) {
    gLastStatusMs = nowMs;
    sendHardwareStatus();
  }
}
