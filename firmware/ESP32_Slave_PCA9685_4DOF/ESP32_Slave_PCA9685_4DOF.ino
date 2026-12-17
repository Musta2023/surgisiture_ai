/*
 * ============================================================================
 * SURGISUTURE AI — Safe Physical 4-DOF + Gripper Slave Firmware (ESP32-WROOM + PCA9685)
 * File: firmware/ESP32_Slave_PCA9685_4DOF/ESP32_Slave_PCA9685_4DOF.ino
 * ============================================================================
 *
 * ZERO-MOTION STARTUP INVARIANT:
 *   - On boot, reset, or serial reconnect, ALL 16 PCA9685 channels are forced
 *     FULL-OFF (ALL_LED_OFF_H = 0x10) and optional OE pin is driven HIGH.
 *   - NEVER sends a default 0 deg, 90 deg, or HOME command at startup.
 *   - Reads actual analog potentiometer feedback from J1, J2, J3, J6 first (Gripper has NO feedback sensor).
 *   - Captures the current physical pose as volatile session HOME (without
 *     modifying permanent NVS calibration).
 *   - Requires explicit operator-confirmed ARM_REQUEST to perform bumpless
 *     enable on one joint at a time (or masked subset).
 *
 * Verified Physical Hardware Mapping:
 *   - PCA9685 I2C: GPIO21 (SDA), GPIO22 (SCL), expected addr 0x40, 50 Hz PWM
 *   - Operator-Verified PCA9685 PWM Channels:
 *       CH0 (J1), CH1 (J2), CH2 (J3), CH3 (J6 - locked until commissioned), CH4 (Gripper - open-loop, disabled by default).
 *       CH5..CH15 permanently FULL-OFF.
 *   - Operator-Verified Analog Feedback ADC GPIOs (NO feedback on Gripper):
 *       J1 -> GPIO26 (ADC2_CH9 — Wi-Fi/Bluetooth MUST remain OFF!)
 *       J2 -> GPIO25 (ADC2_CH8 — Wi-Fi/Bluetooth MUST remain OFF!)
 *       J3 -> GPIO33 (ADC1_CH5)
 *       J6 -> GPIO32 (ADC1_CH4) — NEVER renamed to J4!
 *
 * Control Modes (Section 13):
 *   - Mode A (DEFAULT): POSITION_WITH_FEEDBACK
 *       Calibrated position command -> PCA9685; analog feedback used for
 *       actual position, velocity estimation, tracking error, fault detection,
 *       and Digital Twin synchronization. External PID is OFF.
 *   - Mode B (DISABLED BY DEFAULT): EXTERNAL_PID_EXPERIMENTAL
 *       Preserves anti-windup, bounded external PID correction as a future
 *       experimental option requiring explicit operator unlock.
 * ============================================================================
 */

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "AnalogFeedbackFilter.h"

namespace
{

// ----------------------------------------------------------------------------
// Hardware Configuration Constants
// ----------------------------------------------------------------------------
constexpr const char* kFwVersion         = "S4DOF_2.0.0";
constexpr uint8_t     kNumJoints         = 4;  // Canonical 4-DOF arm: [J1, J2, J3, J6]
constexpr uint8_t     kPcaChannels[kNumJoints] = {0, 1, 2, 3};
constexpr uint8_t     kGripperPcaChannel = 4;  // CH4 = Gripper (open-loop, NO feedback sensor; CH5..CH15 FULL-OFF)

// Operator-verified actual feedback ADC GPIO wiring:
//   J1 -> GPIO26 (ADC2_CH9), J2 -> GPIO25 (ADC2_CH8), J3 -> GPIO33 (ADC1_CH5), J6 -> GPIO32 (ADC1_CH4)
// Wi-Fi and Bluetooth MUST stay disabled so ADC2 works cleanly!
constexpr int         kFeedbackAdcPins[kNumJoints] = {26, 25, 33, 32};

// I2C & PCA9685 configuration
constexpr int         kI2cSdaPin         = 21;
constexpr int         kI2cSclPin         = 22;
constexpr uint32_t    kI2cFreqHz         = 100000UL;  // 100 kHz for noise immunity on robot wiring
constexpr uint8_t     kPcaExpectedAddr   = 0x40;
constexpr uint32_t    kPcaOscHz          = 25000000UL;
constexpr float       kPwmFreqHz         = 50.0f;
constexpr float       kPwmPeriodUs       = 20000.0f;

// Optional hardware OE (Output Enable, active-LOW) & hardware E-stop sense pins.
// Set to valid GPIO number ONLY when physically wired with proper pull-up!
constexpr int         kPcaOePin          = -1;  // -1 = not wired to ESP32 GPIO (rely on FULL-OFF + HW E-stop)
constexpr int         kHwEstopSensePin   = -1;  // -1 = not wired to ESP32 GPIO (independent 5V rail E-stop)
constexpr bool        kHwEstopActiveLow  = true;

// PCA9685 Registers
constexpr uint8_t kRegMode1              = 0x00;
constexpr uint8_t kRegMode2              = 0x01;
constexpr uint8_t kRegLed0OnL            = 0x06;
constexpr uint8_t kRegAllLedOnL          = 0xFA;
constexpr uint8_t kRegPrescale           = 0xFE;

// Serial & Loop Timing
constexpr uint32_t kSerialBaud           = 115200UL;
constexpr uint32_t kControlPeriodUs      = 20000UL;   // 50 Hz control & feedback loop
constexpr float    kNominalDtSec         = 0.020f;
constexpr uint32_t kStatusPeriodMs       = 500UL;     // 2 Hz HARDWARE_STATUS
constexpr uint8_t  kAdcMedianN           = 5;
constexpr uint8_t  kTemporalMedianN      = 9;  // 9-tick (180 ms) temporal median rejects H-bridge switching bursts
constexpr uint8_t  kVelWindowTicks       = 10; // 200 ms windowed velocity (10x less differentiation noise)

// Analog Feedback Electrical Validity Bounds (reject saturated/open; NEVER clamp!)
constexpr float    kFbValidMinV          = 0.250f;
constexpr float    kFbValidMaxV          = 3.050f;

// Stage 3 Passive Pose Capture Parameters (40 ticks @ 50 Hz = 800 ms)
constexpr uint8_t  kPoseCaptureSamples   = 40;
constexpr float    kPoseMaxStdV          = 0.025f;

// Bumpless Enable Monitoring Window (15 ticks @ 50 Hz = 300 ms)
// Allows 4 ticks (80 ms) for MG996R H-bridge startup inrush transient to settle
// while keeping an instant hard runaway cutoff (18 deg) active from tick 0.
constexpr uint8_t  kBumplessCheckTicks   = 15;
constexpr uint8_t  kBumplessBlankTicks   = 4;
constexpr float    kBumplessMaxJumpDeg   = 5.0f;
constexpr float    kBumplessHardJumpDeg  = 18.0f;
constexpr uint8_t  kBumplessTripConfirm  = 3;

// Default Safety & Fault Thresholds (Provisional — tuned for MG996R stiction breakaway)
constexpr uint32_t kDefaultWatchdogMs    = 250UL;
constexpr float    kDefaultEnvelopeDeg   = 5.0f;
constexpr float    kMaxTrackingErrDeg    = 22.0f;
constexpr float    kMaxMeasuredVelDegS   = 80.0f;
constexpr uint8_t  kFaultDebounceTicks   = 25;  // 500 ms sustained error (rides through MG996R breakaway pulse)

// Historical MG996R single-servo reference values (NOT assumed validated for all 3 servos!)
constexpr float    kRefVAt0Deg           = 2.5522f;
constexpr float    kRefVAt180Deg         = 0.5031f;
constexpr uint16_t kRefPwmAt0Us          = 500;
constexpr uint16_t kRefPwmAt180Us        = 2500;
constexpr uint16_t kDefaultPwmHardMinUs  = 600;
constexpr uint16_t kDefaultPwmHardMaxUs  = 2400;
constexpr float    kDefaultMechMinDeg    = 15.0f;
constexpr float    kDefaultMechMaxDeg    = 165.0f;

// Persistent NVS Namespace (permanent mechanical calibration ONLY — never auto-written!)
constexpr const char* kNvsNamespace      = "surgi_s4_cal";
constexpr const char* kNvsKeyBlob        = "jcal_v1";

// ----------------------------------------------------------------------------
// 13-State Safety State Machine (Section 16)
// ----------------------------------------------------------------------------
enum SafetyState : uint8_t
{
  STATE_BOOT              = 0,
  STATE_HARDWARE_CHECK    = 1,
  STATE_DISARMED          = 2,
  STATE_READ_CURRENT_POSE = 3,
  STATE_CALIBRATION       = 4,
  STATE_HOME_CAPTURED     = 5,
  STATE_WAIT_FOR_ARMING   = 6,
  STATE_ARMING            = 7,
  STATE_READY             = 8,
  STATE_TELEOPERATION     = 9,
  STATE_PAUSED            = 10,
  STATE_FAULT             = 11,
  STATE_ESTOP             = 12
};

// Fault Bitmask
constexpr uint16_t kFaultPcaMissing      = 0x0001U;
constexpr uint16_t kFaultAdcJ1           = 0x0002U;
constexpr uint16_t kFaultAdcJ2           = 0x0004U;
constexpr uint16_t kFaultAdcJ3           = 0x0008U;
constexpr uint16_t kFaultWatchdog        = 0x0010U;
constexpr uint16_t kFaultTrackingErr     = 0x0020U;
constexpr uint16_t kFaultVelRunaway      = 0x0040U;
constexpr uint16_t kFaultBumplessJump    = 0x0080U;
constexpr uint16_t kFaultEstop           = 0x0100U;
constexpr uint16_t kFaultPoseUnstable    = 0x0200U;
constexpr uint16_t kFaultLimitViolation  = 0x0400U;
constexpr uint16_t kFaultSerialCrc       = 0x0800U;
constexpr uint16_t kFaultAdcJ6           = 0x1000U;

inline uint16_t jointAdcFaultBit(uint8_t j)
{
  if (j == 0U) return kFaultAdcJ1;
  if (j == 1U) return kFaultAdcJ2;
  if (j == 2U) return kFaultAdcJ3;
  return kFaultAdcJ6;
}

// Watchdog Safe Action
enum WatchdogSafeAction : uint8_t
{
  WD_HOLD_CURRENT_POSE = 0,  // Safer default for gravity-loaded joints
  WD_INHIBIT_PWM       = 1   // Use only when arm is mechanically supported/unloaded
};

// Progressive Speed Profiles with Jerk-Limited S-Curve (Section 8 & 9)
struct SpeedProfile
{
  float maxVelDegS;
  float maxAccDegS2;
  float maxJerkDegS3;
};

constexpr uint8_t kNumProfiles = 4;
constexpr SpeedProfile kSpeedProfiles[kNumProfiles] = {
  { 2.0f,  4.0f,  8.0f },  // 0: ULTRA_SLOW (base joint speed: 2 deg/s arm -> 2/8/14 deg/s shaft)
  { 5.0f, 10.0f, 20.0f },  // 1: COMMISSIONING (base joint speed: 5 deg/s arm -> 5/20/35 deg/s shaft)
  {10.0f, 20.0f, 40.0f },  // 2: SLOW (base joint speed: 10 deg/s arm -> 10/40/70 deg/s shaft)
  {15.0f, 25.0f, 50.0f }   // 3: NORMAL_TEST (15/60/80 deg/s shaft, capped safely)
};

// Verified CAD mechanical reduction ratios (SURGISUTURE_Assemblage_V2.step / joint_limits.yaml)
// Scaling S-Curve shaft limits by gear ratio gives equal robot-articulation speed on J1, J2, J3!
// Verified CAD reduction ratios: J1=1:1, J2=4:1, J3=7:1.
// J6 physical reduction is UNCONFIRMED at boot -> gJ6CommissioningUnlocked=false blocks J6 arming!
float gJointGearRatios[kNumJoints]            = { 1.0f, 4.0f, 7.0f, 1.0f };
bool  gJ6CommissioningUnlocked                = false;
constexpr float kJ6CommMaxVelDegS             = 2.0f;   // Proposed conservative J6 commissioning cap
constexpr float kJ6CommMaxAccDegS2            = 5.0f;
constexpr float kJ6CommMaxJerkDegS3           = 10.0f;
constexpr float kJ6CommInitEnvelopeDeg        = 2.0f;
uint16_t gGripperAppliedPwmUs                 = 0;      // Open-loop CH4 state (0 = FULL-OFF)
constexpr float kServoHardMaxVelDegS          = 80.0f;
constexpr float kServoHardMaxAccDegS2         = 160.0f;
constexpr float kServoHardMaxJerkDegS3        = 320.0f;

// Control Mode (Section 13)
enum ControlMode : uint8_t
{
  MODE_POSITION_WITH_FEEDBACK    = 0,  // Default
  MODE_EXTERNAL_PID_EXPERIMENTAL = 1   // Disabled unless explicitly unlocked
};

// ----------------------------------------------------------------------------
// Per-Joint Independent Calibration Profile (Section 6)
// ----------------------------------------------------------------------------
struct JointCalibration
{
  float    vAt0Deg{kRefVAt0Deg};
  float    vAt180Deg{kRefVAt180Deg};
  uint16_t pwmAt0Us{kRefPwmAt0Us};
  uint16_t pwmAt180Us{kRefPwmAt180Us};
  uint16_t pwmHardMinUs{kDefaultPwmHardMinUs};
  uint16_t pwmHardMaxUs{kDefaultPwmHardMaxUs};
  float    mechMinDeg{kDefaultMechMinDeg};
  float    mechMaxDeg{kDefaultMechMaxDeg};
  float    direction{1.0f};
  float    envelopeHalfDeg{kDefaultEnvelopeDeg};
  bool     calValid{false};  // Must be explicitly validated per physical servo!
};

// ----------------------------------------------------------------------------
// Per-Joint Controller Runtime Instance (Section 12)
// ----------------------------------------------------------------------------
struct JointController
{
  uint8_t  pcaChannel{0};
  int      adcPin{0};
  JointCalibration cal;

  // Sensor feedback state (driven by dedicated non-blocking 500 Hz ADC module)
  surgisuture::AnalogFeedbackFilter filter;
  surgisuture::FeedbackFilterResult lastFilterRes;
  uint16_t rawAdc{0};
  uint16_t mv{0};
  float    voltageV{0.0f};
  bool     feedbackValid{false};
  float    measAngleRawDeg{NAN};
  float    filtHistory[kVelWindowTicks]{};
  uint8_t  filtHistCount{0};
  uint8_t  filtHistIdx{0};
  float    measAngleFiltDeg{NAN};
  float    prevMeasFiltDeg{NAN};
  float    measVelDegS{0.0f};

  // Session HOME & trajectory generator state
  bool     homeCaptured{false};
  float    sessionHomeDeg{NAN};
  float    requestedTargetDeg{NAN};
  float    rampedSetpointDeg{NAN};
  float    cmdVelDegS{0.0f};
  float    cmdAccDegS2{0.0f};

  // PWM output state
  bool     pwmEnabled{false};
  uint16_t appliedPwmUs{0};
  uint16_t appliedPcaCount{0};

  // Errors & fault counters
  float    trackingErrorDeg{0.0f};
  uint8_t  trackingErrTicks{0};
  uint8_t  velRunawayTicks{0};

  // Experimental Mode B external PID state (disabled by default)
  float    pidKp{0.0f};
  float    pidKi{0.0f};
  float    pidKd{0.0f};
  float    pidMaxCorrDeg{3.0f};
  float    pidIntegral{0.0f};
  float    pidPrevErr{0.0f};
  float    pidCorrectionDeg{0.0f};

  // Bumpless enable monitor
  float    armInitialMeasDeg{NAN};
  uint8_t  bumplessJumpTicks{0};
};

// Non-blocking Stage 3 Pose Capture Buffer
struct PoseCaptureState
{
  bool     active{false};
  uint32_t reqSeq{0};
  uint8_t  count{0};
  float    samplesV[kNumJoints][kPoseCaptureSamples];
  bool     anyInvalid[kNumJoints]{false, false, false, false};

  // Last completed capture summary
  bool     lastValid{false};
  float    meanV[kNumJoints]{0.0f, 0.0f, 0.0f, 0.0f};
  float    medV[kNumJoints]{0.0f, 0.0f, 0.0f, 0.0f};
  float    stdV[kNumJoints]{0.0f, 0.0f, 0.0f, 0.0f};
  float    estAngleDeg[kNumJoints]{NAN, NAN, NAN, NAN};
};

// ----------------------------------------------------------------------------
// Global Runtime State
// ----------------------------------------------------------------------------
Preferences      gPrefs;
JointController  gJoints[kNumJoints];
PoseCaptureState gPoseCap;

SafetyState      gState                  = STATE_BOOT;
uint16_t         gFaultMask              = 0;
bool             gPcaDetected            = false;
uint8_t          gPcaAddress             = kPcaExpectedAddr;
uint8_t          gArmedMask              = 0;
uint8_t          gPendingArmMask         = 0;
uint8_t          gBumplessTicks          = 0;
int8_t           gCalJoint               = -1;  // Joint driven in raw-PWM CALIBRATION sweep (-1 = none)

uint8_t          gProfileId              = 0;  // 0 = ULTRA_SLOW (2 deg/s, 5 deg/s^2) — safest default
ControlMode      gControlMode            = MODE_POSITION_WITH_FEEDBACK;
bool             gExternalPidUnlocked    = false;

uint32_t         gWatchdogTimeoutMs      = kDefaultWatchdogMs;
WatchdogSafeAction gWatchdogAction       = WD_HOLD_CURRENT_POSE;
uint32_t         gLastValidCmdMs         = 0;
uint32_t         gLastRxCmdSeq           = 0;
bool             gHasRxCmdSeq            = false;

uint32_t         gLastControlUs          = 0;
uint32_t         gPrevTickUs             = 0;
uint32_t         gLastStatusMs           = 0;
uint32_t         gTxSeq                  = 0;
uint32_t         gCrcErrors              = 0;

// Dedicated non-blocking high-rate ADC acquisition module (200 / 500 / 1000 Hz; default 500 Hz)
constexpr uint16_t kMaxBurstSamples      = 250;
struct AdcBurstSample
{
  uint32_t dtUs;
  uint16_t rawAdc;
  uint16_t rawMv;
  uint16_t medMv;
  uint16_t filtMv;
  uint8_t  flags;
  uint16_t procUs;
};
struct AdcBurstCapture
{
  bool     capturing{false};
  bool     draining{false};
  uint8_t  jointIdx{0};
  uint16_t targetCount{0};
  uint16_t captured{0};
  uint16_t drained{0};
  uint32_t startUs{0};
  AdcBurstSample samples[kMaxBurstSamples];
};

uint32_t         gAdcPeriodUs            = 2000UL;  // Default 500 Hz (2.0 ms period)
uint32_t         gLastAdcUs              = 0;
uint32_t         gPrevAdcTickUs          = 0;
float            gMeasAdcHz              = 500.0f;
uint32_t         gLastAdcScanUs          = 0;
bool             gDiagStreamEnabled      = false;
AdcBurstCapture  gBurstCap;

constexpr size_t kLineBufSize            = 224;
char             gLineBuf[kLineBufSize];
size_t           gLineLen                = 0;

// ----------------------------------------------------------------------------
// CRC16-CCITT-FALSE & Framing Helpers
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

void fmtAngle(char* buf, size_t sz, float val)
{
  if (isfinite(val)) {
    snprintf(buf, sz, "%.2f", val);
  } else {
    snprintf(buf, sz, "NAN");
  }
}

// ----------------------------------------------------------------------------
// Direct Register-Level PCA9685 Driver (Zero External Library Dependency)
// ----------------------------------------------------------------------------
void setOeInhibit(bool inhibit)
{
  if (kPcaOePin >= 0) {
    // PCA9685 OE is active-LOW: HIGH = outputs disabled (high-Z), LOW = enabled
    digitalWrite(kPcaOePin, inhibit ? HIGH : LOW);
  }
}

bool pcaWriteReg(uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(gPcaAddress);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool pcaWriteChannelRaw(uint8_t channel, uint16_t onCount, uint16_t offCount)
{
  if (!gPcaDetected || channel > 15U) return false;
  const uint8_t baseReg = static_cast<uint8_t>(kRegLed0OnL + 4U * channel);
  Wire.beginTransmission(gPcaAddress);
  Wire.write(baseReg);
  Wire.write(static_cast<uint8_t>(onCount & 0xFFU));
  Wire.write(static_cast<uint8_t>((onCount >> 8U) & 0x1FU));
  Wire.write(static_cast<uint8_t>(offCount & 0xFFU));
  Wire.write(static_cast<uint8_t>((offCount >> 8U) & 0x1FU));
  return (Wire.endTransmission() == 0);
}

bool pcaSetChannelFullOff(uint8_t channel)
{
  // Bit 4 of OFF_H (0x1000) sets channel permanently FULL-OFF (0 V output)
  return pcaWriteChannelRaw(channel, 0x0000U, 0x1000U);
}

bool pcaInhibitAllOutputs()
{
  setOeInhibit(true);
  gArmedMask = 0;
  gGripperAppliedPwmUs = 0;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    gJoints[i].pwmEnabled = false;
    gJoints[i].appliedPwmUs = 0;
    gJoints[i].appliedPcaCount = 0;
    gJoints[i].cmdVelDegS = 0.0f;
    gJoints[i].cmdAccDegS2 = 0.0f;
  }
  if (!gPcaDetected) return false;

  // Write ALL_LED_ON/OFF to FULL-OFF (OFF_H bit 4 = 1) atomically across all 16 channels
  Wire.beginTransmission(gPcaAddress);
  Wire.write(kRegAllLedOnL);
  Wire.write(0x00);
  Wire.write(0x00);
  Wire.write(0x00);
  Wire.write(0x10);  // FULL OFF
  return (Wire.endTransmission() == 0);
}

bool pcaProbeAndInitSafe()
{
  // Keep hardware OE inhibited throughout initialization
  setOeInhibit(true);

  Wire.beginTransmission(kPcaExpectedAddr);
  if (Wire.endTransmission() != 0) {
    gPcaDetected = false;
    gFaultMask |= kFaultPcaMissing;
    return false;
  }

  gPcaDetected = true;
  gPcaAddress  = kPcaExpectedAddr;
  gFaultMask &= static_cast<uint16_t>(~kFaultPcaMissing);

  // 1. Force ALL 16 channels FULL-OFF before touching oscillator
  if (!pcaInhibitAllOutputs()) {
    gPcaDetected = false;
    gFaultMask |= kFaultPcaMissing;
    return false;
  }

  // 2. Enter SLEEP mode to safely program 50 Hz prescaler (AI=1, SLEEP=1)
  if (!pcaWriteReg(kRegMode1, 0x30)) {
    gPcaDetected = false;
    gFaultMask |= kFaultPcaMissing;
    return false;
  }

  const float prescaleF = (static_cast<float>(kPcaOscHz) / (4096.0f * kPwmFreqHz)) - 1.0f;
  const uint8_t prescale = static_cast<uint8_t>(lroundf(prescaleF));
  if (!pcaWriteReg(kRegPrescale, prescale)) {
    gPcaDetected = false;
    gFaultMask |= kFaultPcaMissing;
    return false;
  }

  // 3. Configure totem-pole outputs (MODE2 OUTDRV = 1)
  if (!pcaWriteReg(kRegMode2, 0x04)) {
    gPcaDetected = false;
    gFaultMask |= kFaultPcaMissing;
    return false;
  }

  // 4. Wake oscillator (AI=1, SLEEP=0) while ALL channels remain FULL-OFF
  if (!pcaWriteReg(kRegMode1, 0x20)) {
    gPcaDetected = false;
    gFaultMask |= kFaultPcaMissing;
    return false;
  }
  delayMicroseconds(600);

  // 5. Re-assert FULL-OFF on all 16 channels (zero pulses guaranteed on boot!)
  (void)pcaInhibitAllOutputs();
  return true;
}

uint16_t pwmUsToPcaCount(uint16_t pulseUs)
{
  const float countF = (static_cast<float>(pulseUs) / kPwmPeriodUs) * 4096.0f;
  long count = lroundf(countF);
  if (count < 0) count = 0;
  if (count > 4095) count = 4095;
  return static_cast<uint16_t>(count);
}

// ----------------------------------------------------------------------------
// Calibration Math (Independent Per Servo — Voltage <-> Angle <-> PWM)
// ----------------------------------------------------------------------------
float voltageToServoAngleDeg(const JointCalibration& cal, float volts)
{
  const float denom = cal.vAt0Deg - cal.vAt180Deg;
  if (fabsf(denom) < 0.05f) {
    return NAN;
  }
  return (cal.vAt0Deg - volts) * 180.0f / denom;
}

uint16_t servoAngleDegToPwmUs(const JointCalibration& cal, float angleDeg)
{
  float clamped = angleDeg;
  if (clamped < cal.mechMinDeg) clamped = cal.mechMinDeg;
  if (clamped > cal.mechMaxDeg) clamped = cal.mechMaxDeg;

  const float ratio = clamped / 180.0f;
  const float usF = static_cast<float>(cal.pwmAt0Us) +
                    ratio * static_cast<float>(static_cast<int32_t>(cal.pwmAt180Us) -
                                               static_cast<int32_t>(cal.pwmAt0Us));
  long us = lroundf(usF);
  if (us < cal.pwmHardMinUs) us = cal.pwmHardMinUs;
  if (us > cal.pwmHardMaxUs) us = cal.pwmHardMaxUs;
  return static_cast<uint16_t>(us);
}

bool applyJointPwmSafe(uint8_t j, float angleDeg)
{
  JointController& jc = gJoints[j];
  if (!gPcaDetected || !jc.pwmEnabled) {
    return false;
  }
  const uint16_t us = servoAngleDegToPwmUs(jc.cal, angleDeg);
  const uint16_t count = pwmUsToPcaCount(us);
  if (!pcaWriteChannelRaw(jc.pcaChannel, 0U, count)) {
    gPcaDetected = false;
    gFaultMask |= kFaultPcaMissing;
    return false;
  }
  jc.appliedPwmUs    = us;
  jc.appliedPcaCount = count;
  return true;
}

// ----------------------------------------------------------------------------
// Persistent Permanent Calibration NVS Load / Save (NEVER auto-written!)
// ----------------------------------------------------------------------------
void loadCalibrationFromNvs()
{
  if (!gPrefs.begin(kNvsNamespace, true)) {
    return;
  }
  JointCalibration tmp[kNumJoints];
  if (gPrefs.getBytesLength(kNvsKeyBlob) == sizeof(tmp)) {
    if (gPrefs.getBytes(kNvsKeyBlob, tmp, sizeof(tmp)) == sizeof(tmp)) {
      for (uint8_t i = 0; i < kNumJoints; ++i) {
        if (isfinite(tmp[i].vAt0Deg) && isfinite(tmp[i].vAt180Deg) &&
            fabsf(tmp[i].vAt0Deg - tmp[i].vAt180Deg) > 0.2f &&
            tmp[i].pwmHardMinUs >= 500 && tmp[i].pwmHardMaxUs <= 2500 &&
            tmp[i].mechMinDeg < tmp[i].mechMaxDeg) {
          gJoints[i].cal = tmp[i];
        }
      }
    }
  }
  gPrefs.end();
}

bool saveCalibrationToNvs()
{
  JointCalibration tmp[kNumJoints];
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    tmp[i] = gJoints[i].cal;
  }
  if (!gPrefs.begin(kNvsNamespace, false)) {
    return false;
  }
  const size_t written = gPrefs.putBytes(kNvsKeyBlob, tmp, sizeof(tmp));
  gPrefs.end();
  return (written == sizeof(tmp));
}

// ----------------------------------------------------------------------------
// Dedicated Non-Blocking High-Rate ADC Acquisition & Digital Filtering Module
// Decoupled from 50 Hz servo control & serial telemetry (default 500 Hz).
// ----------------------------------------------------------------------------
void readFeedbackChannel(uint8_t j, uint32_t nowUs)
{
  JointController& jc = gJoints[j];

  // Single dummy read settles ESP32 ADC mux after channel switch (prevents cross-channel ghosting)
  (void)analogRead(jc.adcPin);
  const uint16_t rawAdc = static_cast<uint16_t>(analogRead(jc.adcPin));
  const uint16_t rawMv  = static_cast<uint16_t>(analogReadMilliVolts(jc.adcPin));

  const bool calRawMode = (gState == STATE_CALIBRATION);
  const surgisuture::FeedbackFilterResult res = jc.filter.update(rawAdc, rawMv, nowUs, calRawMode);
  jc.lastFilterRes = res;
  jc.rawAdc        = res.rawAdc;
  jc.mv            = res.rawMv;
  jc.voltageV      = res.rawV;

  const uint16_t adcFaultBit = jointAdcFaultBit(j);
  if (!res.valid || !isfinite(res.filteredV)) {
    jc.feedbackValid   = false;
    jc.measAngleRawDeg = isfinite(res.rawV) ? voltageToServoAngleDeg(jc.cal, res.rawV) : NAN;
    if (res.persistentFault) {
      jc.measAngleFiltDeg = NAN;
      jc.measVelDegS      = 0.0f;
    }
    gFaultMask |= adcFaultBit;
    return;
  }

  const float rawAngle  = voltageToServoAngleDeg(jc.cal, res.rawV);
  const float filtAngle = voltageToServoAngleDeg(jc.cal, res.filteredV);
  if (!calRawMode && (!isfinite(filtAngle) || filtAngle < -20.0f || filtAngle > 200.0f)) {
    jc.feedbackValid    = false;
    jc.measAngleRawDeg  = rawAngle;
    jc.measAngleFiltDeg = NAN;
    jc.measVelDegS      = 0.0f;
    gFaultMask |= adcFaultBit;
    return;
  }

  jc.feedbackValid    = true;
  jc.measAngleRawDeg  = rawAngle;
  jc.prevMeasFiltDeg  = isfinite(jc.measAngleFiltDeg) ? jc.measAngleFiltDeg : filtAngle;
  jc.measAngleFiltDeg = filtAngle;
  gFaultMask &= static_cast<uint16_t>(~adcFaultBit);
}

void stepAdcAcquisition(uint32_t nowUs)
{
  const uint32_t elapsedUs = static_cast<uint32_t>(nowUs - gLastAdcUs);
  if (elapsedUs < gAdcPeriodUs) {
    return;
  }
  if (elapsedUs > (3UL * gAdcPeriodUs)) {
    gLastAdcUs = nowUs;
  } else {
    gLastAdcUs += gAdcPeriodUs;
  }

  const uint32_t dtUs = static_cast<uint32_t>(nowUs - gPrevAdcTickUs);
  gPrevAdcTickUs = nowUs;
  if (dtUs > 200UL && dtUs < 50000UL) {
    const float instHz = 1000000.0f / static_cast<float>(dtUs);
    gMeasAdcHz = 0.95f * gMeasAdcHz + 0.05f * instHz;
  }

  const uint32_t scanStart = micros();
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    readFeedbackChannel(j, nowUs);
  }
  gLastAdcScanUs = static_cast<uint32_t>(micros() - scanStart);

  // Non-blocking high-rate diagnostic RAM burst capture (zero serial I/O during capture)
  if (gBurstCap.capturing && gBurstCap.captured < gBurstCap.targetCount) {
    const JointController& jc = gJoints[gBurstCap.jointIdx];
    const surgisuture::FeedbackFilterResult& r = jc.lastFilterRes;
    AdcBurstSample& s = gBurstCap.samples[gBurstCap.captured++];
    s.dtUs   = static_cast<uint32_t>(nowUs - gBurstCap.startUs);
    s.rawAdc = r.rawAdc;
    s.rawMv  = r.rawMv;
    s.medMv  = isfinite(r.medianV)   ? static_cast<uint16_t>(lroundf(r.medianV * 1000.0f))   : 0;
    s.filtMv = isfinite(r.filteredV) ? static_cast<uint16_t>(lroundf(r.filteredV * 1000.0f)) : 0;
    s.flags  = r.anomalyFlags;
    s.procUs = static_cast<uint16_t>(r.procTimeUs);
    if (gBurstCap.captured >= gBurstCap.targetCount) {
      gBurstCap.capturing = false;
      gBurstCap.draining  = true;
      gBurstCap.drained   = 0;
    }
  }
}

void sendAdcStats(uint8_t j)
{
  const JointController& jc = gJoints[j];
  const surgisuture::FeedbackFilterResult& r = jc.lastFilterRes;
  const surgisuture::FeedbackFilterParams& p = jc.filter.params;
  char payload[210];
  snprintf(
    payload, sizeof(payload),
    "ADC_STATS,%u,%.1f,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%.2f,%u,%.2f,%.2f",
    static_cast<unsigned int>(j),
    gMeasAdcHz,
    static_cast<unsigned long>(gLastAdcScanUs),
    static_cast<unsigned long>(jc.filter.totalSamples()),
    static_cast<unsigned long>(jc.filter.outlierCount()),
    static_cast<unsigned long>(jc.filter.satCount()),
    static_cast<unsigned int>(r.rawAdc),
    static_cast<unsigned int>(r.rawMv),
    static_cast<unsigned int>(isfinite(r.medianV) ? lroundf(r.medianV * 1000.0f) : 0),
    static_cast<unsigned int>(isfinite(r.filteredV) ? lroundf(r.filteredV * 1000.0f) : 0),
    static_cast<unsigned int>(p.medianWindow),
    p.useHampel ? static_cast<unsigned int>(p.hampelWindow) : 0U,
    p.hampelNSigma,
    p.useAdaptiveEma ? 1U : 0U,
    p.alphaStationary,
    p.alphaMoving);
  sendFramed(payload);
}

void sendFbDiagJ1(uint32_t nowUs)
{
  const JointController& jc = gJoints[0];
  const surgisuture::FeedbackFilterResult& r = jc.lastFilterRes;
  char rawA[12], fltA[12];
  fmtAngle(rawA, sizeof(rawA), jc.measAngleRawDeg);
  fmtAngle(fltA, sizeof(fltA), jc.measAngleFiltDeg);
  char payload[180];
  snprintf(
    payload, sizeof(payload),
    "FB_DIAG,%lu,%lu,%u,%u,%u,%u,%s,%s,%02X,%u,%lu,%.1f",
    static_cast<unsigned long>(gTxSeq),
    static_cast<unsigned long>(nowUs),
    static_cast<unsigned int>(r.rawAdc),
    static_cast<unsigned int>(r.rawMv),
    static_cast<unsigned int>(isfinite(r.medianV) ? lroundf(r.medianV * 1000.0f) : 0),
    static_cast<unsigned int>(isfinite(r.filteredV) ? lroundf(r.filteredV * 1000.0f) : 0),
    rawA, fltA,
    static_cast<unsigned int>(r.anomalyFlags),
    r.valid ? 1U : 0U,
    static_cast<unsigned long>(r.procTimeUs),
    gMeasAdcHz);
  sendFramed(payload);
}

void drainBurstSamples()
{
  if (!gBurstCap.draining) return;
  // Drain 4 samples per 50 Hz tick (non-blocking, well within 115200 baud budget)
  for (uint8_t k = 0; k < 4U && gBurstCap.drained < gBurstCap.captured; ++k) {
    const uint16_t idx = gBurstCap.drained++;
    const AdcBurstSample& s = gBurstCap.samples[idx];
    char payload[120];
    snprintf(
      payload, sizeof(payload),
      "ADC_SAMPLE,%u,%u,%lu,%u,%u,%u,%u,%02X,%u",
      static_cast<unsigned int>(gBurstCap.jointIdx),
      static_cast<unsigned int>(idx),
      static_cast<unsigned long>(s.dtUs),
      static_cast<unsigned int>(s.rawAdc),
      static_cast<unsigned int>(s.rawMv),
      static_cast<unsigned int>(s.medMv),
      static_cast<unsigned int>(s.filtMv),
      static_cast<unsigned int>(s.flags),
      static_cast<unsigned int>(s.procUs));
    sendFramed(payload);
  }
  if (gBurstCap.drained >= gBurstCap.captured) {
    gBurstCap.draining = false;
    char done[64];
    snprintf(done, sizeof(done), "ADC_BURST_DONE,%u,%u,%.1f",
             static_cast<unsigned int>(gBurstCap.jointIdx),
             static_cast<unsigned int>(gBurstCap.captured),
             gMeasAdcHz);
    sendFramed(done);
  }
}

bool isHardwareEstopActive()
{
  if (kHwEstopSensePin < 0) return false;
  const int level = digitalRead(kHwEstopSensePin);
  return kHwEstopActiveLow ? (level == LOW) : (level == HIGH);
}

// ----------------------------------------------------------------------------
// Outgoing Protocol Frames
// ----------------------------------------------------------------------------
void sendFaultEvent(uint32_t seq, const char* reason)
{
  char payload[128];
  snprintf(
    payload, sizeof(payload),
    "FAULT,SLAVE,%lu,%04X,%u,%s",
    static_cast<unsigned long>(seq),
    static_cast<unsigned int>(gFaultMask),
    static_cast<unsigned int>(gState),
    reason);
  sendFramed(payload);
}

void sendHardwareStatus()
{
  char payload[180];
  snprintf(
    payload, sizeof(payload),
    "HARDWARE_STATUS,SLAVE,%s,%lu,%u,%02X,%u,%u,%04X,%u,%lu,%lu,%u",
    kFwVersion,
    static_cast<unsigned long>(gTxSeq),
    static_cast<unsigned int>(gState),
    static_cast<unsigned int>(gPcaAddress),
    gPcaDetected ? 1U : 0U,
    static_cast<unsigned int>(gArmedMask),
    static_cast<unsigned int>(gFaultMask),
    (gState == STATE_ESTOP || isHardwareEstopActive()) ? 1U : 0U,
    static_cast<unsigned long>(gCrcErrors),
    static_cast<unsigned long>(gWatchdogTimeoutMs),
    static_cast<unsigned int>(gProfileId));
  sendFramed(payload);
}

void sendCalibrationStatus()
{
  uint8_t calMask = 0;
  bool allHome = true;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    if (gJoints[i].cal.calValid) calMask |= static_cast<uint8_t>(1U << i);
    if (!gJoints[i].homeCaptured) allHome = false;
  }
  char h0[12], h1[12], h2[12], h3[12];
  fmtAngle(h0, sizeof(h0), gJoints[0].sessionHomeDeg);
  fmtAngle(h1, sizeof(h1), gJoints[1].sessionHomeDeg);
  fmtAngle(h2, sizeof(h2), gJoints[2].sessionHomeDeg);
  fmtAngle(h3, sizeof(h3), gJoints[3].sessionHomeDeg);

  char payload[280];
  snprintf(
    payload, sizeof(payload),
    "CALIBRATION_STATUS,SLAVE,%u,%u,%s,%s,%s,%s,%.1f,%.1f,%.1f,%.1f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
    static_cast<unsigned int>(calMask),
    allHome ? 1U : 0U,
    h0, h1, h2, h3,
    gJoints[0].cal.envelopeHalfDeg, gJoints[1].cal.envelopeHalfDeg, gJoints[2].cal.envelopeHalfDeg, gJoints[3].cal.envelopeHalfDeg,
    gJoints[0].cal.vAt0Deg, gJoints[0].cal.vAt180Deg,
    gJoints[1].cal.vAt0Deg, gJoints[1].cal.vAt180Deg,
    gJoints[2].cal.vAt0Deg, gJoints[2].cal.vAt180Deg,
    gJoints[3].cal.vAt0Deg, gJoints[3].cal.vAt180Deg);
  sendFramed(payload);
}

void sendPoseReport(uint32_t reqSeq)
{
  char a0[12], a1[12], a2[12], a3[12];
  fmtAngle(a0, sizeof(a0), gPoseCap.estAngleDeg[0]);
  fmtAngle(a1, sizeof(a1), gPoseCap.estAngleDeg[1]);
  fmtAngle(a2, sizeof(a2), gPoseCap.estAngleDeg[2]);
  fmtAngle(a3, sizeof(a3), gPoseCap.estAngleDeg[3]);

  char payload[280];
  snprintf(
    payload, sizeof(payload),
    "POSE_REPORT,%lu,%u,%.4f,%.4f,%.4f,%s,%.4f,%.4f,%.4f,%s,%.4f,%.4f,%.4f,%s,%.4f,%.4f,%.4f,%s",
    static_cast<unsigned long>(reqSeq),
    gPoseCap.lastValid ? 1U : 0U,
    gPoseCap.meanV[0], gPoseCap.medV[0], gPoseCap.stdV[0], a0,
    gPoseCap.meanV[1], gPoseCap.medV[1], gPoseCap.stdV[1], a1,
    gPoseCap.meanV[2], gPoseCap.medV[2], gPoseCap.stdV[2], a2,
    gPoseCap.meanV[3], gPoseCap.medV[3], gPoseCap.stdV[3], a3);
  sendFramed(payload);
}

void sendSlaveFeedback(uint32_t nowUs)
{
  uint8_t calMask = 0;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    if (gJoints[i].cal.calValid) calMask |= static_cast<uint8_t>(1U << i);
  }
  char m0[12], m1[12], m2[12], m3[12], s0[12], s1[12], s2[12], s3[12];
  fmtAngle(m0, sizeof(m0), gJoints[0].measAngleFiltDeg);
  fmtAngle(m1, sizeof(m1), gJoints[1].measAngleFiltDeg);
  fmtAngle(m2, sizeof(m2), gJoints[2].measAngleFiltDeg);
  fmtAngle(m3, sizeof(m3), gJoints[3].measAngleFiltDeg);
  fmtAngle(s0, sizeof(s0), gJoints[0].rampedSetpointDeg);
  fmtAngle(s1, sizeof(s1), gJoints[1].rampedSetpointDeg);
  fmtAngle(s2, sizeof(s2), gJoints[2].rampedSetpointDeg);
  fmtAngle(s3, sizeof(s3), gJoints[3].rampedSetpointDeg);

  char payload[300];
  snprintf(
    payload, sizeof(payload),
    "SLAVE_FEEDBACK,%lu,%lu,%u,%u,%04X,%u,%u,%u,%u,%s,%s,%s,%s,%s,%s,%s,%s,%u,%u,%u,%u,%.2f,%.2f,%.2f,%.2f,%u",
    static_cast<unsigned long>(gTxSeq),
    static_cast<unsigned long>(nowUs),
    static_cast<unsigned int>(gState),
    static_cast<unsigned int>(gArmedMask),
    static_cast<unsigned int>(gFaultMask),
    static_cast<unsigned int>(gJoints[0].mv),
    static_cast<unsigned int>(gJoints[1].mv),
    static_cast<unsigned int>(gJoints[2].mv),
    static_cast<unsigned int>(gJoints[3].mv),
    m0, m1, m2, m3,
    s0, s1, s2, s3,
    static_cast<unsigned int>(gJoints[0].appliedPwmUs),
    static_cast<unsigned int>(gJoints[1].appliedPwmUs),
    static_cast<unsigned int>(gJoints[2].appliedPwmUs),
    static_cast<unsigned int>(gJoints[3].appliedPwmUs),
    gJoints[0].measVelDegS, gJoints[1].measVelDegS, gJoints[2].measVelDegS, gJoints[3].measVelDegS,
    static_cast<unsigned int>(calMask));
  sendFramed(payload);
}

// ----------------------------------------------------------------------------
// Safety State Transitions
// ----------------------------------------------------------------------------
void enterFaultState(uint16_t faultBit, bool inhibitPwm, uint32_t seq, const char* reason)
{
  gFaultMask |= faultBit;
  if (inhibitPwm) {
    (void)pcaInhibitAllOutputs();
  } else {
    // Freeze trajectory progression (safe hold for gravity-loaded joints on comm loss)
    for (uint8_t i = 0; i < kNumJoints; ++i) {
      gJoints[i].cmdVelDegS = 0.0f;
      gJoints[i].cmdAccDegS2 = 0.0f;
      if (isfinite(gJoints[i].rampedSetpointDeg)) {
        gJoints[i].requestedTargetDeg = gJoints[i].rampedSetpointDeg;
      }
    }
  }
  gState = STATE_FAULT;
  sendFaultEvent(seq, reason);
  sendHardwareStatus();
}

void enterEstopState(uint32_t seq, const char* reason)
{
  gFaultMask |= kFaultEstop;
  (void)pcaInhibitAllOutputs();
  gPoseCap.active = false;
  gState = STATE_ESTOP;
  sendFaultEvent(seq, reason);
  sendHardwareStatus();
}

void enterDisarmedState()
{
  (void)pcaInhibitAllOutputs();
  gPoseCap.active = false;
  gCalJoint = -1;
  gHasRxCmdSeq = false;
  gState = STATE_DISARMED;
  sendHardwareStatus();
}

// ----------------------------------------------------------------------------
// Stage 3: Non-Blocking Passive Pose Capture
// ----------------------------------------------------------------------------
void startPoseCapture(uint32_t reqSeq)
{
  if (gState == STATE_ESTOP || gState == STATE_ARMING ||
      gState == STATE_READY || gState == STATE_TELEOPERATION) {
    sendFaultEvent(reqSeq, "READ_POSE_REJECTED_STATE");
    return;
  }
  (void)pcaInhibitAllOutputs();
  gPoseCap.active = true;
  gPoseCap.reqSeq = reqSeq;
  gPoseCap.count  = 0;
  gPoseCap.lastValid = false;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    gPoseCap.anyInvalid[i] = false;
  }
  gState = STATE_READ_CURRENT_POSE;
  sendHardwareStatus();
}

void stepPoseCapture()
{
  if (!gPoseCap.active) return;

  const uint8_t idx = gPoseCap.count;
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    if (!gJoints[j].feedbackValid) {
      gPoseCap.anyInvalid[j] = true;
    }
    gPoseCap.samplesV[j][idx] = gJoints[j].voltageV;
  }
  ++gPoseCap.count;

  if (gPoseCap.count < kPoseCaptureSamples) {
    return;
  }

  gPoseCap.active = false;
  bool allOk = true;

  for (uint8_t j = 0; j < kNumJoints; ++j) {
    float sorted[kPoseCaptureSamples];
    double sum = 0.0;
    for (uint8_t k = 0; k < kPoseCaptureSamples; ++k) {
      sorted[k] = gPoseCap.samplesV[j][k];
      sum += static_cast<double>(sorted[k]);
    }
    const float mean = static_cast<float>(sum / static_cast<double>(kPoseCaptureSamples));

    double varSum = 0.0;
    for (uint8_t k = 0; k < kPoseCaptureSamples; ++k) {
      const double d = static_cast<double>(sorted[k] - mean);
      varSum += d * d;
    }
    const float stddev = static_cast<float>(sqrt(varSum / static_cast<double>(kPoseCaptureSamples)));

    // Sort for median
    for (uint8_t i = 1; i < kPoseCaptureSamples; ++i) {
      const float key = sorted[i];
      int8_t p = static_cast<int8_t>(i) - 1;
      while (p >= 0 && sorted[p] > key) {
        sorted[p + 1] = sorted[p];
        --p;
      }
      sorted[p + 1] = key;
    }
    const float med = 0.5f * (sorted[kPoseCaptureSamples / 2 - 1] + sorted[kPoseCaptureSamples / 2]);

    gPoseCap.meanV[j] = mean;
    gPoseCap.medV[j]  = med;
    gPoseCap.stdV[j]  = stddev;

    if (gPoseCap.anyInvalid[j] || stddev > kPoseMaxStdV) {
      gPoseCap.estAngleDeg[j] = NAN;
      allOk = false;
    } else {
      gPoseCap.estAngleDeg[j] = voltageToServoAngleDeg(gJoints[j].cal, med);
      if (!isfinite(gPoseCap.estAngleDeg[j])) {
        allOk = false;
      }
    }
  }

  gPoseCap.lastValid = allOk;
  if (allOk) {
    gFaultMask &= static_cast<uint16_t>(~kFaultPoseUnstable);
    gState = STATE_DISARMED;
  } else {
    gFaultMask |= kFaultPoseUnstable;
    gState = STATE_FAULT;
    sendFaultEvent(gPoseCap.reqSeq, "POSE_UNSTABLE_OR_INVALID_ADC");
  }
  sendPoseReport(gPoseCap.reqSeq);
  sendHardwareStatus();
}

// ----------------------------------------------------------------------------
// Stage 4: Capture Current Physical Pose as Volatile Session HOME
// ----------------------------------------------------------------------------
void captureSlaveHome(uint32_t reqSeq)
{
  if (gState == STATE_ESTOP || gState == STATE_ARMING ||
      gState == STATE_READY || gState == STATE_TELEOPERATION) {
    sendFaultEvent(reqSeq, "CAPTURE_HOME_REJECTED_STATE");
    return;
  }
  if (!gPoseCap.lastValid) {
    sendFaultEvent(reqSeq, "CAPTURE_HOME_REQUIRES_READ_POSE");
    return;
  }

  // Initialize ALL controller internal states from measured physical pose (ZERO arbitrary values!)
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    JointController& jc = gJoints[j];
    const float q0 = gPoseCap.estAngleDeg[j];
    jc.sessionHomeDeg     = q0;
    jc.homeCaptured       = true;
    jc.requestedTargetDeg = q0;
    jc.rampedSetpointDeg  = q0;
    jc.prevMeasFiltDeg    = q0;
    jc.cmdVelDegS         = 0.0f;
    jc.cmdAccDegS2        = 0.0f;
    jc.trackingErrorDeg   = 0.0f;
    jc.trackingErrTicks   = 0;
    jc.velRunawayTicks    = 0;
    // Reset all PID integrator and derivative histories
    jc.pidIntegral        = 0.0f;
    jc.pidPrevErr         = 0.0f;
    jc.pidCorrectionDeg   = 0.0f;
  }

  // Stage 4 -> Stage 6 (WAIT_FOR_ARMING); PWM remains strictly INHIBITED!
  gState = STATE_HOME_CAPTURED;
  sendCalibrationStatus();
  gState = STATE_WAIT_FOR_ARMING;
  sendHardwareStatus();
}

// ----------------------------------------------------------------------------
// Stage 7: Bumpless Enable (One Joint or Masked Subset, Operator Confirmed)
// ----------------------------------------------------------------------------
void handleArmRequest(uint32_t reqSeq, uint8_t jointMask, bool operatorConfirmed)
{
  if (!operatorConfirmed) {
    sendFaultEvent(reqSeq, "ARM_REJECTED_NOT_CONFIRMED");
    return;
  }
  if (gState == STATE_ESTOP || isHardwareEstopActive()) {
    sendFaultEvent(reqSeq, "ARM_REJECTED_ESTOP");
    return;
  }
  if (gState == STATE_FAULT || gFaultMask != 0U) {
    sendFaultEvent(reqSeq, "ARM_REJECTED_ACTIVE_FAULT");
    return;
  }
  if (!gPcaDetected) {
    sendFaultEvent(reqSeq, "ARM_REJECTED_NO_PCA9685");
    return;
  }
  const uint8_t validMask = static_cast<uint8_t>(jointMask & 0x0FU);
  // Hard safety lock on J6 (bit 3): cannot arm until gear ratio & per-joint cal are confirmed!
  if ((validMask & 0x08U) != 0U && (!gJ6CommissioningUnlocked || !gJoints[3].cal.calValid)) {
    sendFaultEvent(reqSeq, "ARM_REJECTED_J6_NOT_COMMISSIONED");
    return;
  }
  if (validMask == 0U) {
    sendFaultEvent(reqSeq, "ARM_REJECTED_EMPTY_MASK");
    return;
  }

  // Verify HOME captured & live feedback valid on every joint requested to arm
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    if ((validMask & (1U << j)) == 0U) continue;
    if (!gJoints[j].homeCaptured) {
      sendFaultEvent(reqSeq, "ARM_REJECTED_NO_SLAVE_HOME");
      return;
    }
    if (!gJoints[j].feedbackValid || !isfinite(gJoints[j].measAngleFiltDeg)) {
      sendFaultEvent(reqSeq, "ARM_REJECTED_INVALID_FEEDBACK");
      return;
    }
    const float qNow = gJoints[j].measAngleFiltDeg;
    if (qNow < gJoints[j].cal.mechMinDeg || qNow > gJoints[j].cal.mechMaxDeg) {
      sendFaultEvent(reqSeq, "ARM_REJECTED_OUTSIDE_MECH_LIMITS");
      return;
    }
  }

  // Keep unused channels (CH3..CH15) and non-masked channels strictly FULL-OFF
  for (uint8_t ch = 0; ch < 16U; ++ch) {
    if (ch >= kNumJoints || (validMask & (1U << ch)) == 0U) {
      (void)pcaSetChannelFullOff(ch);
      if (ch < kNumJoints) {
        gJoints[ch].pwmEnabled = false;
        gJoints[ch].appliedPwmUs = 0;
        gJoints[ch].appliedPcaCount = 0;
      }
    }
  }

  // Preload exact calibrated PWM matching current physical measured position BEFORE enabling OE
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    if ((validMask & (1U << j)) == 0U) continue;
    JointController& jc = gJoints[j];
    const float qNow = jc.measAngleFiltDeg;
    jc.armInitialMeasDeg  = qNow;
    jc.bumplessJumpTicks  = 0;
    jc.requestedTargetDeg = qNow;
    jc.rampedSetpointDeg  = qNow;
    jc.cmdVelDegS         = 0.0f;
    jc.cmdAccDegS2        = 0.0f;
    jc.pidIntegral        = 0.0f;
    jc.pidPrevErr         = 0.0f;
    jc.pidCorrectionDeg   = 0.0f;
    jc.trackingErrTicks   = 0;
    jc.velRunawayTicks    = 0;
    jc.pwmEnabled         = true;
    if (!applyJointPwmSafe(j, qNow)) {
      enterFaultState(kFaultPcaMissing, true, reqSeq, "ARM_PCA_WRITE_FAILED");
      return;
    }
  }

  setOeInhibit(false);
  gArmedMask      = validMask;
  gPendingArmMask = validMask;
  gBumplessTicks  = 0;
  gLastValidCmdMs = millis();
  gState          = STATE_ARMING;
  sendHardwareStatus();
}

// ----------------------------------------------------------------------------
// 50 Hz Velocity- & Acceleration-Limited Motion Controller (Section 8 & 13)
// ----------------------------------------------------------------------------
void stepJointMotionControl(float dtSec)
{
  const SpeedProfile& prof = kSpeedProfiles[gProfileId];

  for (uint8_t j = 0; j < kNumJoints; ++j) {
    JointController& jc = gJoints[j];
    const float gearR   = gJointGearRatios[j];
    float maxVel  = fminf(kServoHardMaxVelDegS,   prof.maxVelDegS   * gearR);
    float maxAcc  = fminf(kServoHardMaxAccDegS2,  prof.maxAccDegS2  * gearR);
    float maxJerk = fminf(kServoHardMaxJerkDegS3, prof.maxJerkDegS3 * gearR);
    // Conservative J6 commissioning speed/accel/jerk cap until higher profile validated
    if (j == 3U && gProfileId <= 1U) {
      maxVel  = fminf(maxVel,  kJ6CommMaxVelDegS);
      maxAcc  = fminf(maxAcc,  kJ6CommMaxAccDegS2);
      maxJerk = fminf(maxJerk, kJ6CommMaxJerkDegS3);
    }

    // Estimate actual physical velocity over 200 ms window (suppresses H-bridge ADC ripple)
    if (jc.feedbackValid && isfinite(jc.measAngleFiltDeg) && jc.filtHistCount >= kVelWindowTicks) {
      const float oldestAngle = jc.filtHistory[jc.filtHistIdx];  // oldest slot in full ring
      const float winSec = static_cast<float>(kVelWindowTicks) * dtSec;
      const float winVel = (jc.measAngleFiltDeg - oldestAngle) / winSec;
      jc.measVelDegS = 0.30f * winVel + 0.70f * jc.measVelDegS;
    } else {
      jc.measVelDegS = 0.0f;
    }

    if (!jc.pwmEnabled) {
      jc.trackingErrorDeg = 0.0f;
      continue;
    }

    // Abort immediately if feedback becomes invalid while armed
    if (!jc.feedbackValid) {
      enterFaultState(jointAdcFaultBit(j), true, gTxSeq, "FEEDBACK_LOST_WHILE_ARMED");
      return;
    }

    // Bumpless enable jump monitor during STATE_ARMING:
    //  - Instant hard cutoff (>18 deg) from tick 0 protects against miscalibrated slams
    //  - Settled jump check (>5 deg sustained for 3 ticks after 80 ms H-bridge turn-on blanking)
    if (gState == STATE_ARMING) {
      const float jump = fabsf(jc.measAngleFiltDeg - jc.armInitialMeasDeg);
      if (jump > kBumplessHardJumpDeg) {
        enterFaultState(kFaultBumplessJump, true, gTxSeq, "BUMPLESS_ENABLE_HARD_JUMP");
        return;
      }
      if (gBumplessTicks >= kBumplessBlankTicks) {
        if (jump > kBumplessMaxJumpDeg) {
          if (++jc.bumplessJumpTicks >= kBumplessTripConfirm) {
            enterFaultState(kFaultBumplessJump, true, gTxSeq, "BUMPLESS_ENABLE_UNEXPECTED_JUMP");
            return;
          }
        } else {
          jc.bumplessJumpTicks = 0;
        }
      }
      // Hold initial measured position during bumpless verification window
      if (!applyJointPwmSafe(j, jc.rampedSetpointDeg)) {
        enterFaultState(kFaultPcaMissing, true, gTxSeq, "PCA_WRITE_FAIL_ARMING");
        return;
      }
      continue;
    }

    // Determine effective target (freeze if READY or PAUSED)
    float effTarget = jc.rampedSetpointDeg;
    if (gState == STATE_TELEOPERATION && isfinite(jc.requestedTargetDeg)) {
      effTarget = jc.requestedTargetDeg;
    }

    // Apply BOTH calibrated mechanical limits AND commissioning envelope around session HOME
    float lo = jc.cal.mechMinDeg;
    float hi = jc.cal.mechMaxDeg;
    if (jc.homeCaptured && isfinite(jc.sessionHomeDeg)) {
      const float envLo = jc.sessionHomeDeg - jc.cal.envelopeHalfDeg;
      const float envHi = jc.sessionHomeDeg + jc.cal.envelopeHalfDeg;
      if (envLo > lo) lo = envLo;
      if (envHi < hi) hi = envHi;
    }
    if (effTarget < lo) effTarget = lo;
    if (effTarget > hi) effTarget = hi;

    // Real-time 3rd-order Jerk-Limited S-Curve trajectory generator (zero start/stop shock)
    const float err = effTarget - jc.rampedSetpointDeg;
    const float d   = fabsf(err);
    if (d < 0.01f && fabsf(jc.cmdVelDegS) < 0.05f && fabsf(jc.cmdAccDegS2) < 0.2f) {
      jc.rampedSetpointDeg = effTarget;
      jc.cmdVelDegS  = 0.0f;
      jc.cmdAccDegS2 = 0.0f;
    } else {
      // Conservative C1-continuous jerk-limited braking envelope (zero-overshoot flare headroom)
      const float aB = 0.80f * maxAcc;
      const float jB = 0.65f * maxJerk;
      const float dCrit = (aB * aB * aB) / (jB * jB);
      float vBrake = 0.0f;
      if (d <= dCrit) {
        vBrake = cbrtf(jB) * cbrtf(d * d);
      } else {
        const float halfVa = (aB * aB) / (2.0f * jB);
        vBrake = -halfVa + sqrtf(halfVa * halfVa + 2.0f * aB * d);
      }
      // Terminal linear flare eliminates d^(2/3) infinite-slope chatter near target
      const float vLin = 3.0f * d;
      if (vLin < vBrake) vBrake = vLin;
      const float speed = fminf(maxVel, vBrake);
      const float vDes  = (err >= 0.0f) ? speed : -speed;

      // Jerk-limited velocity tracking acceleration
      const float ev = vDes - jc.cmdVelDegS;
      const float aStop = sqrtf(2.0f * maxJerk * fabsf(ev));
      const float aMag  = fminf(maxAcc, fminf(aStop, fabsf(ev) / dtSec));
      const float aDes  = (fabsf(ev) > 1e-6f) ? ((ev >= 0.0f) ? aMag : -aMag) : 0.0f;

      // Strict jerk bound on acceleration change
      const float maxDa = maxJerk * dtSec;
      float da = aDes - jc.cmdAccDegS2;
      if (da >  maxDa) da =  maxDa;
      if (da < -maxDa) da = -maxDa;

      float aNext = jc.cmdAccDegS2 + da;
      if (aNext >  maxAcc) aNext =  maxAcc;
      if (aNext < -maxAcc) aNext = -maxAcc;

      // Midpoint integration (smooth C2 position, bell-shaped velocity)
      float vNext = jc.cmdVelDegS + 0.5f * (jc.cmdAccDegS2 + aNext) * dtSec;
      if (vNext >  maxVel) vNext =  maxVel;
      if (vNext < -maxVel) vNext = -maxVel;

      float pNext = jc.rampedSetpointDeg + 0.5f * (jc.cmdVelDegS + vNext) * dtSec;
      if (pNext < lo) {
        pNext = lo; vNext = 0.0f; aNext = 0.0f;
      } else if (pNext > hi) {
        pNext = hi; vNext = 0.0f; aNext = 0.0f;
      }

      jc.cmdAccDegS2       = aNext;
      jc.cmdVelDegS        = vNext;
      jc.rampedSetpointDeg = pNext;
    }

    // Separate tracking_error = ramped_setpoint - measured_position (Section 19)
    jc.trackingErrorDeg = jc.rampedSetpointDeg - jc.measAngleFiltDeg;

    // Fault detection: excessive tracking error
    // While actively stepping, MG996R current across shared GND can add transient +500..650 mV
    // (~50-65 deg) offset; enforce tight 18 deg check once settled and 75 deg hard guard while moving.
    const float activeErrLimit = (fabsf(jc.cmdVelDegS) > 0.2f) ? 75.0f : 18.0f;
    if (fabsf(jc.trackingErrorDeg) > activeErrLimit) {
      if (++jc.trackingErrTicks >= kFaultDebounceTicks) {
        enterFaultState(kFaultTrackingErr, false, gTxSeq, "TRACKING_ERROR_EXCEEDED");
        return;
      }
    } else {
      jc.trackingErrTicks = 0;
    }

    // Fault detection: excessive physical velocity (stick-slip / runaway, scaled per joint)
    const float velRunawayLimit = fmaxf(kMaxMeasuredVelDegS, 2.0f * maxVel);
    if (fabsf(jc.measVelDegS) > velRunawayLimit) {
      if (++jc.velRunawayTicks >= kFaultDebounceTicks) {
        enterFaultState(kFaultVelRunaway, true, gTxSeq, "PHYSICAL_VELOCITY_RUNAWAY");
        return;
      }
    } else {
      jc.velRunawayTicks = 0;
    }

    // Final commanded servo angle: Mode A (default, PID OFF) vs Mode B (experimental PID)
    float finalCmdDeg = jc.rampedSetpointDeg;
    if (gControlMode == MODE_EXTERNAL_PID_EXPERIMENTAL && gExternalPidUnlocked) {
      const float pTerm = jc.pidKp * jc.trackingErrorDeg;
      const float dTerm = jc.pidKd * ((jc.trackingErrorDeg - jc.pidPrevErr) / dtSec);
      const float candidateI = jc.pidIntegral + jc.pidKi * jc.trackingErrorDeg * dtSec;
      const float rawCorr = pTerm + candidateI + dTerm;
      // Anti-windup clamping
      if (fabsf(rawCorr) <= jc.pidMaxCorrDeg) {
        jc.pidIntegral = candidateI;
        jc.pidCorrectionDeg = rawCorr;
      } else {
        jc.pidCorrectionDeg = (rawCorr > 0.0f) ? jc.pidMaxCorrDeg : -jc.pidMaxCorrDeg;
      }
      jc.pidPrevErr = jc.trackingErrorDeg;
      finalCmdDeg = jc.rampedSetpointDeg + jc.pidCorrectionDeg;
      if (finalCmdDeg < lo) finalCmdDeg = lo;
      if (finalCmdDeg > hi) finalCmdDeg = hi;
    } else {
      jc.pidCorrectionDeg = 0.0f;
    }

    if (!applyJointPwmSafe(j, finalCmdDeg)) {
      enterFaultState(kFaultPcaMissing, true, gTxSeq, "PCA_WRITE_FAIL_RUN");
      return;
    }
  }

  // Advance ARMING -> READY once bumpless window passes cleanly
  if (gState == STATE_ARMING) {
    if (++gBumplessTicks >= kBumplessCheckTicks) {
      gState = STATE_READY;
      sendHardwareStatus();
    }
  }
}

// ----------------------------------------------------------------------------
// Non-Blocking CRC16 Serial Command Parser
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
    gLastValidCmdMs = millis();
    char payload[64];
    snprintf(payload, sizeof(payload), "HEARTBEAT,SLAVE,%lu,%lu",
             static_cast<unsigned long>(seq), static_cast<unsigned long>(millis()));
    sendFramed(payload);
  } else if (strcmp(cmd, "HW_CHECK") == 0) {
    uint32_t seq = 0;
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), seq);
    if (gArmedMask == 0U && gState != STATE_ESTOP) {
      gState = STATE_HARDWARE_CHECK;
      const bool pcaOk = pcaProbeAndInitSafe();
      for (uint8_t j = 0; j < kNumJoints; ++j) {
        readFeedbackChannel(j, micros());
      }
      gState = (pcaOk && gFaultMask == 0U) ? STATE_DISARMED : STATE_FAULT;
      sendHardwareStatus();
      sendCalibrationStatus();
    } else {
      sendFaultEvent(seq, "HW_CHECK_REQUIRES_DISARMED");
    }
  } else if (strcmp(cmd, "READ_POSE") == 0) {
    uint32_t seq = 0;
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), seq);
    startPoseCapture(seq);
  } else if (strcmp(cmd, "CAPTURE_SLAVE_HOME") == 0) {
    uint32_t seq = 0;
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), seq);
    captureSlaveHome(seq);
  } else if (strcmp(cmd, "ARM_REQUEST") == 0) {
    uint32_t seq = 0, mask = 0, confirmed = 0;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), mask) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), confirmed)) {
      handleArmRequest(seq, static_cast<uint8_t>(mask), confirmed == 1U);
    }
  } else if (strcmp(cmd, "DISARM_REQUEST") == 0) {
    enterDisarmedState();
  } else if (strcmp(cmd, "ENABLE_TELEOP") == 0) {
    uint32_t seq = 0, en = 0;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), en)) {
      if (en == 1U) {
        if ((gState == STATE_READY || gState == STATE_PAUSED) && gArmedMask != 0U && gFaultMask == 0U) {
          gLastValidCmdMs = millis();
          gState = STATE_TELEOPERATION;
          sendHardwareStatus();
        } else {
          sendFaultEvent(seq, "TELEOP_ENABLE_REJECTED_STATE");
        }
      } else {
        if (gState == STATE_TELEOPERATION) {
          for (uint8_t j = 0; j < kNumJoints; ++j) {
            gJoints[j].requestedTargetDeg = gJoints[j].rampedSetpointDeg;
          }
          gState = STATE_PAUSED;
          sendHardwareStatus();
        }
      }
    }
  } else if (strcmp(cmd, "ESTOP") == 0) {
    uint32_t seq = 0, engage = 1;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), engage)) {
      if (engage != 0U) {
        enterEstopState(seq, "SW_ESTOP_ENGAGED");
      } else {
        // Release E-stop -> DISARMED only (NEVER auto-arms or auto-resumes!)
        if (!isHardwareEstopActive()) {
          gFaultMask &= static_cast<uint16_t>(~kFaultEstop);
          enterDisarmedState();
        } else {
          sendFaultEvent(seq, "HW_ESTOP_STILL_ACTIVE");
        }
      }
    }
  } else if (strcmp(cmd, "FAULT_CLEAR") == 0) {
    uint32_t seq = 0;
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), seq);
    if (gState == STATE_ESTOP || isHardwareEstopActive()) {
      sendFaultEvent(seq, "CLEAR_REJECTED_ESTOP");
    } else {
      (void)pcaInhibitAllOutputs();
      gFaultMask = 0;
      gHasRxCmdSeq = false;
      (void)pcaProbeAndInitSafe();
      for (uint8_t j = 0; j < kNumJoints; ++j) {
        gJoints[j].filter.reset();
        readFeedbackChannel(j, micros());
        gJoints[j].trackingErrTicks = 0;
        gJoints[j].velRunawayTicks  = 0;
      }
      gState = (gFaultMask == 0U) ? STATE_DISARMED : STATE_FAULT;
      sendHardwareStatus();
    }
  } else if (strcmp(cmd, "SLAVE_COMMAND") == 0) {
    // Accepts BOTH 4-DOF (seq,mask,t0,t1,t2,t3,prof,mode) and legacy 3-DOF (seq,mask,t0,t1,t2,prof,mode)
    char* toks[9] = {nullptr};
    uint8_t nTok = 0;
    while (nTok < 9U) {
      char* tk = strtok_r(nullptr, ",", &saveptr);
      if (tk == nullptr) break;
      toks[nTok++] = tk;
    }
    uint32_t seq = 0, activeMask = 0, profId = 1, ctrlMode = 0;
    float t0 = 0.0f, t1 = 0.0f, t2 = 0.0f, t3 = gJoints[3].rampedSetpointDeg;
    bool okCmd = false;
    uint8_t cmdJoints = 0;
    if (nTok == 8U) {
      okCmd = parseU32(toks[0], seq) && parseU32(toks[1], activeMask) &&
              parseFloat(toks[2], t0) && parseFloat(toks[3], t1) &&
              parseFloat(toks[4], t2) && parseFloat(toks[5], t3) &&
              parseU32(toks[6], profId) && parseU32(toks[7], ctrlMode);
      cmdJoints = 4U;
    } else if (nTok == 7U) {
      okCmd = parseU32(toks[0], seq) && parseU32(toks[1], activeMask) &&
              parseFloat(toks[2], t0) && parseFloat(toks[3], t1) &&
              parseFloat(toks[4], t2) && parseU32(toks[5], profId) &&
              parseU32(toks[6], ctrlMode);
      cmdJoints = 3U;
    }
    if (okCmd) {
      if (gHasRxCmdSeq && seq <= gLastRxCmdSeq && (gLastRxCmdSeq - seq) < 100000UL) {
        return;
      }
      gHasRxCmdSeq    = true;
      gLastRxCmdSeq   = seq;
      gLastValidCmdMs = millis();
      if (gState == STATE_TELEOPERATION) {
        const float targets[kNumJoints] = {t0, t1, t2, t3};
        for (uint8_t j = 0; j < cmdJoints; ++j) {
          if (((activeMask & gArmedMask) & (1U << j)) != 0U) {
            gJoints[j].requestedTargetDeg = targets[j];
          }
        }
      }
    }
  } else if (strcmp(cmd, "UNLOCK_J6_COMMISSIONING") == 0) {
    // Format: UNLOCK_J6_COMMISSIONING,<seq>,<gear_ratio>,<operator_confirmed:1>
    uint32_t seq = 0, confirmed = 0;
    float ratio = 0.0f;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseFloat(strtok_r(nullptr, ",", &saveptr), ratio) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), confirmed)) {
      if (gArmedMask != 0U || confirmed != 1U || ratio < 0.5f || ratio > 20.0f) {
        sendFaultEvent(seq, "J6_UNLOCK_REJECTED");
      } else if (!gJoints[3].cal.calValid) {
        sendFaultEvent(seq, "J6_UNLOCK_REQUIRES_CALIBRATION");
      } else {
        gJointGearRatios[3] = ratio;
        gJ6CommissioningUnlocked = true;
        sendHardwareStatus();
        sendCalibrationStatus();
      }
    }
  } else if (strcmp(cmd, "GRIPPER_PWM") == 0) {
    // Independent open-loop gripper actuator on CH4 (NO analog feedback sensor).
    // Format: GRIPPER_PWM,<seq>,<pwm_us 0|600..2400>,<operator_confirmed:1>
    uint32_t seq = 0, pwm = 0, confirmed = 0;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), pwm) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), confirmed)) {
      if (confirmed != 1U || (pwm != 0U && (pwm < 600U || pwm > 2400U))) {
        sendFaultEvent(seq, "GRIPPER_PWM_BAD_ARGS");
      } else if (gState == STATE_ESTOP || gState == STATE_FAULT || isHardwareEstopActive() || !gPcaDetected) {
        sendFaultEvent(seq, "GRIPPER_PWM_REJECTED_STATE");
      } else if (pwm == 0U) {
        (void)pcaSetChannelFullOff(kGripperPcaChannel);
        gGripperAppliedPwmUs = 0;
      } else {
        const uint16_t cnt = pwmUsToPcaCount(static_cast<uint16_t>(pwm));
        if (pcaWriteChannelRaw(kGripperPcaChannel, 0U, cnt)) {
          setOeInhibit(false);
          gGripperAppliedPwmUs = static_cast<uint16_t>(pwm);
        } else {
          enterFaultState(kFaultPcaMissing, true, seq, "GRIPPER_PCA_WRITE_FAILED");
        }
      }
    }
  } else if (strcmp(cmd, "SET_PROFILE") == 0) {
    uint32_t seq = 0, profId = 1;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), profId) &&
        profId < kNumProfiles) {
      if (gState == STATE_DISARMED || gState == STATE_WAIT_FOR_ARMING ||
          gState == STATE_READY || gState == STATE_PAUSED) {
        gProfileId = static_cast<uint8_t>(profId);
        sendHardwareStatus();
      } else {
        sendFaultEvent(seq, "SET_PROFILE_REJECTED_STATE");
      }
    }
  } else if (strcmp(cmd, "SET_ENVELOPE") == 0) {
    uint32_t seq = 0, jIdx = 0;
    float halfDeg = 5.0f;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), jIdx) &&
        parseFloat(strtok_r(nullptr, ",", &saveptr), halfDeg) &&
        jIdx < kNumJoints && halfDeg >= 1.0f && halfDeg <= 90.0f) {
      if (gArmedMask == 0U || gState == STATE_PAUSED || gState == STATE_READY) {
        gJoints[jIdx].cal.envelopeHalfDeg = halfDeg;
        sendCalibrationStatus();
      }
    }
  } else if (strcmp(cmd, "SET_WATCHDOG") == 0) {
    uint32_t seq = 0, timeoutMs = 250, action = 0;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), timeoutMs) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), action) &&
        timeoutMs >= 100UL && timeoutMs <= 2000UL && action <= 1U) {
      gWatchdogTimeoutMs = timeoutMs;
      gWatchdogAction    = static_cast<WatchdogSafeAction>(action);
      sendHardwareStatus();
    }
  } else if (strcmp(cmd, "SET_CAL_PROFILE") == 0) {
    uint32_t seq = 0, jIdx = 0, pwm0 = 500, pwm180 = 2500, valid = 0;
    float v0 = 0, v180 = 0, mMin = 15.0f, mMax = 165.0f, dir = 1.0f;
    if (gArmedMask != 0U) {
      sendFaultEvent(seq, "CAL_UPDATE_REQUIRES_DISARMED");
    } else if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
               parseU32(strtok_r(nullptr, ",", &saveptr), jIdx) &&
               parseFloat(strtok_r(nullptr, ",", &saveptr), v0) &&
               parseFloat(strtok_r(nullptr, ",", &saveptr), v180) &&
               parseU32(strtok_r(nullptr, ",", &saveptr), pwm0) &&
               parseU32(strtok_r(nullptr, ",", &saveptr), pwm180) &&
               parseFloat(strtok_r(nullptr, ",", &saveptr), mMin) &&
               parseFloat(strtok_r(nullptr, ",", &saveptr), mMax) &&
               parseFloat(strtok_r(nullptr, ",", &saveptr), dir) &&
               parseU32(strtok_r(nullptr, ",", &saveptr), valid) &&
               jIdx < kNumJoints && fabsf(v0 - v180) > 0.2f &&
               pwm0 >= 500 && pwm180 <= 2500 && mMin < mMax) {
      JointCalibration& c = gJoints[jIdx].cal;
      c.vAt0Deg    = v0;
      c.vAt180Deg  = v180;
      c.pwmAt0Us   = static_cast<uint16_t>(pwm0);
      c.pwmAt180Us = static_cast<uint16_t>(pwm180);
      c.mechMinDeg = mMin;
      c.mechMaxDeg = mMax;
      c.direction  = (dir < 0.0f) ? -1.0f : 1.0f;
      c.calValid   = (valid != 0U);
      sendCalibrationStatus();
    }
  } else if (strcmp(cmd, "SAVE_CAL_NVS") == 0) {
    uint32_t seq = 0;
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), seq);
    if (gArmedMask != 0U) {
      sendFaultEvent(seq, "SAVE_NVS_REQUIRES_DISARMED");
    } else if (saveCalibrationToNvs()) {
      sendCalibrationStatus();
    } else {
      sendFaultEvent(seq, "NVS_SAVE_FAILED");
    }
  } else if (strcmp(cmd, "CALIBRATION_STATUS") == 0) {
    sendCalibrationStatus();
  } else if (strcmp(cmd, "CAL_PWM") == 0) {
    // Raw single-joint PWM for supervised servo characterization (STATE_CALIBRATION).
    // Format: CAL_PWM,<seq>,<joint 0..2>,<pwm_us 0|500..2500>,<operator_confirmed>
    // pwm_us = 0 -> channel FULL-OFF. Must be refreshed within the watchdog timeout.
    uint32_t seq = 0, jIdx = 99, pwm = 0, confirmed = 0;
    if (!(parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
          parseU32(strtok_r(nullptr, ",", &saveptr), jIdx) &&
          parseU32(strtok_r(nullptr, ",", &saveptr), pwm) &&
          parseU32(strtok_r(nullptr, ",", &saveptr), confirmed))) {
      return;
    }
    if (confirmed != 1U || jIdx >= kNumJoints || (pwm != 0U && (pwm < 500U || pwm > 2500U))) {
      sendFaultEvent(seq, "CAL_PWM_BAD_ARGS");
      return;
    }
    if (gState == STATE_ESTOP || isHardwareEstopActive()) {
      sendFaultEvent(seq, "CAL_PWM_REJECTED_ESTOP");
      return;
    }
    if (gState == STATE_ARMING || gState == STATE_READY ||
        gState == STATE_TELEOPERATION || gState == STATE_PAUSED || gState == STATE_FAULT) {
      sendFaultEvent(seq, "CAL_PWM_REJECTED_STATE");
      return;
    }
    if (!gPcaDetected) {
      sendFaultEvent(seq, "CAL_PWM_REJECTED_NO_PCA9685");
      return;
    }
    if (gState != STATE_CALIBRATION || gCalJoint != static_cast<int8_t>(jIdx)) {
      // Entering calibration (or switching joint): force every channel FULL-OFF first
      (void)pcaInhibitAllOutputs();
      gPoseCap.active = false;
      gCalJoint = static_cast<int8_t>(jIdx);
      gState = STATE_CALIBRATION;
    }
    JointController& jc = gJoints[jIdx];
    gLastValidCmdMs = millis();
    if (pwm == 0U) {
      (void)pcaSetChannelFullOff(jc.pcaChannel);
      jc.pwmEnabled = false;
      jc.appliedPwmUs = 0;
      jc.appliedPcaCount = 0;
      gArmedMask = 0;
    } else {
      const uint16_t count = pwmUsToPcaCount(static_cast<uint16_t>(pwm));
      if (!pcaWriteChannelRaw(jc.pcaChannel, 0U, count)) {
        enterFaultState(kFaultPcaMissing, true, seq, "CAL_PWM_PCA_WRITE_FAILED");
        return;
      }
      setOeInhibit(false);
      jc.pwmEnabled = true;
      jc.appliedPwmUs = static_cast<uint16_t>(pwm);
      jc.appliedPcaCount = count;
      gArmedMask = static_cast<uint8_t>(1U << jIdx);
    }
  } else if (strcmp(cmd, "SET_ADC_RATE") == 0) {
    // Configure non-blocking ADC acquisition frequency: 200, 500, or 1000 Hz
    uint32_t seq = 0, hz = 500;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), hz) &&
        (hz == 200UL || hz == 500UL || hz == 1000UL)) {
      gAdcPeriodUs = 1000000UL / hz;
      gMeasAdcHz   = static_cast<float>(hz);
      const uint8_t qvWin = (hz == 200UL) ? 6U : ((hz == 1000UL) ? 16U : 12U);
      for (uint8_t j = 0; j < kNumJoints; ++j) {
        gJoints[j].filter.params.persistentFaultSamples = static_cast<uint16_t>(hz / 4UL); // 250 ms
        gJoints[j].filter.params.qvWindow = qvWin;
        gJoints[j].filter.reset();
      }
      sendAdcStats(0);
    }
  } else if (strcmp(cmd, "SET_FILTER_CFG") == 0) {
    // Format: SET_FILTER_CFG,<seq>,<med_n:1|3|5|7|9>,<hampel_en:0|1>,<hampel_n>,<hampel_k>,<aema_en:0|1>,<a_stat>,<a_mov>[,<qv_en:0|1>,<qv_win:4..16>]
    uint32_t seq = 0, medN = 5, hEn = 1, hN = 7, aEn = 1;
    float hK = 3.0f, aStat = 0.15f, aMov = 0.60f;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), medN) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), hEn) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), hN) &&
        parseFloat(strtok_r(nullptr, ",", &saveptr), hK) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), aEn) &&
        parseFloat(strtok_r(nullptr, ",", &saveptr), aStat) &&
        parseFloat(strtok_r(nullptr, ",", &saveptr), aMov) &&
        medN >= 1U && medN <= 9U && hN >= 3U && hN <= 9U &&
        aStat > 0.01f && aStat <= 1.0f && aMov > 0.01f && aMov <= 1.0f) {
      uint32_t qvEn = 1, qvWin = 12;
      const bool hasQvEn  = parseU32(strtok_r(nullptr, ",", &saveptr), qvEn);
      const bool hasQvWin = parseU32(strtok_r(nullptr, ",", &saveptr), qvWin);
      for (uint8_t j = 0; j < kNumJoints; ++j) {
        auto& p = gJoints[j].filter.params;
        p.useMedian       = (medN > 1U);
        p.medianWindow    = static_cast<uint8_t>(medN);
        p.useHampel       = (hEn != 0U);
        p.hampelWindow    = static_cast<uint8_t>(hN);
        p.hampelNSigma    = hK;
        p.useAdaptiveEma  = (aEn != 0U);
        p.alphaStationary = aStat;
        p.alphaMoving     = aMov;
        if (hasQvEn)  p.useQuietValley = (qvEn != 0U);
        if (hasQvWin && qvWin >= 4U && qvWin <= surgisuture::kQvMaxWindow) {
          p.qvWindow = static_cast<uint8_t>(qvWin);
        }
        gJoints[j].filter.reset();
        gJoints[j].filter.resetCounters();
      }
      sendAdcStats(0);
    }
  } else if (strcmp(cmd, "ADC_STATS") == 0) {
    uint32_t seq = 0, jIdx = 0;
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), seq);
    (void)parseU32(strtok_r(nullptr, ",", &saveptr), jIdx);
    if (jIdx < kNumJoints) {
      sendAdcStats(static_cast<uint8_t>(jIdx));
    }
  } else if (strcmp(cmd, "ADC_BURST") == 0) {
    // Non-blocking high-rate diagnostic RAM capture: ADC_BURST,<seq>,<joint>,<count 10..250>
    uint32_t seq = 0, jIdx = 0, cnt = 200;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), jIdx) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), cnt) &&
        jIdx < kNumJoints && cnt >= 10UL && cnt <= kMaxBurstSamples) {
      gBurstCap.jointIdx    = static_cast<uint8_t>(jIdx);
      gBurstCap.targetCount = static_cast<uint16_t>(cnt);
      gBurstCap.captured    = 0;
      gBurstCap.drained     = 0;
      gBurstCap.draining    = false;
      gBurstCap.startUs     = micros();
      gBurstCap.capturing   = true;
    }
  } else if (strcmp(cmd, "SET_DIAG_STREAM") == 0) {
    uint32_t seq = 0, en = 0;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), en)) {
      gDiagStreamEnabled = (en != 0U);
      sendAdcStats(0);
    }
  } else if (strcmp(cmd, "SET_PID_MODE") == 0) {
    uint32_t seq = 0, en = 0;
    float kp = 0, ki = 0, kd = 0, maxCorr = 3.0f;
    if (parseU32(strtok_r(nullptr, ",", &saveptr), seq) &&
        parseU32(strtok_r(nullptr, ",", &saveptr), en) &&
        parseFloat(strtok_r(nullptr, ",", &saveptr), kp) &&
        parseFloat(strtok_r(nullptr, ",", &saveptr), ki) &&
        parseFloat(strtok_r(nullptr, ",", &saveptr), kd) &&
        parseFloat(strtok_r(nullptr, ",", &saveptr), maxCorr)) {
      if (en == 0U) {
        gControlMode = MODE_POSITION_WITH_FEEDBACK;
        gExternalPidUnlocked = false;
      } else if (gState == STATE_DISARMED || gState == STATE_PAUSED) {
        gExternalPidUnlocked = true;
        gControlMode = MODE_EXTERNAL_PID_EXPERIMENTAL;
        for (uint8_t j = 0; j < kNumJoints; ++j) {
          gJoints[j].pidKp = kp;
          gJoints[j].pidKi = ki;
          gJoints[j].pidKd = kd;
          gJoints[j].pidMaxCorrDeg = fminf(fmaxf(maxCorr, 0.5f), 8.0f);
          gJoints[j].pidIntegral = 0.0f;  // Bumpless switchover
          gJoints[j].pidPrevErr  = 0.0f;
        }
      }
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
// Stage 1 — BOOT & Stage 2 — HARDWARE_CHECK (ZERO PWM COMMANDED!)
// ----------------------------------------------------------------------------
void setup()
{
  // CRITICAL: Keep Bluetooth/Wi-Fi OFF so ADC2 (GPIO26=J1, GPIO25=J2) works cleanly!
  btStop();

  // Immediately inhibit optional OE pin BEFORE anything else
  if (kPcaOePin >= 0) {
    digitalWrite(kPcaOePin, HIGH);
    pinMode(kPcaOePin, OUTPUT);
    digitalWrite(kPcaOePin, HIGH);
  }
  if (kHwEstopSensePin >= 0) {
    pinMode(kHwEstopSensePin, INPUT_PULLUP);
  }

  gState = STATE_BOOT;

  Serial.begin(kSerialBaud);
  Serial.setTimeout(2);

  // Configure 12-bit ADC for actual physical feedback GPIOs (26=J1, 25=J2, 33=J3, 32=J6)
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    gJoints[j].pcaChannel = kPcaChannels[j];
    gJoints[j].adcPin     = kFeedbackAdcPins[j];
    pinMode(gJoints[j].adcPin, INPUT);
    analogSetPinAttenuation(gJoints[j].adcPin, ADC_11db);
  }

  // Full 37-point J1 sweep calibration (2026-12-14: 500..2500 us @ 5 deg, R^2=0.99943)
  // J2 & J3 remain unvalidated until individually calibrated.
  gJoints[0].cal.vAt0Deg   = 2.7773f;
  gJoints[0].cal.vAt180Deg = 0.9823f;
  gJoints[0].cal.calValid  = true;
  // J6 conservative commissioning envelope (+-2.0 deg) & strictly unvalidated until commissioned!
  gJoints[3].cal.envelopeHalfDeg = kJ6CommInitEnvelopeDeg;
  gJoints[3].cal.calValid        = false;

  // Load permanent servo calibration from NVS if previously saved (never auto-writes)
  loadCalibrationFromNvs();

  // Initialize I2C and PCA9685 with ALL 16 channels strictly FULL-OFF
  Wire.begin(kI2cSdaPin, kI2cSclPin);
  Wire.setClock(kI2cFreqHz);

  gState = STATE_HARDWARE_CHECK;
  const bool pcaOk = pcaProbeAndInitSafe();

  delay(20);
  // Perform initial passive ADC check (no PWM active!)
  const uint32_t bootUs = micros();
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    readFeedbackChannel(j, bootUs);
  }

  if (isHardwareEstopActive()) {
    gFaultMask |= kFaultEstop;
    gState = STATE_ESTOP;
  } else if (pcaOk && gFaultMask == 0U) {
    gState = STATE_DISARMED;
  } else {
    gState = STATE_FAULT;
  }

  gLastControlUs  = micros();
  gPrevTickUs     = gLastControlUs;
  gLastAdcUs      = gLastControlUs;
  gPrevAdcTickUs  = gLastControlUs;
  gLastStatusMs   = millis();
  gLastValidCmdMs = millis();

  sendHardwareStatus();
  sendCalibrationStatus();
}

// ----------------------------------------------------------------------------
// Deterministic 50 Hz Real-Time Control & Passive Feedback Loop
// ----------------------------------------------------------------------------
void loop()
{
  pollSerial();

  // Hardware E-stop check (highest priority)
  if (isHardwareEstopActive() && gState != STATE_ESTOP) {
    enterEstopState(gTxSeq, "HW_ESTOP_TRIGGERED");
  }

  const uint32_t nowUs = micros();

  // Dedicated non-blocking high-rate ADC acquisition & digital filtering (default 500 Hz),
  // completely decoupled from the 50 Hz servo control and USB Serial loop.
  stepAdcAcquisition(nowUs);

  const uint32_t elapsedUs = static_cast<uint32_t>(nowUs - gLastControlUs);
  if (elapsedUs < kControlPeriodUs) {
    return;
  }

  if (elapsedUs > (2UL * kControlPeriodUs)) {
    gLastControlUs = nowUs;
  } else {
    gLastControlUs += kControlPeriodUs;
  }

  const uint32_t dtUs = static_cast<uint32_t>(nowUs - gPrevTickUs);
  gPrevTickUs = nowUs;
  const float dtSec = (dtUs > 1000UL && dtUs < 200000UL)
                        ? (static_cast<float>(dtUs) * 1e-6f)
                        : kNominalDtSec;

  // 1. Snapshot latest 500 Hz filtered angles into 50 Hz velocity history ring
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    JointController& jc = gJoints[j];
    if (jc.feedbackValid && isfinite(jc.measAngleFiltDeg)) {
      jc.filtHistory[jc.filtHistIdx] = jc.measAngleFiltDeg;
      jc.filtHistIdx = static_cast<uint8_t>((jc.filtHistIdx + 1U) % kVelWindowTicks);
      if (jc.filtHistCount < kVelWindowTicks) {
        ++jc.filtHistCount;
      }
    }
  }

  // 2. Step Stage 3 non-blocking passive pose capture if active
  if (gState == STATE_READ_CURRENT_POSE && gPoseCap.active) {
    stepPoseCapture();
  }

  // 3. Independent local ESP32 communication watchdog (250 ms default)
  const uint32_t nowMs = millis();
  if ((gState == STATE_TELEOPERATION || gState == STATE_READY || gState == STATE_ARMING) &&
      gArmedMask != 0U) {
    if (static_cast<uint32_t>(nowMs - gLastValidCmdMs) > gWatchdogTimeoutMs) {
      const bool inhibit = (gWatchdogAction == WD_INHIBIT_PWM);
      enterFaultState(kFaultWatchdog, inhibit, gTxSeq, "LOCAL_WATCHDOG_TIMEOUT");
    }
  }

  // 3b. Raw-PWM CALIBRATION sweep supervision: watchdog + sustained-zero/open ADC guard
  //     (brief single-tick >3.05V H-bridge spikes near 500us end-stop do not abort raw sweep;
  //      sustained <0.18V unpowered/open-circuit for 5 ticks aborts immediately).
  static uint8_t calAdcBadTicks = 0;
  if (gState == STATE_CALIBRATION) {
    if (static_cast<uint32_t>(nowMs - gLastValidCmdMs) > gWatchdogTimeoutMs) {
      gCalJoint = -1;
      calAdcBadTicks = 0;
      enterFaultState(kFaultWatchdog, true, gTxSeq, "CAL_WATCHDOG_TIMEOUT");
    } else if (gCalJoint >= 0 && gArmedMask != 0U) {
      if (gJoints[gCalJoint].voltageV < 0.180f) {
        if (++calAdcBadTicks >= 5U) {
          const uint16_t bit = jointAdcFaultBit(static_cast<uint8_t>(gCalJoint));
          gCalJoint = -1;
          calAdcBadTicks = 0;
          enterFaultState(bit, true, gTxSeq, "CAL_FEEDBACK_UNPOWERED");
        }
      } else {
        calAdcBadTicks = 0;
      }
    }
  } else {
    calAdcBadTicks = 0;
  }

  // 4. Execute motion trajectory & PWM output ONLY when in ARMING / READY / TELEOPERATION / PAUSED
  if (gState == STATE_ARMING || gState == STATE_READY ||
      gState == STATE_TELEOPERATION || gState == STATE_PAUSED) {
    stepJointMotionControl(dtSec);
  } else if (gState == STATE_CALIBRATION) {
    // Raw PWM held by CAL_PWM handler; velocity estimate still updated for telemetry
  } else {
    // Guarantee zero PWM in all non-active states (except FAULT with HOLD_CURRENT_POSE)
    if (!(gState == STATE_FAULT && gWatchdogAction == WD_HOLD_CURRENT_POSE &&
          (gFaultMask == kFaultWatchdog || gFaultMask == kFaultTrackingErr))) {
      if (gArmedMask != 0U) {
        (void)pcaInhibitAllOutputs();
      }
    }
  }

  // 5. Stream 50 Hz SLAVE_FEEDBACK continuously (supports passive monitoring & Digital Twin)
  ++gTxSeq;
  sendSlaveFeedback(nowUs);
  if (gDiagStreamEnabled) {
    sendFbDiagJ1(nowUs);
  }
  drainBurstSamples();

  // 6. Periodic 2 Hz HARDWARE_STATUS
  if (static_cast<uint32_t>(nowMs - gLastStatusMs) >= kStatusPeriodMs) {
    gLastStatusMs = nowMs;
    sendHardwareStatus();
  }
}
