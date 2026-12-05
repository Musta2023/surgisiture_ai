/*
 * SURGISUTURE AI — ESP32 Single-Servo Communication Test Firmware (GPIO 12)
 *
 * Purpose:
 *   Bench communication test between Jetson ROS 2 (surgisuture_hardware/esp32_comm_test_bridge)
 *   and one ESP32 driving a single MG996R servomotor on GPIO 12.
 *   Preserves the global SURGISUTURE AI protocol framing (CRC16-CCITT, sequence numbers,
 *   disarmed-by-default startup, slew-rate limiting, and 500 ms communication watchdog).
 *
 * Wire Protocol (115200 8N1, newline-delimited ASCII + CRC16-CCITT):
 *   RX (Jetson -> ESP32):
 *     $CMD,<seq>,<arm:0|1>,<channel>,<target_us>*<CRC16_HEX>\n
 *   TX (ESP32 -> Jetson):
 *     $ACK,<seq>,<armed:0|1>,<watchdog:0|1>,<est_us>,<crc_errs>,<status_code>*<CRC16_HEX>\n
 *
 * Hardware & Safety Notes:
 *   1. NEVER power an MG996R servo from the ESP32 3.3V or 5V USB pin.
 *      Use an independent 5V-6V power supply (with hardware E-stop switch) and common GND.
 *   2. GPIO 12 (MTDI) is a strapping pin on classic ESP32 boards: if held HIGH at reset,
 *      the ESP32 selects 1.8V flash and fails to boot. Keep GPIO 12 LOW/floating during reset
 *      (or unplug the servo signal wire if flashing/booting fails).
 *   3. Servos start DISARMED (PWM duty = 0) at boot and on any watchdog timeout.
 */

#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace
{
// Hardware configuration
constexpr uint8_t kServoGpio = 12;
constexpr uint8_t kExpectedChannel = 0;
constexpr uint32_t kSerialBaud = 115200;

// 50 Hz standard servo PWM via ESP32 LEDC (16-bit resolution -> 20000 us period)
constexpr uint32_t kPwmFreqHz = 50;
constexpr uint8_t kPwmResolutionBits = 16;
constexpr uint8_t kLedcChannel = 0;
constexpr uint32_t kPwmPeriodUs = 20000;
constexpr uint32_t kPwmMaxDuty = (1UL << kPwmResolutionBits) - 1UL;

// Calibrated safety limits (must match config/esp32_comm_test.yaml)
constexpr uint16_t kPwmMinUs = 600;
constexpr uint16_t kPwmMaxUs = 2400;
constexpr uint16_t kPwmNeutralUs = 1500;

// Smooth open-loop slew-rate limiter (updated at 50 Hz -> 20 ms step)
constexpr uint32_t kSlewPeriodMs = 20;
constexpr uint16_t kMaxStepUsPerTick = 30;  // ~1500 us/s max ramp

// Watchdog timeout: disarm servo if no valid frame arrives within 500 ms
constexpr uint32_t kWatchdogTimeoutMs = 500;

// Status codes reported in $ACK
constexpr uint8_t kStatusOk = 0;
constexpr uint8_t kStatusDisarmed = 1;
constexpr uint8_t kStatusWatchdogSafe = 2;
constexpr uint8_t kStatusClamped = 3;

// Runtime state
bool g_armed = false;
bool g_watchdog_triggered = false;
uint16_t g_target_us = kPwmNeutralUs;
uint16_t g_estimated_us = kPwmNeutralUs;  // Open-loop estimate (MG996R has NO physical encoder)
uint32_t g_last_seq = 0;
uint32_t g_crc_errors = 0;
uint32_t g_last_valid_cmd_ms = 0;
uint32_t g_last_slew_ms = 0;

constexpr size_t kLineBufSize = 128;
char g_line_buf[kLineBufSize];
size_t g_line_len = 0;

uint16_t compute_crc16_ccitt(const uint8_t * data, size_t len)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8U;
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000U) != 0U) {
        crc = static_cast<uint16_t>((crc << 1U) ^ 0x1021U);
      } else {
        crc = static_cast<uint16_t>(crc << 1U);
      }
    }
  }
  return crc;
}

void write_pwm_duty(uint32_t duty)
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(kServoGpio, duty);
#else
  ledcWrite(kLedcChannel, duty);
#endif
}

void disable_servo_output()
{
  // Zero duty disables control pulses so the servo enters a safe un-driven state.
  write_pwm_duty(0);
}

void apply_servo_us(uint16_t pulse_us)
{
  if (pulse_us < kPwmMinUs) {
    pulse_us = kPwmMinUs;
  } else if (pulse_us > kPwmMaxUs) {
    pulse_us = kPwmMaxUs;
  }
  const uint32_t duty = (static_cast<uint32_t>(pulse_us) * kPwmMaxDuty) / kPwmPeriodUs;
  write_pwm_duty(duty);
}

void send_ack(uint32_t seq, uint8_t status_code)
{
  char body[96];
  const int n = snprintf(
    body, sizeof(body),
    "ACK,%lu,%u,%u,%u,%lu,%u",
    static_cast<unsigned long>(seq),
    g_armed ? 1U : 0U,
    g_watchdog_triggered ? 1U : 0U,
    static_cast<unsigned int>(g_estimated_us),
    static_cast<unsigned long>(g_crc_errors),
    static_cast<unsigned int>(status_code));
  if (n <= 0 || static_cast<size_t>(n) >= sizeof(body)) {
    return;
  }

  const uint16_t crc = compute_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(body), static_cast<size_t>(n));

  char frame[112];
  snprintf(frame, sizeof(frame), "$%s*%04X\n", body, static_cast<unsigned int>(crc));
  Serial.print(frame);
}

bool parse_u32_token(const char * tok, uint32_t & out)
{
  if (tok == nullptr || *tok == '\0') {
    return false;
  }
  char * end = nullptr;
  const unsigned long val = strtoul(tok, &end, 10);
  if (end == tok || *end != '\0') {
    return false;
  }
  out = static_cast<uint32_t>(val);
  return true;
}

void handle_line(char * line)
{
  const size_t len = strlen(line);
  if (len < 10 || line[0] != '$') {
    ++g_crc_errors;
    return;
  }

  char * star = strrchr(line, '*');
  if (star == nullptr || strlen(star + 1) != 4) {
    ++g_crc_errors;
    return;
  }

  char * crc_end = nullptr;
  const unsigned long rx_crc = strtoul(star + 1, &crc_end, 16);
  if (crc_end != (star + 5) || rx_crc > 0xFFFFUL) {
    ++g_crc_errors;
    return;
  }

  *star = '\0';
  char * body = line + 1;
  const uint16_t expected_crc = compute_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(body), strlen(body));
  if (static_cast<uint16_t>(rx_crc) != expected_crc) {
    ++g_crc_errors;
    return;
  }

  // Parse CSV: CMD,<seq>,<arm>,<channel>,<target_us>
  char * saveptr = nullptr;
  char * t0 = strtok_r(body, ",", &saveptr);
  char * t1 = strtok_r(nullptr, ",", &saveptr);
  char * t2 = strtok_r(nullptr, ",", &saveptr);
  char * t3 = strtok_r(nullptr, ",", &saveptr);
  char * t4 = strtok_r(nullptr, ",", &saveptr);
  char * extra = strtok_r(nullptr, ",", &saveptr);

  uint32_t seq = 0, arm_flag = 0, channel = 0, target_us = 0;
  if (t0 == nullptr || strcmp(t0, "CMD") != 0 || extra != nullptr ||
    !parse_u32_token(t1, seq) ||
    !parse_u32_token(t2, arm_flag) || (arm_flag > 1U) ||
    !parse_u32_token(t3, channel) ||
    !parse_u32_token(t4, target_us))
  {
    ++g_crc_errors;
    return;
  }

  if (channel != kExpectedChannel) {
    send_ack(seq, kStatusDisarmed);
    return;
  }

  g_last_valid_cmd_ms = millis();
  g_last_seq = seq;
  g_watchdog_triggered = false;

  uint8_t status_code = kStatusOk;
  if (target_us < kPwmMinUs) {
    target_us = kPwmMinUs;
    status_code = kStatusClamped;
  } else if (target_us > kPwmMaxUs) {
    target_us = kPwmMaxUs;
    status_code = kStatusClamped;
  }

  if (arm_flag == 1U) {
    if (!g_armed) {
      // On fresh arm, start smoothly from current estimated neutral/last position.
      g_armed = true;
    }
    g_target_us = static_cast<uint16_t>(target_us);
  } else {
    g_armed = false;
    disable_servo_output();
    status_code = kStatusDisarmed;
  }

  send_ack(seq, status_code);
}
}  // namespace

void setup()
{
  Serial.begin(kSerialBaud);
  Serial.setTimeout(5);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(kServoGpio, kPwmFreqHz, kPwmResolutionBits);
#else
  ledcSetup(kLedcChannel, kPwmFreqHz, kPwmResolutionBits);
  ledcAttachPin(kServoGpio, kLedcChannel);
#endif

  // Safety Rule 6: NEVER activate the servo automatically at startup.
  g_armed = false;
  g_watchdog_triggered = false;
  disable_servo_output();

  g_last_valid_cmd_ms = millis();
  g_last_slew_ms = millis();
}

void loop()
{
  // 1. Non-blocking serial line reader
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      g_line_buf[g_line_len] = '\0';
      if (g_line_len > 0) {
        handle_line(g_line_buf);
      }
      g_line_len = 0;
    } else if (g_line_len + 1 < kLineBufSize) {
      g_line_buf[g_line_len++] = c;
    } else {
      // Overflow protection: discard corrupted line
      g_line_len = 0;
      ++g_crc_errors;
    }
  }

  const uint32_t now = millis();

  // 2. Communication watchdog check
  if (g_armed && (now - g_last_valid_cmd_ms > kWatchdogTimeoutMs)) {
    g_armed = false;
    g_watchdog_triggered = true;
    disable_servo_output();
    send_ack(g_last_seq, kStatusWatchdogSafe);
  }

  // 3. Smooth slew-rate limited PWM update at 50 Hz
  if (now - g_last_slew_ms >= kSlewPeriodMs) {
    g_last_slew_ms = now;
    if (g_armed && !g_watchdog_triggered) {
      if (g_estimated_us < g_target_us) {
        const uint16_t diff = g_target_us - g_estimated_us;
        g_estimated_us += (diff > kMaxStepUsPerTick) ? kMaxStepUsPerTick : diff;
      } else if (g_estimated_us > g_target_us) {
        const uint16_t diff = g_estimated_us - g_target_us;
        g_estimated_us -= (diff > kMaxStepUsPerTick) ? kMaxStepUsPerTick : diff;
      }
      apply_servo_us(g_estimated_us);
    } else {
      disable_servo_output();
    }
  }
}
