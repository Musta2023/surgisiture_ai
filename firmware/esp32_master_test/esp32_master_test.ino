/*
 * SURGISUTURE AI — ESP32 A Master Potentiometer Firmware (GPIO 25)
 *
 * Purpose:
 *   Reads a single analog potentiometer connected to GPIO 25 (ADC2_CH8),
 *   applies hardware oversampling + EMA smoothing, and streams CRC16-CCITT
 *   authenticated frames to the NVIDIA Jetson at 50 Hz over USB Serial.
 *
 * Wire Protocol (115200 8N1, newline-delimited ASCII + CRC16-CCITT):
 *   TX (ESP32 A Master -> Jetson):
 *     $MST,<seq>,<channel>,<raw_adc_0_4095>*<CRC16_HEX>\n
 *
 * Electrical & Hardware Notes:
 *   1. Wire the potentiometer outer pins to ESP32 3.3V and GND, and the wiper
 *      (middle pin) to GPIO 25. NEVER connect 5V to an ESP32 ADC input pin!
 *   2. GPIO 25 is ADC2_CH8 on classic ESP32: ADC2 works reliably ONLY when
 *      Wi-Fi is disabled. Do NOT enable Wi-Fi in this firmware.
 */

#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace
{
constexpr uint8_t kPotGpio = 25;
constexpr uint8_t kChannelIndex = 0;
constexpr uint32_t kSerialBaud = 115200;

// 50 Hz acquisition & transmission target (20 ms period)
constexpr uint32_t kSamplePeriodMs = 20;
constexpr uint8_t kOversampleCount = 16;
constexpr float kEmaAlpha = 0.35F;

uint32_t g_sequence_id = 0;
uint32_t g_last_sample_ms = 0;
bool g_filter_initialized = false;
float g_filtered_adc = 2048.0F;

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

uint16_t read_oversampled_adc()
{
  uint32_t sum = 0;
  for (uint8_t i = 0; i < kOversampleCount; ++i) {
    sum += static_cast<uint32_t>(analogRead(kPotGpio));
  }
  const uint32_t avg = sum / kOversampleCount;
  return static_cast<uint16_t>(avg > 4095UL ? 4095UL : avg);
}

void send_master_sample(uint16_t adc_value)
{
  char body[64];
  const int n = snprintf(
    body, sizeof(body),
    "MST,%lu,%u,%u",
    static_cast<unsigned long>(++g_sequence_id),
    static_cast<unsigned int>(kChannelIndex),
    static_cast<unsigned int>(adc_value));
  if (n <= 0 || static_cast<size_t>(n) >= sizeof(body)) {
    return;
  }

  const uint16_t crc = compute_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(body), static_cast<size_t>(n));

  char frame[80];
  snprintf(frame, sizeof(frame), "$%s*%04X\n", body, static_cast<unsigned int>(crc));
  Serial.print(frame);
}
}  // namespace

void setup()
{
  Serial.begin(kSerialBaud);
  pinMode(kPotGpio, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(kPotGpio, ADC_11db);

  g_last_sample_ms = millis();
}

void loop()
{
  const uint32_t now = millis();
  if (now - g_last_sample_ms < kSamplePeriodMs) {
    return;
  }
  g_last_sample_ms = now;

  const uint16_t raw = read_oversampled_adc();
  if (!g_filter_initialized) {
    g_filtered_adc = static_cast<float>(raw);
    g_filter_initialized = true;
  } else {
    g_filtered_adc = kEmaAlpha * static_cast<float>(raw) + (1.0F - kEmaAlpha) * g_filtered_adc;
  }

  int rounded = static_cast<int>(g_filtered_adc + 0.5F);
  if (rounded < 0) {
    rounded = 0;
  } else if (rounded > 4095) {
    rounded = 4095;
  }

  send_master_sample(static_cast<uint16_t>(rounded));
}
