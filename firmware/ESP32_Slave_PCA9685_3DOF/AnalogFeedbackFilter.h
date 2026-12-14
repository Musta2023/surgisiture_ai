/*
 * ============================================================================
 * SURGISUTURE AI — Reusable Software-Only Analog Feedback Filter (ESP32)
 * File: firmware/ESP32_Slave_PCA9685_3DOF/AnalogFeedbackFilter.h
 * ============================================================================
 *
 * Pipeline (zero external hardware components, zero heap allocation):
 *   Raw ADC -> Range & Saturation Validation
 *           -> Adaptive Quiet-Valley Unipolar Ground-Bounce Rejector (1 PWM period @ 500 Hz)
 *           -> Median Filter (N = 3, 5, 7, or 9; default 5)
 *           -> Optional Hampel Filter (N = 7, k = 3.0 * 1.4826 * MAD, near-zero MAD guard)
 *           -> Physical Plausibility Check (bounded dV/dt guard catches 100%-duty stall plateaus)
 *           -> Adaptive EMA (alpha_stationary = 0.15, alpha_moving = 0.60)
 *           -> Validated Filtered Voltage + Explicit Anomaly Flags
 
 *
 
 * Safety invariants:
 *   - NEVER replaces invalid readings with a commanded target.
 *   - Flags every rejected / saturated / outlier sample explicitly.
 *   - Signals persistentFault if abnormal readings persist beyond threshold.
 * ============================================================================
 */

#pragma once

#include <Arduino.h>
#include <math.h>
#include <stdint.h>

namespace surgisuture
{

constexpr uint8_t kFilterMaxWindow = 9;
constexpr uint8_t kQvMaxWindow     = 16;

enum FeedbackAnomalyBits : uint8_t
{
  ANOM_NONE            = 0x00,
  ANOM_ADC_SATURATED   = 0x01,
  ANOM_VOLTAGE_RANGE   = 0x02,
  ANOM_HAMPEL_OUTLIER  = 0x04,
  ANOM_PLAUSIBILITY    = 0x08,
  ANOM_PERSISTENT      = 0x10,
  ANOM_GROUND_BOUNCE   = 0x40
};

struct FeedbackFilterParams
{
  uint16_t adcSatLow{15};
  uint16_t adcSatHigh{4080};
  float    validMinV{0.250f};
  float    validMaxV{3.050f};

  // Adaptive Quiet-Valley (Lower-Envelope) Unipolar Ground-Bounce Rejector
  // Active ONLY when window robust spread (sorted[n-2]-sorted[1]) >= qvBounceSpreadV,
  // preserving zero-bias symmetric Median(5) when stationary.
  bool     useQuietValley{true};
  uint8_t  qvWindow{12};            // 12 samples @ 500 Hz = 24 ms (> 1 full 50 Hz PWM cycle)
  float    qvBounceSpreadV{0.075f}; // 75 mV spread threshold (>5x stationary sigma)
  float    qvValleyPairV{0.050f};   // 50 mV agreement tolerance for 2-sample valley average
  float    qvSingleTrustV{0.090f};  // Trust lone valley sample if within 90 mV of lastGoodV

  bool     useMedian{true};
  uint8_t  medianWindow{5};        // 3, 5, 7, or 9

  bool     useHampel{true};
  uint8_t  hampelWindow{7};        // default 7 (3..9)
  float    hampelNSigma{3.0f};     // default 3 robust std devs
  float    hampelMinMadV{0.004f};  // 4 mV floor handles near-zero MAD safely

  bool     usePlausibility{true};
  float    maxDvDtVS{5.0f};        // ~500 deg/s ceiling (>MG996R unloaded speed, catches 100%-duty stall jump)
  float    maxStepJumpV{0.080f};   // 80 mV single-step spike floor
  float    maxPlausDtS{0.050f};    // Cap elapsed-time window at 50 ms so sustained +700 mV plateaus never leak in

  bool     useAdaptiveEma{true};
  float    alphaStationary{0.15f};
  float    alphaMoving{0.60f};
  float    motionThreshLowV{0.006f};
  float    motionThreshHighV{0.025f};

  uint16_t persistentFaultSamples{125};  // 250 ms @ 500 Hz (matches watchdog timescale)
};

struct FeedbackFilterResult
{
  uint32_t timestampUs{0};
  uint16_t rawAdc{0};
  uint16_t rawMv{0};
  float    rawV{0.0f};
  float    medianV{NAN};
  float    hampelV{NAN};
  float    filteredV{NAN};
  uint8_t  anomalyFlags{ANOM_NONE};
  bool     valid{false};
  bool     persistentFault{false};
  float    alphaUsed{0.0f};
  uint32_t procTimeUs{0};
};

class AnalogFeedbackFilter
{
public:
  FeedbackFilterParams params;

  void reset()
  {
    qvCount_       = 0;
    qvIdx_         = 0;
    medCount_      = 0;
    medIdx_        = 0;
    hampelCount_   = 0;
    hampelIdx_     = 0;
    hasEma_        = false;
    emaV_          = NAN;
    hasLastGood_   = false;
    lastGoodV_     = NAN;
    lastGoodUs_    = 0;
    consecBad_     = 0;
    lastResult_    = FeedbackFilterResult{};
  }

  void resetCounters()
  {
    totalSamples_ = 0;
    outlierCount_ = 0;
    satCount_     = 0;
  }

  uint32_t totalSamples() const { return totalSamples_; }
  uint32_t outlierCount() const { return outlierCount_; }
  uint32_t satCount() const     { return satCount_; }
  const FeedbackFilterResult& lastResult() const { return lastResult_; }

  FeedbackFilterResult update(uint16_t rawAdc, uint16_t rawMv, uint32_t nowUs, bool calibrationRawMode = false)
  {
    const uint32_t t0 = micros();
    ++totalSamples_;

    FeedbackFilterResult res;
    res.timestampUs = nowUs;
    res.rawAdc      = rawAdc;
    res.rawMv       = rawMv;
    res.rawV        = static_cast<float>(rawMv) * 0.001f;

    uint8_t flags = ANOM_NONE;
    if (rawAdc <= params.adcSatLow || rawAdc >= params.adcSatHigh) {
      flags |= ANOM_ADC_SATURATED;
      ++satCount_;
    }
    const float vMin = calibrationRawMode ? 0.180f : params.validMinV;
    const float vMax = calibrationRawMode ? 3.250f : params.validMaxV;
    if (!isfinite(res.rawV) || res.rawV < vMin || res.rawV > vMax) {
      flags |= ANOM_VOLTAGE_RANGE;
    }

    if (flags != ANOM_NONE) {
      ++consecBad_;
      ++outlierCount_;
      const bool pers = (consecBad_ >= params.persistentFaultSamples);
      if (pers) flags |= ANOM_PERSISTENT;
      res.anomalyFlags    = flags;
      res.valid           = false;
      res.persistentFault = pers;
      res.filteredV       = (hasEma_ && !pers) ? emaV_ : NAN;
      res.procTimeUs      = static_cast<uint32_t>(micros() - t0);
      lastResult_         = res;
      return res;
    }

    // 1. Adaptive Quiet-Valley Unipolar Ground-Bounce Rejector + Median Filter
    //    When H-bridge switching induces unipolar positive ground-bounce (+150..+800 mV),
    //    robust window spread (sorted[n-2] - sorted[1]) exceeds qvBounceSpreadV and we extract
    //    the quiet-valley lower envelope. When stationary/quiet, we use unbiased Median(5).
    float medV = res.rawV;
    bool bounceActive = false;
    const uint8_t qWin = clampQvWin(params.qvWindow);
    const uint8_t mWin = clampWin(params.medianWindow);

    if (params.useQuietValley && qWin >= 4U) {
      qvBuf_[qvIdx_] = res.rawV;
      qvIdx_ = static_cast<uint8_t>((qvIdx_ + 1U) % qWin);
      if (qvCount_ < qWin) ++qvCount_;

      if (qvCount_ >= 4U) {
        float sorted[kQvMaxWindow];
        sortCopy(qvBuf_, sorted, qvCount_);
        const float spread = sorted[qvCount_ - 2U] - sorted[1];
        if (spread >= params.qvBounceSpreadV) {
          bounceActive = true;
          flags |= ANOM_GROUND_BOUNCE;
          if ((sorted[1] - sorted[0]) <= params.qvValleyPairV) {
            medV = 0.5f * (sorted[0] + sorted[1]);
          } else if (hasLastGood_ && fabsf(sorted[0] - lastGoodV_) <= params.qvSingleTrustV) {
            medV = sorted[0];
          } else {
            medV = sorted[1];
          }
        }
      }
    }

    if (bounceActive) {
      // Keep median ring seeded with clean valley values so quiet transitions stay glitch-free
      if (params.useMedian && mWin > 1U) {
        medBuf_[medIdx_] = medV;
        medIdx_ = static_cast<uint8_t>((medIdx_ + 1U) % mWin);
        if (medCount_ < mWin) ++medCount_;
      }
    } else if (params.useMedian && mWin > 1U) {
      medBuf_[medIdx_] = res.rawV;
      medIdx_ = static_cast<uint8_t>((medIdx_ + 1U) % mWin);
      if (medCount_ < mWin) ++medCount_;
      medV = computeMedian(medBuf_, medCount_);
    }
    res.medianV = medV;

    // 2. Optional Hampel Filter (Median + 3 * 1.4826 * MAD, near-zero MAD safe)
    float hampelV = medV;
    const uint8_t hWin = clampWin(params.hampelWindow);
    if (params.useHampel && hWin >= 3U) {
      hampelBuf_[hampelIdx_] = medV;
      hampelIdx_ = static_cast<uint8_t>((hampelIdx_ + 1U) % hWin);
      if (hampelCount_ < hWin) ++hampelCount_;
      if (hampelCount_ >= 3U) {
        const float wMed = computeMedian(hampelBuf_, hampelCount_);
        float devs[kFilterMaxWindow];
        for (uint8_t i = 0; i < hampelCount_; ++i) {
          devs[i] = fabsf(hampelBuf_[i] - wMed);
        }
        const float mad   = computeMedian(devs, hampelCount_);
        const float sigma = fmaxf(1.4826f * mad, params.hampelMinMadV);
        if (fabsf(medV - wMed) > params.hampelNSigma * sigma) {
          flags |= ANOM_HAMPEL_OUTLIER;
          hampelV = wMed;
        }
      }
    }
    res.hampelV = hampelV;

    // 3. Physical Plausibility Check (bounded dt catches sustained 100%-duty stall plateaus!)
    if (params.usePlausibility && hasLastGood_) {
      const float dtGood = fminf(
        params.maxPlausDtS,
        fmaxf(0.001f, static_cast<float>(static_cast<uint32_t>(nowUs - lastGoodUs_)) * 1e-6f));
      const float maxDv  = fmaxf(params.maxStepJumpV, params.maxDvDtVS * dtGood);
      if (fabsf(hampelV - lastGoodV_) > maxDv) {
        flags |= ANOM_PLAUSIBILITY;
        ++consecBad_;
        ++outlierCount_;
        const bool pers = (consecBad_ >= params.persistentFaultSamples);
        if (pers) flags |= ANOM_PERSISTENT;
        res.anomalyFlags    = flags;
        res.valid           = !pers;
        res.persistentFault = pers;
        res.filteredV       = (hasEma_ && !pers) ? emaV_ : NAN;
        res.procTimeUs      = static_cast<uint32_t>(micros() - t0);
        lastResult_         = res;
        return res;
      }
    }

    if ((flags & (ANOM_HAMPEL_OUTLIER | ANOM_GROUND_BOUNCE)) != 0U) {
      ++outlierCount_;
    }

    consecBad_   = 0;
    hasLastGood_ = true;
    lastGoodV_   = hampelV;
    lastGoodUs_  = nowUs;

    // 4. Adaptive EMA (alpha_stationary -> alpha_moving)
    float alpha = 1.0f;
    if (params.useAdaptiveEma) {
      if (!hasEma_) {
        emaV_   = hampelV;
        hasEma_ = true;
        alpha   = 1.0f;
      } else {
        const float innov = fabsf(hampelV - emaV_);
        if (innov <= params.motionThreshLowV) {
          alpha = params.alphaStationary;
        } else if (innov >= params.motionThreshHighV) {
          alpha = params.alphaMoving;
        } else {
          const float span = fmaxf(1e-5f, params.motionThreshHighV - params.motionThreshLowV);
          const float frac = (innov - params.motionThreshLowV) / span;
          alpha = params.alphaStationary + frac * (params.alphaMoving - params.alphaStationary);
        }
        emaV_ = alpha * hampelV + (1.0f - alpha) * emaV_;
      }
    } else {
      emaV_   = hampelV;
      hasEma_ = true;
    }

    res.filteredV       = emaV_;
    res.alphaUsed       = alpha;
    res.anomalyFlags    = flags;
    res.valid           = true;
    res.persistentFault = false;
    res.procTimeUs      = static_cast<uint32_t>(micros() - t0);
    lastResult_         = res;
    return res;
  }

private:
  static uint8_t clampWin(uint8_t w)
  {
    if (w < 1U) return 1U;
    if (w > kFilterMaxWindow) return kFilterMaxWindow;
    return w;
  }

  static uint8_t clampQvWin(uint8_t w)
  {
    if (w < 4U) return 4U;
    if (w > kQvMaxWindow) return kQvMaxWindow;
    return w;
  }

  static void sortCopy(const float* buf, float* out, uint8_t count)
  {
    for (uint8_t i = 0; i < count; ++i) {
      out[i] = buf[i];
    }
    for (uint8_t i = 1; i < count; ++i) {
      const float key = out[i];
      int8_t p = static_cast<int8_t>(i) - 1;
      while (p >= 0 && out[p] > key) {
        out[p + 1] = out[p];
        --p;
      }
      out[p + 1] = key;
    }
  }

  static float computeMedian(const float* buf, uint8_t count)
  {
    float tmp[kFilterMaxWindow];
    sortCopy(buf, tmp, count);
    return tmp[count / 2U];
  }

  float    qvBuf_[kQvMaxWindow]{};
  uint8_t  qvCount_{0};
  uint8_t  qvIdx_{0};

  float    medBuf_[kFilterMaxWindow]{};
  uint8_t  medCount_{0};
  uint8_t  medIdx_{0};

  float    hampelBuf_[kFilterMaxWindow]{};
  uint8_t  hampelCount_{0};
  uint8_t  hampelIdx_{0};

  bool     hasEma_{false};
  float    emaV_{NAN};

  bool     hasLastGood_{false};
  float    lastGoodV_{NAN};
  uint32_t lastGoodUs_{0};
  uint16_t consecBad_{0};

  uint32_t totalSamples_{0};
  uint32_t outlierCount_{0};
  uint32_t satCount_{0};

  FeedbackFilterResult lastResult_{};
};

}  // namespace surgisuture
