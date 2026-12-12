/**
 * @file volume_curve.hpp
 * @brief UAC 1.0 volume (1/256 dB) to Q15 gain curve conversion and PCM scaling.
 */

#pragma once

#include <cstdint>

namespace VolumeCurve {
constexpr int16_t MinDb256{-20480};
constexpr int16_t MaxDb256{1536};
constexpr float MinDb{-80.0f};
constexpr float MaxDb{6.0f};
constexpr float LiftGamma{0.65f};

constexpr uint32_t Q15Unity{32768U};
constexpr uint32_t Q15Max{65535U};
constexpr int32_t AudioSampleMin{-32768};
constexpr int32_t AudioSampleMax{32767};
constexpr int32_t Q15RoundOffset{1 << 14};
constexpr int32_t Q15Shift{15};

/**
 * @brief Convert UAC 1.0 volume (1/256 dB) to Q15 linear gain with gamma lift.
 * @param volDb256 Volume in 1/256 dB units.
 * @return Linear gain in Q15 format (32768 = 0 dB).
 */
uint32_t db256ToQ15(int16_t volDb256);

/**
 * @brief Apply Q15 gain to a 16-bit signed PCM sample with rounding and saturation.
 * @param sample Input 16-bit PCM sample.
 * @param gainQ15 Linear gain in Q15 format.
 * @return Saturated 16-bit PCM sample.
 */
int16_t scaleAndSaturateQ15(int16_t sample, uint32_t gainQ15);
} // namespace VolumeCurve
