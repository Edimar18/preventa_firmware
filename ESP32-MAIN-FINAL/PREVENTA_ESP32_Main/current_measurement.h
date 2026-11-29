#pragma once
#include <math.h>
struct AcsWindow { float mean = 0, variance = 0; bool clipped = false; };
inline float acsCurrentRms(const AcsWindow& sample, float zero, float noise, float sensitivity) {
    const float offset = sample.mean - zero;
    const float power = sample.variance + offset * offset - noise * noise;
    return sqrtf(power > 0 ? power : 0) / sensitivity;
}
inline bool acsCalibrationStable(const float* sortedMeans, const float* sortedVariances) {
    return sortedMeans[3] - sortedMeans[1] <= .020f && sqrtf(sortedVariances[3]) <= .080f;
}
