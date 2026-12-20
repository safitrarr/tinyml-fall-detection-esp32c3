// Dibuat otomatis oleh Tahap 06 notebook. JANGAN diedit manual.
// Urutan kanal: ax, ay, az (g) | gx, gy, gz (dps) | ux, uy, uz (vektor gravitasi Complementary Filter, tanpa satuan)
#pragma once

constexpr int   kWindow    = 100;
constexpr int   kChannels  = 9;
constexpr float kFs        = 50.0f;
constexpr float kDt        = 2.00000000e-02f;
constexpr float kAlpha     = 9.80000000e-01f;
constexpr float kThreshold = 5.00000000e-01f;

constexpr float kMean[kChannels] = {-7.19999969e-01f, -7.62461033e-03f, -1.12800807e-01f, 3.73935294e+00f, 2.03373933e+00f, 7.61934519e-01f, -7.40801096e-01f, -9.79571324e-03f, -1.06462277e-01f};
constexpr float kStd[kChannels]  = {5.71209371e-01f, 3.65891963e-01f, 5.62437475e-01f, 5.09355240e+01f, 6.05736427e+01f, 2.74878693e+01f, 4.04868811e-01f, 2.66241550e-01f, 4.53299940e-01f};

// Kuantisasi input : q = round(((x - kMean) / kStd) / kInScale) + kInZeroPoint, lalu batasi ke [-128, 127]
constexpr float kInScale     = 2.03112915e-01f;
constexpr int   kInZeroPoint = -31;
// Probabilitas FALL : p = (q_out - kOutZeroPoint) * kOutScale
constexpr float kOutScale     = 3.90625000e-03f;
constexpr int   kOutZeroPoint = -128;
