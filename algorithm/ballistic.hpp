#pragma once
// 重力弹道补偿：给定炮口到目标的水平距离和高度差，解发射俯仰角。
//
// 物理模型与仿真一致：无空气阻力，只有 -Z 方向重力。
//   h = d*tan(theta) - g*d^2 / (2*v^2*cos(theta)^2)
// 在 [pitch_min, pitch_max] 内用二分法求 theta。
// 注意：本函数只解俯仰角；yaw 由目标水平方向单独给出。

#include <cmath>

namespace lamp {

inline double solveBallisticPitch(double horizontal,
                                  double dz,
                                  double speed,
                                  double gravity,
                                  double pitch_min,
                                  double pitch_max) {
    if (!(speed > 0.0) || !std::isfinite(speed)) {
        return pitch_min;
    }
    if (horizontal < 1e-6) {
        return dz > 0.0 ? pitch_max : pitch_min;
    }

    const auto height_error = [&](double theta) {
        const double c = std::cos(theta);
        return horizontal * std::tan(theta)
               - 0.5 * gravity * horizontal * horizontal / (speed * speed * c * c)
               - dz;
    };

    const double lo_error = height_error(pitch_min);
    const double hi_error = height_error(pitch_max);
    if (lo_error > 0.0) return pitch_min;  // 目标太低，已压到下限
    if (hi_error < 0.0) return pitch_max;  // +45° 仍够不到

    double lo = pitch_min;
    double hi = pitch_max;
    for (int i = 0; i < 80; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (height_error(mid) < 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return 0.5 * (lo + hi);
}

}  // namespace lamp
