#include "../ballistic.hpp"

#include <cmath>
#include <cstdio>

namespace {
bool near(double a, double b, double tol = 1e-9) {
    return std::fabs(a - b) <= tol;
}

double height_at(double theta, double d, double v, double g) {
    const double c = std::cos(theta);
    return d * std::tan(theta) - 0.5 * g * d * d / (v * v * c * c);
}
}  // namespace

int main() {
    const double g = 9.81;
    const double v = 12.0;
    const double lo = -0.17453292519943295;  // -10 deg
    const double hi = 0.7853981633974483;    // +45 deg
    int passed = 0;

    struct Case {
        double d;
        double dz;
    };
    const Case cases[] = {
        {1.9, 0.486},
        {1.8, 0.1},
        {2.0, 0.4},
        {1.5, -0.2},
        {2.2, 0.0},
    };
    for (const auto& c : cases) {
        const double theta = lamp::solveBallisticPitch(c.d, c.dz, v, g, lo, hi);
        const double err = height_at(theta, c.d, v, g) - c.dz;
        if (std::fabs(err) > 1e-6) {
            std::printf("FAIL height d=%.3f dz=%.3f theta=%.9f err=%.9f\n",
                        c.d, c.dz, theta, err);
            return 1;
        }
        ++passed;
    }

    // 无重力时退化为直线俯仰角。
    {
        const double d = 1.9, dz = 0.3;
        const double theta = lamp::solveBallisticPitch(d, dz, v, 0.0, lo, hi);
        if (!near(theta, std::atan2(dz, d), 1e-9)) {
            std::printf("FAIL zero gravity theta=%.9f expected=%.9f\n",
                        theta, std::atan2(dz, d));
            return 1;
        }
        ++passed;
    }

    // 目标高于 +45 度限制时压到上限；低于下限时压到下限。
    {
        const double theta_hi = lamp::solveBallisticPitch(2.0, 5.0, v, g, lo, hi);
        if (!near(theta_hi, hi, 1e-12)) {
            std::printf("FAIL high clamp theta=%.9f\n", theta_hi);
            return 1;
        }
        const double theta_lo = lamp::solveBallisticPitch(2.0, -5.0, v, g, lo, hi);
        if (!near(theta_lo, lo, 1e-12)) {
            std::printf("FAIL low clamp theta=%.9f\n", theta_lo);
            return 1;
        }
        ++passed;
    }

    // 水平距离为 0 的特殊情况。
    {
        if (!near(lamp::solveBallisticPitch(0.0, 1.0, v, g, lo, hi), hi, 1e-12) ||
            !near(lamp::solveBallisticPitch(0.0, -1.0, v, g, lo, hi), lo, 1e-12)) {
            std::printf("FAIL vertical case\n");
            return 1;
        }
        ++passed;
    }

    std::printf("%d / %d ballistic tests passed\n", passed, passed);
    return 0;
}
