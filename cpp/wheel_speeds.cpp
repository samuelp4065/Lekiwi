// EXERCISE: write wheel_speeds() in C++.
// The Python version is Base.wheel_speeds() in robot/base.py.
// Check your work with:  python cpp/test_wheel_speeds.py
#include "wheel_speeds.hpp"

#include <algorithm>   // std::max
#include <cmath>       // std::cos, std::abs, std::lround

constexpr double PI = 3.14159265358979323846;
constexpr double STEPS_PER_DEG = 4096 / 360.0;
constexpr std::array<double, 3> WHEEL_ANGLES_DEG = {150, -90, 30};   // left, back, right

// C++ has no math.radians() / math.degrees(), so write them first.
double radians(double deg) {
    return deg * PI / 180.0;   // TODO 1
}

double degrees(double rad) {
    return rad * 180.0 / PI;   // TODO 2
}

std::array<int, 3> wheel_speeds(double vx, double wz_deg, const BaseConfig& cfg) {
    std::array<double, 3> raw = {0, 0, 0};

    // TODO 3: for each wheel, work out the rim speed (m/s), then the raw speed (steps/s).
    double wz_rad = radians(wz_deg);

    for (size_t i = 0; i < 3; ++i) {
        double wheel_angle_rad = radians(WHEEL_ANGLES_DEG[i]);
        double rim_speed = vx + cfg.wheel_base * wz_rad * std::cos(wheel_angle_rad);
        raw[i] = rim_speed * STEPS_PER_DEG;
    }
    // TODO 4: find the biggest absolute value in raw. If it is over cfg.max_raw,
    //         scale all three wheels down by the same factor.
    double max_abs = 0;
    for (double v : raw) {
        max_abs = std::max(max_abs, std::abs(v));
    }
    if (max_abs > cfg.max_raw) {
        double scale = cfg.max_raw / max_abs;
        for (double& v : raw) {
            v *= scale;
        }
    }

    // TODO 5: round each value to the nearest int and return all three.
    return {static_cast<int>(std::lround(raw[0])), static_cast<int>(std::lround(raw[1])), static_cast<int>(std::lround(raw[2]))};
}
