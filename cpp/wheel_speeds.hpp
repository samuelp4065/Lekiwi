// What wheel_speeds() looks like from outside. Nothing to change here.
#pragma once
#include <array>

struct BaseConfig {
    double wheel_radius;   // m
    double base_radius;    // m, robot center to wheel
    double max_raw;        // fastest allowed wheel speed, steps/s
};

// Body motion -> raw wheel speeds (steps/s) in the order left, back, right.
//   vx      forward speed, m/s
//   wz_deg  turn rate, deg/s (counter-clockwise = positive)
std::array<int, 3> wheel_speeds(double vx, double wz_deg, const BaseConfig& cfg);
