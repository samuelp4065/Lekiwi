// Lets the test talk to wheel_speeds(). Nothing to change here.
// Reads lines of "vx wz_deg wheel_radius base_radius max_raw", prints "left back right".
#include "wheel_speeds.hpp"

#include <iostream>

int main() {
    double vx, wz_deg;
    BaseConfig cfg;
    while (std::cin >> vx >> wz_deg >> cfg.wheel_radius >> cfg.base_radius >> cfg.max_raw) {
        const auto s = wheel_speeds(vx, wz_deg, cfg);
        std::cout << s[0] << ' ' << s[1] << ' ' << s[2] << '\n';
    }
}
