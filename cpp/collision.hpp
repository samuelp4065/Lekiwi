// Collision detection maths. robot/collision.py calls this (see the extern "C"
// functions at the end of collision.cpp); reading the servos stays in Python.
//
// This is not a dynamics model. It compares each joint's Present Load (% of full
// drive power) with the load the same sweep took in free air.
#pragma once
#include <deque>
#include <map>
#include <vector>

// Moving average of the last n values (fewer at the start).
class Smoother {
public:
    explicit Smoother(int n) : size_(n) {}
    double add(double value);

private:
    std::size_t size_;
    std::deque<double> window_;
};

// Free-air load of one joint: one value per sample of the sweep.
struct Baseline {
    std::vector<double> mean;     // average smoothed load over the passes
    std::vector<double> spread;   // how much it varied (standard deviation)
};

// passes[p][k] = load % of one joint in free-air pass p at sample k (all the same
// length). The spread also covers the samples within `jitter` of k, so a steep part
// of the curve tolerates a little timing difference.
Baseline learn_baseline(const std::vector<std::vector<double>>& passes, int smooth, int jitter);

struct Settings {
    int smooth;        // samples in the moving average
    double n_sigma;    // tolerance = floor + n_sigma x spread
    double floor;      // %
    int confirm;       // samples in a row before it counts
    double max_load;   // %, hard limit, checked with or without a baseline
};

enum Hit { NO_HIT = 0, COLLISION = 1, LOAD_LIMIT = 2 };

// What one joint looks like at one sample. The last three need a baseline.
struct Row {
    double smoothed = 0, baseline = 0, tolerance = 0, residual = 0;
};

class CollisionDetector {
public:
    explicit CollisionDetector(const Settings& settings) : settings_(settings) {}
    void set_baseline(int joint, Baseline baseline);
    void reset();                                          // before each run
    Hit update(int joint, int k, double load, Row& row);   // one joint, sample k
    double closest(int joint) const;   // largest |residual| / tolerance so far, -1 = none yet

private:
    struct JointState {
        explicit JointState(int smooth) : smoother(smooth) {}
        Smoother smoother;
        int outside = 0;        // samples in a row outside the tolerance
        int over_limit = 0;     // samples in a row over max_load
        double closest = -1;
    };

    Settings settings_;
    std::map<int, Baseline> baselines_;
    std::map<int, JointState> joints_;
};
