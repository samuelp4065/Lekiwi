#include "collision.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

// ---- smoothing and baseline ------------------------------------------------

double Smoother::add(double value) {
    window_.push_back(value);
    if (window_.size() > size_) {
        window_.pop_front();
    }
    double sum = 0;
    for (double v : window_) {
        sum += v;
    }
    return sum / window_.size();
}

Baseline learn_baseline(const std::vector<std::vector<double>>& passes, int smooth, int jitter) {
    std::vector<std::vector<double>> smoothed;
    for (const auto& pass : passes) {
        Smoother smoother(smooth);
        std::vector<double> values;
        for (double load : pass) {
            values.push_back(smoother.add(load));
        }
        smoothed.push_back(std::move(values));
    }

    Baseline result;
    const int n = static_cast<int>(passes[0].size());
    for (int k = 0; k < n; ++k) {
        double sum = 0;
        for (const auto& pass : smoothed) {
            sum += pass[k];
        }
        result.mean.push_back(sum / smoothed.size());

        // Standard deviation over every pass and the samples near k.
        const int first = std::max(0, k - jitter);
        const int last = std::min(n - 1, k + jitter);
        const double count = static_cast<double>(smoothed.size()) * (last - first + 1);
        double near_sum = 0;
        for (const auto& pass : smoothed) {
            for (int i = first; i <= last; ++i) {
                near_sum += pass[i];
            }
        }
        const double near_mean = near_sum / count;
        double squares = 0;
        for (const auto& pass : smoothed) {
            for (int i = first; i <= last; ++i) {
                const double d = pass[i] - near_mean;
                squares += d * d;
            }
        }
        result.spread.push_back(std::sqrt(squares / count));
    }
    return result;
}

// ---- detection -------------------------------------------------------------

void CollisionDetector::set_baseline(int joint, Baseline baseline) {
    baselines_[joint] = std::move(baseline);
}

void CollisionDetector::reset() {
    joints_.clear();
}

Hit CollisionDetector::update(int joint, int k, double load, Row& row) {
    // The first sample of a joint creates its state; later ones find it again.
    JointState& state = joints_.try_emplace(joint, settings_.smooth).first->second;
    Hit hit = NO_HIT;
    row = Row{};
    row.smoothed = state.smoother.add(load);

    const auto found = baselines_.find(joint);
    if (found != baselines_.end()) {
        const Baseline& base = found->second;
        const int i = std::min(k, static_cast<int>(base.mean.size()) - 1);
        row.baseline = base.mean[i];
        row.tolerance = settings_.floor + settings_.n_sigma * base.spread[i];
        row.residual = row.smoothed - row.baseline;
        const double size = std::abs(row.residual);
        state.closest = std::max(state.closest, size / row.tolerance);
        state.outside = size > row.tolerance ? state.outside + 1 : 0;
        if (state.outside >= settings_.confirm) {
            hit = COLLISION;
        }
    }

    state.over_limit = std::abs(load) > settings_.max_load ? state.over_limit + 1 : 0;
    if (hit == NO_HIT && state.over_limit >= settings_.confirm) {
        hit = LOAD_LIMIT;
    }
    return hit;
}

double CollisionDetector::closest(int joint) const {
    const auto found = joints_.find(joint);
    return found == joints_.end() ? -1 : found->second.closest;
}

// ---- what Python calls -----------------------------------------------------
// Python's ctypes can only call plain C functions, so these wrap the C++ above.
// robot/collision.py checks the arguments before calling.

extern "C" {

// loads holds n_passes x n values, one pass after the other. Fills mean and spread (n each).
void collision_learn(const double* loads, int n_passes, int n, int smooth, int jitter,
                     double* mean, double* spread) {
    std::vector<std::vector<double>> passes;
    for (int p = 0; p < n_passes; ++p) {
        passes.emplace_back(loads + p * n, loads + (p + 1) * n);
    }
    const Baseline base = learn_baseline(passes, smooth, jitter);
    std::copy(base.mean.begin(), base.mean.end(), mean);
    std::copy(base.spread.begin(), base.spread.end(), spread);
}

CollisionDetector* collision_new(int smooth, double n_sigma, double floor, int confirm,
                                 double max_load) {
    return new CollisionDetector(Settings{smooth, n_sigma, floor, confirm, max_load});
}

void collision_free(CollisionDetector* detector) {
    delete detector;
}

void collision_set_baseline(CollisionDetector* detector, int joint, const double* mean,
                            const double* spread, int n) {
    detector->set_baseline(joint, Baseline{{mean, mean + n}, {spread, spread + n}});
}

void collision_reset(CollisionDetector* detector) {
    detector->reset();
}

int collision_update(CollisionDetector* detector, int joint, int k, double load, Row* row) {
    return detector->update(joint, k, load, *row);
}

double collision_closest(const CollisionDetector* detector, int joint) {
    return detector->closest(joint);
}

}
