#include "forklift_planner/multi_vehicle/path_track.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace forklift_planner {
namespace multi_vehicle {

namespace {

constexpr double kPi = M_PI;

double normAngle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a <= -kPi) a += 2.0 * kPi;
    return a;
}

}  // namespace

void PathTrack::set(const RoughPath& path) {
    limits_.reset();
    path_ = path;
    s_.clear();
    s_.reserve(path_.size());
    length_ = 0.0;
    for (size_t i = 0; i < path_.size(); ++i) {
        if (i > 0) {
            length_ += std::hypot(path_[i].x - path_[i - 1].x,
                                  path_[i].y - path_[i - 1].y);
        }
        s_.push_back(length_);
    }
}

void PathTrack::setMotionLimits(const MapParam& mp, double lateral_accel) {
    if (empty()) return;
    auto limits = std::make_shared<Limits>();
    auto& steering = limits->steering;
    steering.assign(path_.size(), 0.0);
    limits->speed.assign(path_.size(), std::numeric_limits<double>::infinity());
    auto curvature = [&](size_t i) {
        const double sign = path_[i].type == WpType::REVERSE ? -1.0 : 1.0;
        return sign * normAngle(path_[i].theta - path_[i - 1].theta) / (s_[i] - s_[i - 1]);
    };
    // Segment curvatures are centred on chords. Interpolate to the common
    // vertex, with straight wheels at a stationary reversal or dock.
    for (size_t i = 1; i + 1 < path_.size(); ++i) {
        if (path_[i].type != path_[i + 1].type) continue;
        const double t = (s_[i] - s_[i - 1]) / (s_[i + 1] - s_[i - 1]);
        steering[i] = std::atan(mp.wheel_base * ((1 - t) * curvature(i) + t * curvature(i + 1)));
    }
    for (size_t i = 1; i < path_.size(); ++i) {
        const double change = std::abs(steering[i] - steering[i - 1]);
        if (change > 1e-10) limits->speed[i] = mp.max_steer_rate * (s_[i] - s_[i - 1]) / change;
        const double k = std::abs(curvature(i));
        if (lateral_accel > 0 && k > 1e-8)
            limits->speed[i] = std::min(limits->speed[i], std::sqrt(lateral_accel / k));
    }
    limits_ = std::move(limits);
}

double PathTrack::steeringAt(double s) const {
    if (!limits_ || s <= 0 || s >= length_) return 0.0;
    const size_t i = std::lower_bound(s_.begin(), s_.end(), s) - s_.begin();
    const double t = (s - s_[i - 1]) / (s_[i] - s_[i - 1]);
    return (1 - t) * limits_->steering[i - 1] + t * limits_->steering[i];
}

double PathTrack::speedLimit(double s, double speed, double dt, double decel, double target,
                             bool retreat, double stop_s) const {
    if (!limits_ || target <= 0) return target;
    if (dt <= 0 || decel <= 0) return 0;
    const double sign = retreat ? -1 : 1;
    const double end = stop_s >= 0 ? stop_s : retreat ? 0.0 : length_;
    double remaining = sign * (end - s);
    if (remaining <= 1e-9) return 0;
    const auto it = std::lower_bound(s_.begin(), s_.end(), s - 1e-9);
    int i = static_cast<int>(it - s_.begin());
    if (it != s_.end() && std::abs(*it - s) <= 1e-9) {
        if (speed > 1e-9 && i > 0 && i + 1 < static_cast<int>(path_.size()) &&
            path_[i].type != path_[i + 1].type) return 0.0;
        if (!retreat) ++i;
    }
    const double dv = decel * dt;
    for (; i > 0 && i < static_cast<int>(path_.size()); i += retreat ? -1 : 1) {
        const int near = retreat ? i : i - 1;
        const double d = sign * (s_[near] - s);
        if (d > remaining || d > target * dt + target * target / (2 * decel)) break;
        if (d > 1e-9 && path_[near].type != path_[near + 1].type) {
            remaining = d;
            break;
        }
        // Leave a whole control step to brake before crossing a lower limit.
        const double limit = limits_->speed[i];
        if (limit < target)
            target = std::min(target, std::max(limit, std::sqrt(limit * limit + dv * dv +
                              2 * decel * std::max(0.0, d)) - dv));
    }
    // Exact discrete braking distance for s_next = s + v_next * dt.
    // The last moving sample reaches the cusp and the following sample holds zero.
    if (remaining < target * dt + target * target / (2 * decel)) {
        const double n = std::max(1.0, std::ceil((std::sqrt(1 + 8 * remaining / (dv * dt)) - 1) / 2));
        target = std::min(target, remaining / (n * dt) + (n - 1) * dv / 2);
    }
    return target;
}

bool PathTrack::empty() const {
    return path_.size() < 2 || length_ <= 1e-6;
}

RoughWp PathTrack::poseAtS(double query_s) const {
    if (path_.empty()) return {};
    if (query_s <= 0.0) return path_.front();
    if (query_s >= length_ - 1e-9) return path_.back();

    auto it = std::lower_bound(s_.begin(), s_.end(), query_s - (limits_ ? 1e-9 : 0.0));
    size_t idx = static_cast<size_t>(std::distance(s_.begin(), it));
    if (idx == 0) return path_.front();
    if (idx >= path_.size()) return path_.back();

    const double seg_len = s_[idx] - s_[idx - 1];
    const double ratio = seg_len > 1e-9 ? std::min(1.0, (query_s - s_[idx - 1]) / seg_len) : 1.0;
    const RoughWp& a = path_[idx - 1];
    const RoughWp& b = path_[idx];

    RoughWp out;
    out.x = a.x + (b.x - a.x) * ratio;
    out.y = a.y + (b.y - a.y) * ratio;
    out.theta = normAngle(a.theta + normAngle(b.theta - a.theta) * ratio);
    out.type = limits_ || ratio >= 0.5 ? b.type : a.type;
    return out;
}

WpType PathTrack::typeAtS(double query_s) const {
    return poseAtS(query_s).type;
}

}  // namespace multi_vehicle
}  // namespace forklift_planner
