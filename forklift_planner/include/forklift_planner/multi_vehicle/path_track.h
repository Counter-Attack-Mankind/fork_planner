#pragma once

#include <memory>
#include <vector>

#include "forklift_planner/path_generator.h"

namespace forklift_planner {
namespace multi_vehicle {

class PathTrack {
public:
    void set(const RoughPath& path);
    void setMotionLimits(const MapParam& mp, double lateral_accel);
    bool hasMotionLimits() const { return bool(limits_); }
    double steeringAt(double s) const;
    double speedLimit(double s, double speed, double dt, double decel, double target,
                      bool retreat = false, double stop_s = -1.0) const;

    bool empty() const;
    double length() const { return length_; }
    const RoughPath& path() const { return path_; }
    const std::vector<double>& cumulative_s() const { return s_; }

    RoughWp poseAtS(double s) const;
    WpType typeAtS(double s) const;

private:
    struct Limits {
        std::vector<double> steering, speed;
    };
    std::shared_ptr<const Limits> limits_;
    RoughPath path_;
    std::vector<double> s_;
    double length_ = 0.0;
};

}  // namespace multi_vehicle
}  // namespace forklift_planner
