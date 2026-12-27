#pragma once

#include <algorithm>
#include <string>
#include <vector>

#include "forklift_planner/multi_vehicle/vehicle_agent.h"

namespace forklift_planner {
namespace multi_vehicle {

// Track the furthest point reached on each actual transport leg. Replanning,
// retreats, a changed action or a new path version cannot revive a stalled task.
class BatchProgress {
public:
    explicit BatchProgress(size_t count) : vehicles_(count) {}

    std::string observe(const std::vector<VehicleAgent>& agents, double dt,
                        double pickup, double unload, double timeout) {
        bool any_progress = false, all_servicing = true;
        std::string failure;
        for (size_t i = 0; i < agents.size(); ++i) {
            const auto& v = agents[i];
            auto& state = vehicles_[i];
            const bool departure = v.mission_phase == MissionPhase::TO_B ||
                                   v.mission_phase == MissionPhase::UNLOAD_DWELL;
            const bool loading = v.mission_phase == MissionPhase::PICKUP_DWELL;
            const bool unloading = v.mission_phase == MissionPhase::UNLOAD_DWELL;
            const int leg = v.task_count * 2 + int(departure);
            const bool new_leg = leg > state.leg && v.active();
            if (new_leg) {
                state.leg = leg;
                state.high = 0;
                state.service = 0;
            }
            const bool progressed = v.active() && leg == state.leg && v.path_s >= state.high + 0.001;
            if (progressed) state.high = v.path_s;
            const bool service = v.mode == VehicleMode::DWELL && (loading || unloading) &&
                v.dwell_remaining > 1e-9 && state.service + dt <= (loading ? pickup : unload) + 1e-9;
            if (service) state.service += dt;
            if (progressed) {
                state.elapsed = 0;
                any_progress = true;
            } else if (!service) {
                state.elapsed += dt;
            }
            all_servicing &= service;
            state.longest = std::max(state.longest, state.elapsed);
            if (state.elapsed + 1e-9 >= timeout && failure.empty())
                failure = "NO_PROGRESS_V" + std::to_string(v.id);
        }
        if (any_progress) fleet_elapsed_ = 0;
        else if (!all_servicing) fleet_elapsed_ += dt;
        fleet_longest_ = std::max(fleet_longest_, fleet_elapsed_);
        return fleet_elapsed_ + 1e-9 >= 60.0 ? "NO_PROGRESS_FLEET" : failure;
    }

    double fleetMax() const { return fleet_longest_; }
    double vehicleMax(size_t i) const { return vehicles_[i].longest; }

private:
    struct State {
        int leg = -1;
        double high = 0, service = 0, elapsed = 0, longest = 0;
    };
    std::vector<State> vehicles_;
    double fleet_elapsed_ = 0, fleet_longest_ = 0;
};

}  // namespace multi_vehicle
}  // namespace forklift_planner
