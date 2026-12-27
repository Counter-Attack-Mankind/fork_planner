#include "forklift_planner/path_generator_internal.h"
#include "forklift_map/common/clothoid.h"

#include <algorithm>
#include <cmath>

namespace {

using forklift_geom::ClothoidTurn;
using namespace forklift_planner::path_internal;

// All poses refer to the rear axle. Construct the common road section from
// north to south, then reverse its traversal (and heading) for loaded returns.
struct LaneBuilder {
    const MapParam& mp;
    PathGenerationInfo* info;
    double ds;
    bool feasible = true;

    ClothoidTurn bend(double angle, double ramp) const {
        return forklift_geom::build_clothoid_turn(angle, mp.turn_max_curvature() * 0.997,
                                                 std::min(mp.turn_ramp_len(), ramp), ds, true);
    }

    void line(RoughPath& path, double x, double y, bool allow_reverse = false) {
        const auto start = path.back();
        const double dx = x - start.x, dy = y - start.y;
        const double c = std::cos(start.theta), s = std::sin(start.theta);
        const double distance = dx * c + dy * s;
        if (std::abs(dx * s - dy * c) > 1e-6 || (!allow_reverse && distance < -1e-6))
            feasible = false;
        if (std::abs(distance) < 1e-8) return;
        const int n = static_cast<int>(std::ceil(std::abs(distance) / ds));
        for (int i = 1; i <= n; ++i) {
            const double t = double(i) / n;
            path.push_back({start.x + t * dx, start.y + t * dy, start.theta,
                            distance > 0 ? WpType::FORWARD : WpType::REVERSE});
        }
    }

    void append(RoughPath& path, const ClothoidTurn& turn, int gear, bool shift = false) {
        if (turn.pts.empty()) { feasible = false; return; }
        const auto start = path.back();
        const double c = gear * std::cos(start.theta), s = gear * std::sin(start.theta);
        DebugPathLayer layer;
        if (info) {
            layer.type = shift ? DebugPathLayerType::LANE_SHIFT : DebugPathLayerType::CLOTHOID;
            layer.label = shift ? "lane shift" : "lane turn";
            layer.points.push_back({start.x, start.y});
        }
        for (size_t i = 1; i < turn.pts.size(); ++i) {
            const auto& p = turn.pts[i];
            path.push_back({start.x + c * p.x - s * p.y, start.y + s * p.x + c * p.y,
                            normalize_angle(start.theta + turn.headings[i]),
                            gear > 0 ? WpType::FORWARD : WpType::REVERSE});
            if (info) layer.points.push_back({path.back().x, path.back().y});
        }
        if (info) info->debug_layers.push_back(std::move(layer));
    }

    // Two reflected clothoids have exactly twice the first one's lateral offset.
    void shift(RoughPath& path, double lateral, int gear, double ramp) {
        if (std::abs(lateral) < 1e-7) return;
        double lo = 0.0, hi = kPi / 2;
        for (int i = 0; i < 32; ++i) {
            const double angle = (lo + hi) / 2;
            auto turn = bend(angle, ramp);
            if (turn.pts.empty()) { feasible = false; return; }
            if (2 * turn.pts.back().y < std::abs(lateral)) lo = angle;
            else hi = angle;
        }
        const double angle = std::copysign(hi, gear * lateral);
        append(path, bend(angle, ramp), gear, true);
        append(path, bend(-angle, ramp), gear, true);
    }

    RoughPath exit(const Slot& slot, int heading, double lane_y) {
        const int north = std::sin(slot.dock_theta) > 0 ? 1 : -1;
        const int corridor = slot.row_id / 2 + 1;
        const bool depot = slot.id == 101;
        // Clear the mouth before turning, then immediately merge onto the
        // painted lane. A1 itself sits in the wider opening between shelves.
        const double margin = mp.vehicle_width / 2 + 0.040;
        const bool edge = std::min(slot.cx, mp.field_width - slot.cx) < mp.vehicle_width / 2 + 0.04;
        const bool outside_top = edge && corridor == 1 && north > 0;
        const double y = depot || outside_top ? lane_y : north > 0 ? corridor_min_y(mp, corridor) + margin
                                                     : corridor_max_y(mp, corridor) - margin;
        RoughPath path{{slot.cx, slot.cy - north * mp.rear_axle_to_center,
                        slot.dock_theta, WpType::REVERSE}};
        const auto turn = bend(-north * heading * kPi / 2, depot ? 0.24 : outside_top ? 0.31 : 0.075);
        const double begin = y + north * turn.t_in;
        if ((path.back().y - begin) * north <= 0) feasible = false;
        // The nose swings towards the field boundary in the outside bays.
        // Offset the rear axle inside the opening before starting that turn.
        if (edge && !outside_top) {
            shift(path, north * heading * 0.010, -1, 0.025);
            if ((path.back().y - begin) * north < 0) feasible = false;
        }
        line(path, path.back().x, begin, true);
        if (!depot && !outside_top && corridor == 1) {
            // Continue the bay turn past the horizontal tangent, then
            // unwind directly onto the lane without a separate S shift.
            const int sign = -north * heading;
            double lo = 0.0, hi = kPi / 2;
            for (int i = 0; i < 32; ++i) {
                const double angle = (lo + hi) / 2;
                const auto first = bend(kPi / 2 + angle, 0.075);
                const auto last = bend(-angle, 0.24);
                if (first.pts.empty() || last.pts.empty()) { feasible = false; return path; }
                const double depth = first.pts.back().x - std::sin(angle) * last.pts.back().x -
                                     std::cos(angle) * last.pts.back().y;
                if (depth > north * (begin - lane_y)) lo = angle;
                else hi = angle;
            }
            append(path, bend(sign * (kPi / 2 + hi), 0.075), -1);
            append(path, bend(-sign * hi, 0.24), -1, true);
            return path;
        }
        append(path, turn, -1);
        shift(path, heading * (lane_y - path.back().y), -1, 0.24);
        return path;
    }

    // Incoming/outgoing tangents intersect at the fixed lane crossing.
    void corner(RoughPath& path, double x, double y, double angle) {
        const auto turn = bend(angle, 0.14);
        const double yaw = path.back().theta;
        line(path, x - turn.t_in * std::cos(yaw), y - turn.t_in * std::sin(yaw));
        append(path, turn, 1);
    }

    void join(RoughPath& path, const RoughPath& next) {
        if (std::abs(normalize_angle(path.back().theta - next.front().theta)) > 1e-6)
            feasible = false;
        line(path, next.front().x, next.front().y, true);
        path.insert(path.end(), next.begin() + 1, next.end());
    }
};

double horizontal(int sign) { return sign > 0 ? 0.0 : kPi; }

}  // namespace

RoughPath PathGenerator::generateA1LaneRoute(const Slot& a1, const Slot& b, bool outbound,
                                            PathGenerationInfo* info) const {
    if (info) *info = {};
    if (!(mp_.path_resolution > 0 && mp_.turn_max_curvature() > 0 && mp_.max_steer_rate > 0))
        return {};
    LaneBuilder builder{mp_, info, std::min(mp_.path_resolution, 0.01)};
    const int corridor = corridor_id(b.row_id);
    const int side = b.cx < spine_x_ ? -1 : 1;
    const int bypass = outbound ? -1 : 1;
    const bool reverse_road = corridor == 2 && side < 0;
    const int a_heading = corridor == 1 ? side : reverse_road ? 1 : -1;
    const double top = corridor_lane_y(mp_, 1, HDir::RIGHT);
    const double lower = corridor_lane_y(mp_, corridor, b.row_id == 3 ? HDir::LEFT : HDir::RIGHT);
    auto a_exit = builder.exit(a1, a_heading, top);
    auto b_exit = builder.exit(b, side, lower);
    RoughPath route = outbound ? a_exit : b_exit;
    if (corridor > 1) {
        const double aisle = bypass < 0 ? left_bypass_x_ - dual_lane_offset(mp_.row1_left_aisle)
                                        : right_bypass_x_ + dual_lane_offset(mp_.row1_left_aisle);
        const double middle = corridor == 2 ? lower : corridor_lane_y(mp_, 2, HDir::LEFT);
        const auto curve = builder.bend(-bypass * kPi / 2, 0.14);
        RoughPath road{{aisle - bypass * curve.t_in, top, horizontal(bypass), WpType::FORWARD}};
        builder.append(road, curve, 1);
        builder.corner(road, aisle, middle, -bypass * kPi / 2);
        if (corridor > 2) {
            builder.corner(road, spine_x_, middle, bypass * kPi / 2);
            double x = spine_x_;
            if (corridor == 4) {
                const double offset = (outbound ? -1 : 1) * dual_lane_offset(mp_.row3_center_aisle);
                builder.line(road, x, mp_.y4());
                builder.shift(road, offset, 1, 0.16);
                x += offset;
            }
            builder.corner(road, x, lower, (outbound ? side : -side) * kPi / 2);
        }
        if (!outbound) {
            std::reverse(road.begin(), road.end());
            for (auto& wp : road) wp.theta = norm_angle(wp.theta + kPi);
        }
        if (reverse_road) {
            for (auto& wp : road) {
                wp.theta = norm_angle(wp.theta + kPi);
                wp.type = WpType::REVERSE;
            }
        }
        builder.join(route, road);
    }
    auto& arrival = outbound ? b_exit : a_exit;
    std::reverse(arrival.begin(), arrival.end());
    for (auto& wp : arrival) wp.type = WpType::FORWARD;
    builder.join(route, arrival);
    return builder.feasible ? route : RoughPath{};
}
