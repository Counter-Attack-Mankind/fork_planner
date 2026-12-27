#include <ros/ros.h>
#include <ros/package.h>
#include <XmlRpcValue.h>

#include <algorithm>
#include <cstdint>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <filesystem>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/Point.h>
#include <sandbox_msgs/RecoverySnapshot.h>
#include <sandbox_msgs/BridgeEscapeCommand.h>
#include <sandbox_msgs/NlpRecoveryTrajectory.h>
#include <sandbox_msgs/NlpRecoveryPoint.h>
#include <sandbox_msgs/NlpRecoveryVehicleTrajectory.h>
#include <sandbox_msgs/RecoveryVehicleState.h>
#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "forklift_map/forklift_map.h"
#include "forklift_map/map_param.h"
#include "forklift_nlp_recovery/corridor_builder.h"
#include "forklift_nlp_recovery/cooperative/cooperative_initial_guess.h"
#include "forklift_nlp_recovery/cooperative/cooperative_nlp_solver.h"
#include "forklift_nlp_recovery/candidate_selector.h"
#include "forklift_nlp_recovery/case_manager.h"
#include "forklift_nlp_recovery/hybrid_astar.h"
#include "forklift_nlp_recovery/initial_guess.h"
#include "forklift_nlp_recovery/nlp_solver.h"
#include "forklift_nlp_recovery/optimization_input.h"
#include "forklift_nlp_recovery/recovery_stage_visualization.h"

namespace forklift_nlp_recovery {
namespace {

enum class OperatingMode { DEBUG, AUTO };

std_msgs::ColorRGBA color(float r, float g, float b, float a = 1.0f) {
    std_msgs::ColorRGBA value;
    value.r = r;
    value.g = g;
    value.b = b;
    value.a = a;
    return value;
}

geometry_msgs::Point point(double x, double y, double z) {
    geometry_msgs::Point value;
    value.x = x;
    value.y = y;
    value.z = z;
    return value;
}

void setYaw(geometry_msgs::Quaternion& orientation, double yaw) {
    orientation.z = std::sin(yaw * 0.5);
    orientation.w = std::cos(yaw * 0.5);
}

std::string poseText(const std::string& name, const Pose2d& pose) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(2) << name << " (" << pose.x << ", "
        << pose.y << ") yaw=" << pose.yaw * 180.0 / M_PI << " deg";
    return out.str();
}

std_msgs::ColorRGBA analysisColor(size_t index) {
    static const std::vector<std_msgs::ColorRGBA> palette{
        color(0.05f, 0.45f, 1.0f, 0.95f),
        color(0.75f, 0.20f, 0.95f, 0.95f),
        color(0.10f, 0.80f, 0.30f, 0.95f),
        color(0.95f, 0.65f, 0.05f, 0.95f),
        color(0.10f, 0.80f, 0.85f, 0.95f),
        color(0.95f, 0.25f, 0.45f, 0.95f),
    };
    return palette[index % palette.size()];
}

}  // namespace

class RecoveryVisualizerNode {
public:
    RecoveryVisualizerNode() : private_nh_("~") {
        ros::NodeHandle global_nh;
        map_param_ = MapParam::fromROSParam(global_nh);
        map_ = std::make_unique<ForkliftMap>(map_param_);
        private_nh_.param<std::string>("mode", mode_name_, "debug");
        std::transform(mode_name_.begin(), mode_name_.end(), mode_name_.begin(),
                       [](unsigned char value) { return std::tolower(value); });
        if (mode_name_ == "auto") {
            mode_ = OperatingMode::AUTO;
        } else if (mode_name_ != "debug") {
            ROS_ERROR("[nlp_recovery] unsupported mode='%s'; using debug",
                      mode_name_.c_str());
            mode_name_ = "debug";
        }
        XmlRpc::XmlRpcValue configured_ids;
        if (private_nh_.getParam("vehicle_ids", configured_ids) &&
            configured_ids.getType() == XmlRpc::XmlRpcValue::TypeArray) {
            for (int i = 0; i < configured_ids.size(); ++i) {
                if (configured_ids[i].getType() != XmlRpc::XmlRpcValue::TypeInt) {
                    ROS_WARN("[nlp_recovery] ignoring non-integer vehicle_ids[%d]", i);
                    continue;
                }
                const int id = static_cast<int>(configured_ids[i]);
                if (std::find(debug_vehicle_ids_.begin(), debug_vehicle_ids_.end(), id) ==
                    debug_vehicle_ids_.end()) {
                    debug_vehicle_ids_.push_back(id);
                }
            }
        }
        private_nh_.param<std::string>("snapshot_topic", snapshot_topic_,
                                       "/forklift_planner/recovery_snapshot");
        private_nh_.param<std::string>("debug_output_file", debug_output_file_,
                                       "/tmp/forklift_nlp_recovery_input.yaml");
        private_nh_.param<std::string>("results_dir", results_directory_,
                                       "package://forklift_nlp_recovery/results");
        private_nh_.param<std::string>("case_dir", case_directory_,
                                       "package://forklift_nlp_recovery/case");
        private_nh_.param("offline_case_number", offline_case_number_, 0);
        private_nh_.param("execute_after_solve", execute_after_solve_, false);
        int initial_guess_nodes = static_cast<int>(initial_guess_config_.node_count);
        private_nh_.param("initial_guess_nodes", initial_guess_nodes,
                          initial_guess_nodes);
        initial_guess_config_.node_count = initial_guess_nodes > 0 ?
            static_cast<size_t>(initial_guess_nodes) : 0;
        private_nh_.param("initial_guess_time_margin",
                          initial_guess_config_.time_margin,
                          initial_guess_config_.time_margin);
        private_nh_.param("solver_min_time_scale", solver_config_.min_time_scale,
                          solver_config_.min_time_scale);
        private_nh_.param("solver_max_time_scale", solver_config_.max_time_scale,
                          solver_config_.max_time_scale);
        private_nh_.param("solver_time_weight", solver_config_.time_weight,
                          solver_config_.time_weight);
        private_nh_.param("solver_acceleration_weight",
                          solver_config_.acceleration_weight,
                          solver_config_.acceleration_weight);
        private_nh_.param("solver_steer_rate_weight",
                          solver_config_.steer_rate_weight,
                          solver_config_.steer_rate_weight);
        private_nh_.param("solver_control_smooth_weight",
                          solver_config_.control_smooth_weight,
                          solver_config_.control_smooth_weight);
        private_nh_.param("solver_reference_direction_weight",
                          solver_config_.reference_direction_weight,
                          solver_config_.reference_direction_weight);
        private_nh_.param("terminal_position_weight",
                          solver_config_.terminal_position_weight,
                          solver_config_.terminal_position_weight);
        private_nh_.param("terminal_heading_weight",
                          solver_config_.terminal_heading_weight,
                          solver_config_.terminal_heading_weight);
        private_nh_.param("solver_direction_smoothing_speed",
                          solver_config_.direction_smoothing_speed,
                          solver_config_.direction_smoothing_speed);
        private_nh_.param("solver_direction_switch_speed_threshold",
                          solver_config_.direction_switch_speed_threshold,
                          solver_config_.direction_switch_speed_threshold);
        private_nh_.param("solver_max_iterations", solver_config_.max_iterations,
                          solver_config_.max_iterations);
        private_nh_.param("solver_tolerance", solver_config_.tolerance,
                          solver_config_.tolerance);
        private_nh_.param("solver_acceptable_tolerance",
                          solver_config_.acceptable_tolerance,
                          solver_config_.acceptable_tolerance);
        private_nh_.param("solver_print_level", solver_config_.print_level,
                          solver_config_.print_level);
        int validation_substeps = static_cast<int>(solver_config_.validation_substeps);
        private_nh_.param("solver_validation_substeps", validation_substeps,
                          validation_substeps);
        solver_config_.validation_substeps = validation_substeps > 0 ?
            static_cast<size_t>(validation_substeps) : 0;
        private_nh_.param("solver_validation_tolerance",
                          solver_config_.validation_tolerance,
                          solver_config_.validation_tolerance);
        private_nh_.param("expansion_step", config_.expansion_step, config_.expansion_step);
        private_nh_.param("exit_search_step", config_.exit_search_step,
                          config_.exit_search_step);
        private_nh_.param("cusp_clearance", config_.cusp_clearance,
                          config_.cusp_clearance);
        private_nh_.param("stc_inset_reduction", config_.stc_inset_reduction,
                          config_.stc_inset_reduction);
        private_nh_.param("max_start_correction", config_.max_start_correction,
                          config_.max_start_correction);
        builder_ = std::make_unique<CorridorBuilder>(
            map_param_, map_->shelf_blocks(), config_);
        VehicleParameters vehicle_parameters;
        vehicle_parameters.length = map_param_.vehicle_length;
        vehicle_parameters.width = map_param_.vehicle_width;
        vehicle_parameters.rear_axle_to_center = map_param_.rear_axle_to_center;
        vehicle_parameters.disc_radius = builder_->vehicleRadius();
        vehicle_parameters.wheel_base = map_param_.wheel_base;
        vehicle_parameters.max_steer_angle = map_param_.max_steer_angle;
        vehicle_parameters.max_steer_rate = map_param_.max_steer_rate;
        const std::string planner_ns = "forklift_planner/multi_vehicle/";
        global_nh.param(planner_ns + "nominal_speed",
                        vehicle_parameters.nominal_speed, 0.20);
        global_nh.param(planner_ns + "max_speed",
                        vehicle_parameters.max_speed, 0.26);
        global_nh.param(planner_ns + "max_accel",
                        vehicle_parameters.max_accel, 0.20);
        global_nh.param(planner_ns + "max_decel",
                        vehicle_parameters.max_decel, 0.30);
        global_nh.param(planner_ns + "deadlock_retreat_speed",
                        vehicle_parameters.fixed_retreat_speed, 0.10);
        input_builder_ = std::make_unique<OptimizationInputBuilder>(
            *builder_, vehicle_parameters);
        private_nh_.param("stopped_speed_tolerance",
                          candidate_config_.stopped_speed_tolerance,
                          candidate_config_.stopped_speed_tolerance);
        private_nh_.param("sweep_step", candidate_config_.sweep_step,
                          candidate_config_.sweep_step);
        private_nh_.param("minimum_effective_gain",
                          candidate_config_.minimum_effective_gain,
                          candidate_config_.minimum_effective_gain);
        private_nh_.param("maximum_negative_gain",
                          candidate_config_.maximum_negative_gain,
                          candidate_config_.maximum_negative_gain);
        private_nh_.param("bridge_escape_rear_clearance",
                          candidate_config_.bridge_escape_rear_clearance,
                          candidate_config_.bridge_escape_rear_clearance);
        candidate_selector_ = std::make_unique<CandidateSelector>(
            map_param_, map_->shelf_blocks(), candidate_config_, *input_builder_);
        private_nh_.param("hybrid_integration_step", hybrid_config_.integration_step,
                          hybrid_config_.integration_step);
        private_nh_.param("hybrid_collision_check_step",
                          hybrid_config_.collision_check_step,
                          hybrid_config_.collision_check_step);
        private_nh_.param("hybrid_xy_resolution", hybrid_config_.xy_resolution,
                          hybrid_config_.xy_resolution);
        private_nh_.param("hybrid_yaw_bins", hybrid_config_.yaw_bins,
                          hybrid_config_.yaw_bins);
        private_nh_.param("hybrid_goal_position_tolerance",
                          hybrid_config_.goal_position_tolerance,
                          hybrid_config_.goal_position_tolerance);
        private_nh_.param("hybrid_goal_yaw_tolerance",
                          hybrid_config_.goal_yaw_tolerance,
                          hybrid_config_.goal_yaw_tolerance);
        private_nh_.param("hybrid_reverse_cost", hybrid_config_.reverse_cost,
                          hybrid_config_.reverse_cost);
        private_nh_.param("hybrid_direction_switch_cost",
                          hybrid_config_.direction_switch_cost,
                          hybrid_config_.direction_switch_cost);
        private_nh_.param("hybrid_max_expansions", hybrid_config_.max_expansions,
                          hybrid_config_.max_expansions);
        hybrid_planner_ = std::make_unique<HybridAstarPlanner>(hybrid_config_);
        initial_guess_generator_ = std::make_unique<InitialGuessGenerator>(
            initial_guess_config_, *builder_);
        nlp_solver_ = std::make_unique<NlpSolver>(solver_config_, *builder_);
        cooperative_initial_guess_generator_ =
            std::make_unique<CooperativeInitialGuessGenerator>(initial_guess_config_);
        cooperative_nlp_solver_ =
            std::make_unique<CooperativeNlpSolver>(solver_config_, *builder_);
        int experiment_vehicle_count = 0;
        int experiment_seed = 0;
        global_nh.param("forklift_planner/multi_vehicle/vehicle_count",
                        experiment_vehicle_count, experiment_vehicle_count);
        global_nh.param("forklift_planner/multi_vehicle/random_seed",
                        experiment_seed, experiment_seed);
        if (experiment_vehicle_count > 0) {
            case_prefix_ = std::to_string(experiment_vehicle_count) + "v_" +
                           std::to_string(experiment_seed);
        }
        const std::string package_prefix = "package://forklift_nlp_recovery";
        const std::string package_path = ros::package::getPath("forklift_nlp_recovery");
        const auto resolve_package_path = [&](std::string& path) {
            if (!package_path.empty() &&
                path.compare(0, package_prefix.size(), package_prefix) == 0) {
                path = package_path + path.substr(package_prefix.size());
            }
        };
        resolve_package_path(case_directory_);
        resolve_package_path(results_directory_);
        case_manager_ = std::make_unique<CaseManager>(case_directory_, results_directory_);
        marker_pub_ = private_nh_.advertise<visualization_msgs::MarkerArray>(
            "/forklift_nlp_recovery/markers", 1, true);
        trajectory_pub_ = private_nh_.advertise<sandbox_msgs::NlpRecoveryTrajectory>(
            "/forklift_planner/nlp_recovery_trajectory", 1, true);
        bridge_escape_pub_ = private_nh_.advertise<sandbox_msgs::BridgeEscapeCommand>(
            "/forklift_planner/bridge_escape_command", 1, true);
        snapshot_sub_ = private_nh_.subscribe(
            snapshot_topic_, 1, &RecoveryVisualizerNode::snapshotCallback, this);
        std::ostringstream selected_ids;
        for (size_t i = 0; i < debug_vehicle_ids_.size(); ++i) {
            if (i != 0) selected_ids << ",";
            selected_ids << debug_vehicle_ids_[i];
        }
        ROS_INFO("[nlp_recovery] solver/validator: mode=%s execute_after_solve=%d debug_ids=[%s] "
                 "disc_radius=%.4f boundary_clearance=%.4f "
                 "shelf_inflation=%.4f topic=%s output=%s "
                 "initial_grid=(N=%zu,margin=%.2f) "
                 "solver_time_scale=[%.2f,%.2f] coop_terminal_weights=(position=%.2f,heading=%.2f) "
                 "validation_substeps=%zu cases=%s results=%s",
                 mode_name_.c_str(), execute_after_solve_, selected_ids.str().c_str(),
                 builder_->vehicleRadius(),
                 builder_->boundaryClearance(), builder_->shelfInflation(),
                 snapshot_topic_.c_str(), debug_output_file_.c_str(),
                 initial_guess_config_.node_count, initial_guess_config_.time_margin,
                 solver_config_.min_time_scale, solver_config_.max_time_scale,
                 solver_config_.terminal_position_weight,
                 solver_config_.terminal_heading_weight,
                 solver_config_.validation_substeps,
                 case_directory_.c_str(),
                 results_directory_.c_str());
    }

private:
    visualization_msgs::Marker baseMarker(const std::string& ns, int id,
                                          int type) const {
        visualization_msgs::Marker marker;
        marker.header.frame_id = map_param_.frame_id;
        marker.header.stamp = ros::Time::now();
        marker.ns = ns;
        marker.id = id;
        marker.type = type;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        return marker;
    }

    void addRectangle(visualization_msgs::MarkerArray& markers,
                      const std::string& ns, int id, const Aabb& box,
                      double z, double width, const std_msgs::ColorRGBA& rgba) const {
        auto marker = baseMarker(ns, id, visualization_msgs::Marker::LINE_STRIP);
        marker.scale.x = width;
        marker.color = rgba;
        marker.points = {point(box.min_x, box.min_y, z), point(box.max_x, box.min_y, z),
                         point(box.max_x, box.max_y, z), point(box.min_x, box.max_y, z),
                         point(box.min_x, box.min_y, z)};
        markers.markers.push_back(marker);
    }

    void addRoundedRectangle(
        visualization_msgs::MarkerArray& markers,
        const std::string& ns,
        int id,
        const Aabb& box,
        double radius,
        double z,
        double width,
        const std_msgs::ColorRGBA& rgba) const
    {
        auto marker = baseMarker(ns, id, visualization_msgs::Marker::LINE_STRIP);
        marker.scale.x = width;
        marker.color = rgba;
        constexpr int kArcSegments = 12;
        constexpr double kPi = 3.14159265358979323846;
        auto addArc = [&](double cx, double cy, double start) {
            for (int i = 0; i <= kArcSegments; ++i) {
                const double angle = start + (kPi * 0.5) * i / kArcSegments;
                marker.points.push_back(point(cx + radius * std::cos(angle), cy + radius * std::sin(angle), z));
            }
        };

        // 从右下角开始，逆时针依次绘制
        addArc(box.max_x, box.min_y, -kPi * 0.5);
        addArc(box.max_x, box.max_y, 0.0);
        addArc(box.min_x, box.max_y, kPi * 0.5);
        addArc(box.min_x, box.min_y, kPi);

        // 闭合轮廓
        marker.points.push_back(marker.points.front());
        markers.markers.push_back(marker);
    }

    void addText(visualization_msgs::MarkerArray& markers, const std::string& ns,
                 int id, double x, double y, double z, const std::string& text,
                 const std_msgs::ColorRGBA& rgba, double height = 0.07) const {
        auto marker = baseMarker(ns, id, visualization_msgs::Marker::TEXT_VIEW_FACING);
        marker.pose.position = point(x, y, z);
        marker.scale.z = height;
        marker.color = rgba;
        marker.text = text;
        markers.markers.push_back(marker);
    }

    void addArrow(visualization_msgs::MarkerArray& markers, const std::string& ns,
                  int id, const Pose2d& pose, const std_msgs::ColorRGBA& rgba) const {
        auto marker = baseMarker(ns, id, visualization_msgs::Marker::ARROW);
        marker.pose.position = point(pose.x, pose.y, 0.12);
        setYaw(marker.pose.orientation, pose.yaw);
        marker.scale.x = 0.18;
        marker.scale.y = 0.04;
        marker.scale.z = 0.04;
        marker.color = rgba;
        markers.markers.push_back(marker);
    }

    void addSolidPoint(visualization_msgs::MarkerArray& markers,
                       const std::string& ns, int id, const Pose2d& pose,
                       const std_msgs::ColorRGBA& rgba) const {
        auto marker = baseMarker(ns, id, visualization_msgs::Marker::SPHERE);
        marker.pose.position = point(pose.x, pose.y, 0.13);
        marker.scale.x = 0.075;
        marker.scale.y = 0.075;
        marker.scale.z = 0.075;
        marker.color = rgba;
        marker.color.a = 1.0f;
        markers.markers.push_back(marker);
    }

    void addDisc(visualization_msgs::MarkerArray& markers, const std::string& ns,
                 int id, const Pose2d& rear_axle_pose,
                 const std_msgs::ColorRGBA& rgba) const {
        const Pose2d center = builder_->bodyCenter(rear_axle_pose);
        auto marker = baseMarker(ns, id, visualization_msgs::Marker::CYLINDER);
        marker.pose.position = point(center.x, center.y, 0.025);
        marker.scale.x = 2.0 * builder_->vehicleRadius();
        marker.scale.y = 2.0 * builder_->vehicleRadius();
        marker.scale.z = 0.05;
        marker.color = rgba;
        markers.markers.push_back(marker);
    }

    void addDiscCenter(visualization_msgs::MarkerArray& markers,
                       const std::string& ns, int id,
                       const Pose2d& rear_axle_pose,
                       const std_msgs::ColorRGBA& rgba) const {
        const Pose2d center = builder_->bodyCenter(rear_axle_pose);
        auto marker = baseMarker(ns, id, visualization_msgs::Marker::SPHERE);
        marker.pose.position = point(center.x, center.y, 0.09);
        marker.scale.x = 0.04;
        marker.scale.y = 0.04;
        marker.scale.z = 0.04;
        marker.color = rgba;
        markers.markers.push_back(marker);
    }

    void addBody(visualization_msgs::MarkerArray& markers, const std::string& ns,
                 int id, const Pose2d& rear_axle_pose,
                 const std_msgs::ColorRGBA& rgba) const {
        const Pose2d center = builder_->bodyCenter(rear_axle_pose);
        auto marker = baseMarker(ns, id, visualization_msgs::Marker::CUBE);
        marker.pose.position = point(center.x, center.y, 0.055);
        setYaw(marker.pose.orientation, rear_axle_pose.yaw);
        marker.scale.x = map_param_.vehicle_length;
        marker.scale.y = map_param_.vehicle_width;
        marker.scale.z = 0.07;
        marker.color = rgba;
        markers.markers.push_back(marker);
    }

    void addMap(visualization_msgs::MarkerArray& markers) const {
        int id = 0;
        for (const auto& shelf : map_->shelf_blocks()) {
            auto cube = baseMarker("shelves_original", id,
                                   visualization_msgs::Marker::CUBE);
            cube.pose.position = point(shelf.cx(), shelf.cy(), 0.04);
            cube.scale.x = shelf.w;
            cube.scale.y = shelf.h;
            cube.scale.z = 0.08;
            cube.color = color(0.35f, 0.35f, 0.42f, 0.55f);
            markers.markers.push_back(cube);
            ++id;
        }
        const Aabb field{0.0, map_param_.field_width, 0.0, map_param_.field_height};
        addRectangle(markers, "map_boundary", 0, field, 0.02, 0.02,
                     color(0.1f, 0.1f, 0.1f, 1.0f));
    }

    void addVehicleAnalysis(visualization_msgs::MarkerArray& markers,
                            const NlpVehicleInput& vehicle,
                            const std::string& name, int id_offset,
                            const std_msgs::ColorRGBA& rgba,
                            bool show_frozen_start = true) {
        const Pose2d& frozen_start = vehicle.frozen_initial_state.rear_axle_pose;
        const Pose2d& start = vehicle.initial_state.rear_axle_pose;
        if (show_frozen_start) {
            addBody(markers, name + "_frozen_body", id_offset, frozen_start,
                    color(rgba.r, rgba.g, rgba.b, 0.30f));
            addSolidPoint(markers, name + "_frozen_start_point", id_offset, frozen_start,
                          color(1.0f, 0.45f, 0.0f, 1.0f));
            addText(markers, name + "_frozen_start_text", id_offset,
                    frozen_start.x, frozen_start.y, 0.22,
                    poseText("V" + std::to_string(vehicle.id) + " frozen rear", frozen_start),
                    color(1.0f, 0.45f, 0.0f, 1.0f));
        }
        addDisc(markers, name + "_disc", id_offset, start,
                color(rgba.r, rgba.g, rgba.b, 0.20f));
        addDiscCenter(markers, name + "_disc_center", id_offset, start,
                      color(rgba.r, rgba.g, rgba.b, 1.0f));
        addBody(markers, name + "_body", id_offset, start,
                color(rgba.r, rgba.g, rgba.b, 0.48f));
        addSolidPoint(markers, name + "_start_point", id_offset, start,
                      color(1.0f, 0.0f, 0.0f, 1.0f));
        addArrow(markers, name + "_start_arrow", id_offset, start,
                 color(1.0f, 0.0f, 0.0f, 1.0f));
        addText(markers, name + "_start_text", id_offset, start.x, start.y, 0.28,
                poseText("V" + std::to_string(vehicle.id) + " NLP start rear", start),
                color(1.0f, 0.0f, 0.0f, 1.0f));

        auto path_marker = baseMarker(name + "_offline_path", id_offset,
                                      visualization_msgs::Marker::LINE_STRIP);
        path_marker.scale.x = 0.018;
        path_marker.color = rgba;
        for (const PathPoint& path_point : vehicle.original_path) {
            path_marker.points.push_back(
                point(path_point.pose.x, path_point.pose.y, 0.11));
        }
        markers.markers.push_back(path_marker);

        if (vehicle.raw_aabb_valid) {
            addRectangle(markers, name + "_raw_aabb", id_offset,
                         vehicle.raw_aabb, 0.14, 0.025,
                         color(0.0f, 0.75f, 1.0f, 1.0f));
            addText(markers, name + "_raw_aabb_text", id_offset,
                    (vehicle.raw_aabb.min_x + vehicle.raw_aabb.max_x) * 0.5,
                    (vehicle.raw_aabb.min_y + vehicle.raw_aabb.max_y) * 0.5,
                    0.17, "V" + std::to_string(vehicle.id) + " raw AABB",
                    color(0.0f, 0.75f, 1.0f, 1.0f), 0.055);
        }
        if (vehicle.stc_valid) {
            addRectangle(markers, name + "_safe_stc", id_offset,
                         vehicle.safe_stc, 0.16, 0.025,
                         color(0.85f, 0.1f, 0.95f, 1.0f));
            addText(markers, name + "_safe_stc_text", id_offset,
                    (vehicle.safe_stc.min_x + vehicle.safe_stc.max_x) * 0.5,
                    (vehicle.safe_stc.min_y + vehicle.safe_stc.max_y) * 0.5,
                    0.19, "V" + std::to_string(vehicle.id) + " safe STC",
                    color(0.85f, 0.1f, 0.95f, 1.0f), 0.055);
        }
        if (!vehicle.corridor_valid) {
            addText(markers, name + "_failure", id_offset, start.x, start.y + 0.15, 0.3,
                    name + " FAILED: " + vehicle.corridor_reason,
                    color(1.0f, 0.05f, 0.05f, 1.0f), 0.06);
            ROS_WARN_THROTTLE(2.0, "[nlp_recovery] %s corridor failed: %s",
                              name.c_str(), vehicle.corridor_reason.c_str());
            return;
        }
        if (!vehicle.terminal_valid) return;
        addSolidPoint(markers, name + "_terminal_point", id_offset,
                      vehicle.terminal.pose, color(0.0f, 1.0f, 0.0f, 1.0f));
        addArrow(markers, name + "_terminal_arrow", id_offset,
                 vehicle.terminal.pose, color(0.0f, 1.0f, 0.0f, 1.0f));
        std::ostringstream terminal_text;
        terminal_text << poseText("V" + std::to_string(vehicle.id) +
                                      " NLP end rear", vehicle.terminal.pose)
                      << " s=" << std::fixed << std::setprecision(2)
                      << vehicle.terminal.path_s << " gen=" << vehicle.terminal.path_gen
                      << " type=" << static_cast<int>(vehicle.terminal.type);
        addText(markers, name + "_terminal_text", id_offset,
                vehicle.terminal.pose.x, vehicle.terminal.pose.y, 0.28,
                terminal_text.str(), color(0.0f, 1.0f, 0.0f, 1.0f));
        ROS_INFO_THROTTLE(2.0, "[nlp_recovery] %s corridor valid: boxes=%zu "
                          "start=(%.3f,%.3f) end=(%.3f,%.3f) s=%.3f gen=%d",
                          name.c_str(), vehicle.corridor.size(), start.x, start.y,
                          vehicle.terminal.pose.x, vehicle.terminal.pose.y,
                          vehicle.terminal.path_s, vehicle.terminal.path_gen);
    }

    void addOrangeVehicle(visualization_msgs::MarkerArray& markers,
                          const sandbox_msgs::RecoveryVehicleState& vehicle) const {
        if (!vehicle.pose_valid) return;
        const Pose2d pose{vehicle.pose.x, vehicle.pose.y, vehicle.pose.theta};
        addDisc(markers, "normal_vehicle_discs", vehicle.id, pose,
                color(1.0f, 0.55f, 0.05f, 0.20f));
        addDiscCenter(markers, "normal_vehicle_centers", vehicle.id, pose,
                      color(1.0f, 0.45f, 0.0f, 1.0f));
        addBody(markers, "normal_vehicle_bodies", vehicle.id, pose,
                color(1.0f, 0.55f, 0.05f, 0.48f));
        addText(markers, "normal_vehicle_ids", vehicle.id, pose.x, pose.y, 0.16,
                "V" + std::to_string(vehicle.id),
                color(1.0f, 0.45f, 0.0f, 1.0f), 0.055);
    }

    const sandbox_msgs::RecoveryVehicleState* findVehicle(
        const sandbox_msgs::RecoverySnapshot& snapshot, int id) const {
        const auto found = std::find_if(
            snapshot.vehicles.begin(), snapshot.vehicles.end(),
            [id](const auto& vehicle) { return vehicle.id == id; });
        return found == snapshot.vehicles.end() ? nullptr : &*found;
    }

    bool ensureOnlineCase(const sandbox_msgs::RecoverySnapshot& snapshot,
                          const std::vector<int>& participant_ids) {
        if (snapshot.recovery_id == 0 || participant_ids.empty()) return false;
        const auto existing = online_case_numbers_.find(snapshot.recovery_id);
        if (existing != online_case_numbers_.end()) return true;
        if (offline_case_number_ > 0) {
            online_case_numbers_.emplace(snapshot.recovery_id,
                                         static_cast<unsigned int>(offline_case_number_));
            return true;
        }
        for (int id : participant_ids) {
            const auto* vehicle = findVehicle(snapshot, id);
            if (vehicle == nullptr || !vehicle->pose_valid || !vehicle->pose_fresh ||
                vehicle->path.size() < 2 ||
                std::abs(vehicle->current_speed) > candidate_config_.stopped_speed_tolerance) {
                return false;
            }
        }
        const CaseDirectory saved = case_manager_->createCase(snapshot, participant_ids);
        if (!saved.success) {
            ROS_ERROR_THROTTLE(2.0, "[nlp_recovery][case] save failed: %s",
                               saved.reason.c_str());
            return false;
        }
        online_case_numbers_.emplace(snapshot.recovery_id, saved.number);
        ROS_INFO("[nlp_recovery][case] recovery_id=%llu saved case/%u",
                 static_cast<unsigned long long>(snapshot.recovery_id), saved.number);
        return true;
    }

    CaseSaveResult createResultArtifacts(const OptimizationInputBuildResult& build,
                                         const NlpInitialGuess& original,
                                         const NlpInitialGuess& actual,
                                         const std::string& stage,
                                         const std::string& reason) {
        CaseSaveResult saved;
        if (locked_.case_number == 0) {
            saved.reason = "online case number is unavailable";
            return saved;
        }
        const ResultDirectory directory = case_manager_->createResult(locked_.case_number);
        if (!directory.success) {
            saved.reason = directory.reason;
            return saved;
        }
        saved.case_id = std::to_string(directory.case_number) + "/" +
                        std::to_string(directory.run_number);
        saved.case_directory = directory.path;
        saved.success = true;
        saved.reason = "ok";
        locked_.result_directory = directory;
        locked_.result_saved = true;
        std::string error;
        case_manager_->writeRunStatus(directory, stage, false, false, reason, error);
        if (!saveInitialGuessArtifacts(build, original, actual, directory.path,
                                       saved.case_id, error)) {
            ROS_ERROR("[nlp_recovery][case] result %s artifact save failed: %s",
                      saved.case_id.c_str(), error.c_str());
            saved.reason = error;
        }
        if (locked_.virtual_bridge_escape) {
            if (!case_manager_->writeVirtualBridgeEscape(
                    directory, locked_.bridge_vehicle_id, locked_.bridge_path_gen,
                    locked_.bridge_frozen_pose, locked_.bridge_target_pose,
                    locked_.bridge_escape_distance, locked_.bridge_motion_direction,
                    error)) {
                ROS_ERROR("[NLP_OFFLINE] virtual Bridge Escape metadata save failed: %s",
                          error.c_str());
            }
        }
        return saved;
    }

    void saveFailureResult(const OptimizationInputBuildResult& build,
                           const std::string& stage, const std::string& reason) {
        if (locked_.result_saved || locked_.case_number == 0) return;
        const CaseSaveResult saved = createResultArtifacts(
            build, NlpInitialGuess{}, NlpInitialGuess{}, stage, reason);
        if (!saved.success) {
            ROS_ERROR("[nlp_recovery][case] failure result save failed: %s",
                      saved.reason.c_str());
            return;
        }
        std::string error;
        case_manager_->writeRunStatus(locked_.result_directory, stage, true, false,
                                      reason, error);
    }

    void clearLockedTransaction() {
        if (locked_.active) {
            ROS_INFO("[nlp_recovery][auto] clear locked NLP_PREP transaction");
        }
        locked_ = LockedTransaction{};
    }

    bool snapshotMatchesLocked(
        const sandbox_msgs::RecoverySnapshot& snapshot) const {
        if (!locked_.active || locked_.recovery_id != snapshot.recovery_id) return false;
        for (const NlpVehicleInput& locked_vehicle : locked_.geometry_vehicles) {
            const auto* vehicle = findVehicle(snapshot, locked_vehicle.id);
            if (vehicle == nullptr || vehicle->path_gen != locked_vehicle.path_gen) {
                return false;
            }
        }
        return true;
    }

    bool optimizedTrajectoryComplete(const NlpOptimizationInput& input,
                                     const NlpSolveResult& result,
                                     std::string& reason) const {
        if (!result.solver_success || !result.validation_passed) {
            reason = result.solver_success ?
                "independent safety validation did not pass" :
                "IPOPT did not report success";
            return false;
        }
        if (result.node_count < 2 || result.vehicles.empty() ||
            result.vehicles.size() != input.vehicles.size() ||
            !std::isfinite(result.total_time) || result.total_time <= 0.0) {
            reason = "optimized trajectory dimensions or duration are incomplete";
            return false;
        }
        std::set<int> received;
        const auto& reference_nodes = result.vehicles.front().nodes;
        for (const auto& solved : result.vehicles) {
            const auto found = std::find_if(
                input.vehicles.begin(), input.vehicles.end(),
                [&](const NlpVehicleInput& vehicle) { return vehicle.id == solved.id; });
            if (found == input.vehicles.end() || !received.insert(solved.id).second ||
                solved.nodes.size() != result.node_count) {
                reason = "optimized trajectory participant set or node count is incomplete";
                return false;
            }
            for (size_t index = 0; index < solved.nodes.size(); ++index) {
                const auto& node = solved.nodes[index];
                if (node.index != index || !std::isfinite(node.time) ||
                    !std::isfinite(node.rear_axle_pose.x) ||
                    !std::isfinite(node.rear_axle_pose.y) ||
                    !std::isfinite(node.rear_axle_pose.yaw) ||
                    !std::isfinite(node.signed_speed) ||
                    !std::isfinite(node.front_steer) ||
                    !std::isfinite(node.acceleration) ||
                    !std::isfinite(node.steer_rate) ||
                    (index == 0 && std::abs(node.time) > 1e-9) ||
                    (index > 0 && node.time <= solved.nodes[index - 1].time) ||
                    std::abs(node.time - reference_nodes[index].time) > 1e-9) {
                    reason = "optimized trajectory contains invalid values or time ordering";
                    return false;
                }
            }
        }
        reason = "ok";
        return true;
    }

    void submitLockedTrajectory() {
        if (!execute_after_solve_ || mode_ != OperatingMode::AUTO ||
            locked_.submitted || locked_.recovery_id == 0 ||
            !locked_.solver_result.execution_publish_eligible) {
            return;
        }
        sandbox_msgs::NlpRecoveryTrajectory message;
        message.header.stamp = ros::Time::now();
        message.header.frame_id = locked_.frame_id;
        message.recovery_id = locked_.recovery_id;
        message.solver_success = locked_.solver_result.solver_success;
        message.validation_passed = locked_.solver_result.validation_passed;
        for (size_t i = 0; i < locked_.solver_result.vehicles.size(); ++i) {
            const auto& solved = locked_.solver_result.vehicles[i];
            const auto found = std::find_if(
                locked_.build.input.vehicles.begin(), locked_.build.input.vehicles.end(),
                [&](const NlpVehicleInput& vehicle) { return vehicle.id == solved.id; });
            if (found == locked_.build.input.vehicles.end()) return;
            sandbox_msgs::NlpRecoveryVehicleTrajectory vehicle;
            vehicle.id = solved.id;
            vehicle.path_gen = found->path_gen;
            vehicle.initial_state_corrected = found->initial_state_corrected;
            vehicle.initial_path_s = found->path_s;
            vehicle.terminal_path_s = found->terminal.path_s;
            vehicle.points.reserve(solved.nodes.size());
            for (const auto& node : solved.nodes) {
                sandbox_msgs::NlpRecoveryPoint point;
                point.time = node.time;
                point.x = node.rear_axle_pose.x;
                point.y = node.rear_axle_pose.y;
                point.yaw = node.rear_axle_pose.yaw;
                point.velocity = node.signed_speed;
                point.acceleration = node.acceleration;
                point.front_steer = node.front_steer;
                point.steer_rate = node.steer_rate;
                vehicle.points.push_back(point);
            }
            message.vehicles.push_back(std::move(vehicle));
        }
        trajectory_pub_.publish(message);
        locked_.submitted = true;
        locked_.solver_result.execution_published = true;
        std::string error;
        if (!locked_.case_directory.empty() &&
            !saveNlpSolveResult(locked_.solver_result, locked_.case_directory, error))
            ROS_WARN("[nlp_recovery] publication record failed: %s", error.c_str());
        ROS_WARN("[nlp_recovery][auto] submitted recovery_id=%llu vehicles=%zu",
                 static_cast<unsigned long long>(locked_.recovery_id),
                 message.vehicles.size());
    }

    void writeDebugInput(const OptimizationInputBuildResult& build) {
        std::string error;
        if (!writeOptimizationInputDebugFile(build, debug_output_file_, error)) {
            ROS_ERROR_THROTTLE(2.0, "[nlp_recovery] input dump failed: %s",
                               error.c_str());
        }
    }

    void addBridgeEscapeAnalysis(visualization_msgs::MarkerArray& markers,
                                 const BridgeEscapeEvaluation& escape,
                                 int id_offset) const {
        if (!escape.intersects_bridge) return;
        std::ostringstream start_text;
        start_text << std::fixed << std::setprecision(3)
                   << "V" << escape.vehicle_id << " S0 s0=" << escape.frozen_path_s
                   << " pose=(" << escape.frozen_pose.x << ","
                   << escape.frozen_pose.y << "," << escape.frozen_pose.yaw << ")";
        addArrow(markers, "bridge_escape_s0_arrow", id_offset,
                 escape.frozen_pose, color(1.0f, 0.55f, 0.0f, 1.0f));
        addBody(markers, "bridge_escape_s0_body", id_offset,
                escape.frozen_pose, color(1.0f, 0.55f, 0.0f, 0.35f));
        addText(markers, "bridge_escape_s0_text", id_offset,
                escape.frozen_pose.x, escape.frozen_pose.y, 0.32,
                start_text.str(), color(1.0f, 0.55f, 0.0f, 1.0f), 0.055);

        if (escape.escape_valid) {
            addBody(markers, "bridge_escape_virtual_target_body", id_offset,
                    escape.escape_pose, color(0.0f, 0.80f, 1.0f, 0.42f));
            addArrow(markers, "bridge_escape_virtual_target_arrow", id_offset,
                     escape.escape_pose, color(0.0f, 0.80f, 1.0f, 1.0f));
            std::ostringstream target_text;
            target_text << std::fixed << std::setprecision(3) << "V"
                        << escape.vehicle_id << " virtual escape d="
                        << escape.escape_distance;
            addText(markers, "bridge_escape_virtual_target_text", id_offset,
                    escape.escape_pose.x, escape.escape_pose.y, 0.34,
                    target_text.str(), color(0.0f, 0.80f, 1.0f, 1.0f), 0.055);
            auto segment = baseMarker("bridge_escape_segment", id_offset,
                                      visualization_msgs::Marker::LINE_STRIP);
            segment.scale.x = 0.025;
            segment.color = color(0.0f, 0.75f, 1.0f, 1.0f);
            for (const PathPoint& point_on_path : escape.escape_segment) {
                segment.points.push_back(point(point_on_path.pose.x,
                                               point_on_path.pose.y, 0.15));
            }
            markers.markers.push_back(segment);
        }

        if (escape.sweep_failure_valid) {
            addSolidPoint(markers, "bridge_escape_failure_point", id_offset,
                          escape.sweep_failure_pose,
                          color(1.0f, 0.0f, 0.0f, 1.0f));
            std::ostringstream failure_text;
            failure_text << std::fixed << std::setprecision(3)
                         << "V" << escape.vehicle_id << " sweep FAIL d="
                         << escape.sweep_failure_distance << " pose=("
                         << escape.sweep_failure_pose.x << ","
                         << escape.sweep_failure_pose.y << ","
                         << escape.sweep_failure_pose.yaw << ") at_S0="
                         << (escape.sweep_failure_at_start ? "yes" : "no")
                         << " " << escape.sweep_failure_reason;
            addText(markers, "bridge_escape_failure_text", id_offset,
                    escape.sweep_failure_pose.x, escape.sweep_failure_pose.y, 0.38,
                    failure_text.str(), color(1.0f, 0.0f, 0.0f, 1.0f), 0.052);
        } else if (!escape.escape_valid) {
            addText(markers, "bridge_escape_failure_text", id_offset,
                    escape.frozen_pose.x, escape.frozen_pose.y, 0.38,
                    "V" + std::to_string(escape.vehicle_id) + " no A: " + escape.reason,
                    color(1.0f, 0.0f, 0.0f, 1.0f), 0.052);
        }
    }

    bool trySolveCandidate(CandidateEvaluation candidate) {
        if (!candidate.eligible || candidate.build.input.vehicles.size() != 1) return false;
        NlpVehicleInput& vehicle = candidate.build.input.vehicles.front();
        const std::string target_key = std::to_string(candidate.vehicle_id) + "@" +
            std::to_string(vehicle.path_gen) + "@" +
            std::to_string(static_cast<long long>(
                std::llround(vehicle.terminal.path_s * 1000.0)));
        if (!attempted_recovery_targets_.insert(target_key).second) {
            ROS_WARN("[nlp_recovery][candidate] skip repeated target %s",
                     target_key.c_str());
            return false;
        }
        const HybridAstarResult hybrid = hybrid_planner_->plan(
            vehicle, candidate.build.input.static_vehicles);
        if (!hybrid.success) {
            ROS_WARN("[nlp_recovery][candidate] V%d Hybrid A* failed: %s",
                     candidate.vehicle_id, hybrid.reason.c_str());
            locked_.build = candidate.build;
            locked_.result_saved = false;
            saveFailureResult(locked_.build, "initial_guess", hybrid.reason);
            locked_.build = OptimizationInputBuildResult{};
            return false;
        }
        vehicle.reference_path = hybrid.path;
        locked_.build = std::move(candidate.build);
        locked_.result_saved = false;
        const PreparedGuess prepared = prepareInitialGuess(locked_.build, false);
        locked_.original_initial_guess = prepared.original;
        locked_.actual_initial_guess = prepared.actual;
        const CaseSaveResult saved = createResultArtifacts(
            locked_.build, prepared.original, prepared.actual, "initial_guess",
            prepared.actual.reason);
        if (saved.success) locked_.case_directory = saved.case_directory;
        writeDebugInput(locked_.build);
        if (!locked_.actual_initial_guess.generated) {
            ROS_WARN("[nlp_recovery][candidate] V%d initial guess failed: %s",
                     candidate.vehicle_id,
                     locked_.actual_initial_guess.reason.c_str());
            std::string error;
            case_manager_->writeRunStatus(locked_.result_directory, "initial_guess", true,
                                          false, locked_.actual_initial_guess.reason, error);
            locked_.build = OptimizationInputBuildResult{};
            locked_.actual_initial_guess = NlpInitialGuess{};
            locked_.original_initial_guess = NlpInitialGuess{};
            return false;
        }
        locked_.solver_result = solveAndSave(
            locked_.build, locked_.actual_initial_guess, saved);
        if (!locked_.solver_result.execution_publish_eligible) {
            ROS_WARN("[nlp_recovery][candidate] V%d NLP failed: %s",
                     candidate.vehicle_id, locked_.solver_result.reason.c_str());
            locked_.build = OptimizationInputBuildResult{};
            locked_.actual_initial_guess = NlpInitialGuess{};
            locked_.original_initial_guess = NlpInitialGuess{};
            locked_.solver_result = NlpSolveResult{};
            return false;
        }
        submitLockedTrajectory();
        return true;
    }

    bool trySolveCooperative(const sandbox_msgs::RecoverySnapshot& snapshot,
                             const std::vector<int>& cycle_ids) {
        if (cycle_ids.size() != 3) return false;
        for (int id : cycle_ids) {
            const auto* vehicle = findVehicle(snapshot, id);
            if (vehicle == nullptr || !vehicle->pose_valid || !vehicle->pose_fresh ||
                std::abs(vehicle->current_speed) > candidate_config_.stopped_speed_tolerance) {
                ROS_WARN_THROTTLE(1.0, "[COOP_NLP] waiting for fresh stopped V%d", id);
                locked_.active = false;
                return false;
            }
        }
        locked_.build = input_builder_->build(snapshot, cycle_ids, "auto_cooperative");
        // Retain the existing STC and first-exit construction. Reduce the
        // inset discount only where it preserves all three frozen starts.
        if (locked_.build.complete && !locked_.build.input.vehicles.empty()) {
            auto padded = config_;
            padded.stc_inset_reduction = std::min(0.015, config_.stc_inset_reduction);
            CorridorBuilder strict(map_param_, map_->shelf_blocks(), padded);
            OptimizationInputBuilder builder(strict, locked_.build.input.vehicles.front().parameters);
            auto safe = builder.build(snapshot, cycle_ids, "auto_cooperative");
            if (safe.complete && safe.input.valid &&
                std::none_of(safe.input.vehicles.begin(), safe.input.vehicles.end(),
                             [](const auto& v) { return v.initial_state_corrected; }))
                locked_.build = std::move(safe);
        }
        locked_.geometry_vehicles = locked_.build.input.vehicles;
        writeDebugInput(locked_.build);
        if (!locked_.build.complete || !locked_.build.input.valid ||
            locked_.build.input.vehicles.size() != 3) {
            ROS_ERROR("[COOP_NLP] input infeasible: %s", locked_.build.reason.c_str());
            locked_.result_saved = false;
            saveFailureResult(locked_.build, "optimization_input", locked_.build.reason);
            return false;
        }
        for (const NlpVehicleInput& vehicle : locked_.build.input.vehicles) {
            ROS_INFO("[COOP_NLP] V%d start=(%.3f,%.3f,%.3f) terminal=(%.3f,%.3f,%.3f) "
                     "safe_stc=[%.3f,%.3f]x[%.3f,%.3f] path_gen=%d",
                     vehicle.id, vehicle.frozen_initial_state.rear_axle_pose.x,
                     vehicle.frozen_initial_state.rear_axle_pose.y,
                     vehicle.frozen_initial_state.rear_axle_pose.yaw,
                     vehicle.terminal.pose.x, vehicle.terminal.pose.y,
                     vehicle.terminal.pose.yaw, vehicle.safe_stc.min_x,
                     vehicle.safe_stc.max_x, vehicle.safe_stc.min_y,
                     vehicle.safe_stc.max_y, vehicle.path_gen);
        }
        auto grid = initial_guess_config_;
        grid.node_count = std::max<size_t>(41, grid.node_count);
        locked_.actual_initial_guess =
            CooperativeInitialGuessGenerator(grid).generate(locked_.build.input);
        locked_.original_initial_guess = locked_.actual_initial_guess;
        locked_.result_saved = false;
        const CaseSaveResult saved = createResultArtifacts(
            locked_.build, locked_.original_initial_guess,
            locked_.actual_initial_guess, "initial_guess",
            locked_.actual_initial_guess.reason);
        if (saved.success) locked_.case_directory = saved.case_directory;
        if (!locked_.actual_initial_guess.generated) {
            ROS_ERROR("[COOP_NLP] stationary initial guess failed: %s",
                      locked_.actual_initial_guess.reason.c_str());
            std::string error;
            case_manager_->writeRunStatus(locked_.result_directory, "initial_guess", true,
                                          false, locked_.actual_initial_guess.reason, error);
            return false;
        }
        ROS_INFO("[COOP_NLP] stationary initial guess N=%zu T_init=%.3f",
                 locked_.actual_initial_guess.node_count,
                 locked_.actual_initial_guess.total_time);
        locked_.solver_result = solveAndSave(locked_.build,
            locked_.actual_initial_guess, saved, true);
        const NlpSolveResult& result = locked_.solver_result;
        ROS_INFO("[COOP_NLP] variables=%zu constraints=%zu status=%s iterations=%d "
                 "wall=%.3f max_violation=%.3g validation=%s min_pair_margin=%.4f "
                 "pair=V%d-V%d time=%.3f",
                 result.statistics.variable_count, result.statistics.constraint_count,
                 result.statistics.return_status.c_str(), result.statistics.iterations,
                 result.statistics.wall_time, result.statistics.max_constraint_violation,
                 result.validation_passed ? "passed" : "failed",
                 result.validation.minimum_participant_obb_separation_margin,
                 result.validation.minimum_participant_vehicle_a_id,
                 result.validation.minimum_participant_vehicle_b_id,
                 result.validation.minimum_participant_separation_time);
        if (!result.solver_success || !result.validation_passed) {
            ROS_ERROR("[COOP_NLP] solve rejected: %s", result.reason.c_str());
            return false;
        }
        if (!result.execution_publish_eligible) {
            ROS_ERROR("[COOP_NLP] connector rejected: %s", result.reason.c_str());
            return false;
        }
        submitLockedTrajectory();
        return true;
    }

    void requestBridgeEscape(const BridgeEscapeEvaluation& escape) {
        sandbox_msgs::BridgeEscapeCommand command;
        command.header.stamp = ros::Time::now();
        command.header.frame_id = locked_.frame_id;
        command.recovery_id = locked_.recovery_id;
        command.vehicle_id = escape.vehicle_id;
        command.path_gen = escape.path_gen;
        command.target_pose.x = escape.escape_pose.x;
        command.target_pose.y = escape.escape_pose.y;
        command.target_pose.theta = escape.escape_pose.yaw;
        command.motion_direction = escape.motion_direction;
        command.travel_distance = escape.escape_distance;
        bridge_escape_pub_.publish(command);
        locked_.bridge_escape_pending = true;
        locked_.bridge_vehicle_id = escape.vehicle_id;
        locked_.bridge_path_gen = escape.path_gen;
        ROS_WARN("[nlp_recovery][bridge_escape] requested V%d d=%.3f dir=%d",
                 escape.vehicle_id, escape.escape_distance, escape.motion_direction);
    }

    bool trySolveOfflineBridgeEscape(
        const sandbox_msgs::RecoverySnapshot& snapshot,
        const std::vector<int>& cycle_ids,
        const BridgeEscapeEvaluation& escape) {
        if (offline_case_number_ <= 0 || execute_after_solve_) {
            ROS_ERROR("[NLP_OFFLINE] virtual Bridge Escape requires offline mode with execution disabled");
            return false;
        }
        if (!escape.escape_valid || !escape.eligible || escape.escape_distance <= 0.0 ||
            (escape.motion_direction != 1 && escape.motion_direction != -1)) {
            ROS_ERROR("[NLP_OFFLINE] V%d virtual Bridge Escape is not a validated escape",
                      escape.vehicle_id);
            return false;
        }
        sandbox_msgs::RecoverySnapshot virtual_snapshot = snapshot;
        auto vehicle = std::find_if(
            virtual_snapshot.vehicles.begin(), virtual_snapshot.vehicles.end(),
            [&](const auto& state) { return state.id == escape.vehicle_id; });
        if (vehicle == virtual_snapshot.vehicles.end() || !vehicle->pose_valid ||
            !vehicle->pose_fresh || vehicle->path_gen != escape.path_gen ||
            std::abs(vehicle->current_speed) > candidate_config_.stopped_speed_tolerance ||
            vehicle->path.size() < 2 ||
            vehicle->path.size() != vehicle->path_types.size()) {
            ROS_ERROR("[NLP_OFFLINE] V%d cannot construct reliable post-escape state: "
                      "frozen identity, stop state, or path is invalid", escape.vehicle_id);
            return false;
        }

        vehicle->pose.x = escape.escape_pose.x;
        vehicle->pose.y = escape.escape_pose.y;
        vehicle->pose.theta = escape.escape_pose.yaw;
        vehicle->pose_stamp = ros::Time::now();
        vehicle->pose_valid = true;
        vehicle->pose_fresh = true;
        vehicle->current_speed = 0.0;
        vehicle->blocker_reason = "bridge_escape_arrived";
        virtual_snapshot.header.stamp = vehicle->pose_stamp;
        virtual_snapshot.bridge_escape_status =
            sandbox_msgs::RecoverySnapshot::BRIDGE_ESCAPE_SUCCEEDED;
        virtual_snapshot.bridge_escape_vehicle_id = escape.vehicle_id;
        virtual_snapshot.bridge_escape_path_gen = escape.path_gen;
        virtual_snapshot.bridge_escape_target_pose = vehicle->pose;
        virtual_snapshot.bridge_escape_reason = "offline virtual arrival and stop";

        const CandidateSelectionResult selection = candidate_selector_->evaluate(
            virtual_snapshot, cycle_ids, escape.vehicle_id);
        const auto candidate = std::find_if(
            selection.ranked.begin(), selection.ranked.end(),
            [&](const CandidateEvaluation& value) {
                return value.vehicle_id == escape.vehicle_id;
            });
        if (!selection.complete_snapshot || candidate == selection.ranked.end() ||
            !candidate->eligible || candidate->build.input.vehicles.size() != 1) {
            const std::string reason = candidate == selection.ranked.end() ?
                selection.reason : candidate->reason;
            ROS_ERROR("[NLP_OFFLINE] V%d post-escape candidate rejected: %s",
                      escape.vehicle_id, reason.c_str());
            return false;
        }

        locked_.virtual_bridge_escape = true;
        locked_.bridge_vehicle_id = escape.vehicle_id;
        locked_.bridge_path_gen = escape.path_gen;
        locked_.bridge_frozen_pose.x = escape.frozen_pose.x;
        locked_.bridge_frozen_pose.y = escape.frozen_pose.y;
        locked_.bridge_frozen_pose.theta = escape.frozen_pose.yaw;
        locked_.bridge_target_pose = vehicle->pose;
        locked_.bridge_escape_distance = escape.escape_distance;
        locked_.bridge_motion_direction = escape.motion_direction;
        locked_.geometry_vehicles.clear();
        locked_.geometry_vehicles.push_back(candidate->build.input.vehicles.front());
        ROS_WARN("[NLP_OFFLINE] V%d virtual Bridge Escape validated: d=%.3f dir=%d; "
                 "post-escape candidate accepted, entering initial guess and IPOPT",
                 escape.vehicle_id, escape.escape_distance, escape.motion_direction);
        return trySolveCandidate(*candidate);
    }

    void updateBridgeEscape(const sandbox_msgs::RecoverySnapshot& snapshot,
                            const std::vector<int>& cycle_ids) {
        if (!locked_.bridge_escape_pending ||
            snapshot.bridge_escape_vehicle_id != locked_.bridge_vehicle_id ||
            snapshot.bridge_escape_path_gen != locked_.bridge_path_gen) return;
        if (snapshot.bridge_escape_status ==
            sandbox_msgs::RecoverySnapshot::BRIDGE_ESCAPE_FAILED) {
            locked_.bridge_escape_pending = false;
            ROS_ERROR("[nlp_recovery][bridge_escape] V%d failed: %s",
                      locked_.bridge_vehicle_id,
                      snapshot.bridge_escape_reason.c_str());
            return;
        }
        if (snapshot.bridge_escape_status !=
            sandbox_msgs::RecoverySnapshot::BRIDGE_ESCAPE_SUCCEEDED) return;

        locked_.bridge_escape_pending = false;
        const CandidateSelectionResult selection = candidate_selector_->evaluate(
            snapshot, cycle_ids, locked_.bridge_vehicle_id);
        const auto found = std::find_if(
            selection.ranked.begin(), selection.ranked.end(),
            [&](const CandidateEvaluation& candidate) {
                return candidate.vehicle_id == locked_.bridge_vehicle_id;
            });
        if (found == selection.ranked.end() || !found->eligible) {
            ROS_ERROR("[nlp_recovery][bridge_escape] V%d post-move geometry failed: %s",
                      locked_.bridge_vehicle_id,
                      found == selection.ranked.end() ? selection.reason.c_str() :
                                                       found->reason.c_str());
            return;
        }
        locked_.geometry_vehicles.clear();
        locked_.geometry_vehicles.push_back(found->build.input.vehicles.front());
        if (!trySolveCandidate(*found)) {
            ROS_ERROR("[nlp_recovery][bridge_escape] V%d post-move NLP attempts exhausted",
                      locked_.bridge_vehicle_id);
        }
    }

    std::string inputIdentity(const OptimizationInputBuildResult& build) const {
        std::ostringstream key;
        key << build.input.source_mode;
        for (const NlpVehicleInput& vehicle : build.input.vehicles) {
            key << ':' << vehicle.id << '@' << vehicle.path_gen;
        }
        return key.str();
    }

    void logInitialGuess(const NlpInitialGuess& guess) const {
        if (!guess.generated) {
            ROS_WARN("[nlp_recovery][initial_guess] not solver-ready: %s",
                     guess.reason.c_str());
        }
        ROS_INFO("[nlp_recovery][initial_guess] vehicles=%zu N=%zu "
                 "T_init=%.3f dt=%.3f "
                 "status=%s max_pos_res=%.6f max_yaw_res=%.6f bounds=%zu "
                 "static_obb_collisions=%zu min_static_obb_margin=%.6f",
                 guess.vehicles.size(), guess.node_count, guess.total_time, guess.average_dt,
                 guess.constraints_satisfied ? "valid" : "constraint_violation",
                 guess.diagnostics.max_kinematic_position_residual,
                 guess.diagnostics.max_kinematic_heading_residual,
                 guess.diagnostics.bound_violation_nodes,
                 guess.diagnostics.static_obb_collision_nodes,
                 guess.diagnostics.minimum_static_obb_separation_margin);
        for (const VehicleInitialGuess& vehicle : guess.vehicles) {
            const auto& d = vehicle.diagnostics;
            ROS_INFO("[nlp_recovery][initial_guess] V%d length=%.3f estimate=%.3f "
                     "cusps=%zu initial_error=(%.3g m,%.3g rad,%.3g m/s) "
                     "end=(%.3g m,%.3g rad) aabb=%s shifted=%zu max_shift=%.3f "
                     "max_res=(%.6f m,%.6f rad)",
                     vehicle.id, d.reference_length, d.estimated_travel_time,
                     d.direction_changes, d.start_position_error, d.start_heading_error,
                     d.start_speed_magnitude_error, d.terminal_position_error,
                     d.terminal_heading_error,
                     vehicle.one_to_one_aabbs_valid ? "ok" : "failed",
                     d.shifted_seed_nodes, d.max_seed_offset,
                     d.max_kinematic_position_residual,
                     d.max_kinematic_heading_residual);
        }
        std::set<std::string> collision_pairs;
        for (const InitialCollision& collision : guess.diagnostics.collisions) {
            collision_pairs.insert("V" + std::to_string(collision.vehicle_a_id) +
                (collision.vehicle_b_is_static ? "-staticV" : "-V") +
                std::to_string(collision.vehicle_b_id));
        }
        if (!collision_pairs.empty()) {
            std::ostringstream pairs;
            for (const std::string& pair : collision_pairs) {
                if (pairs.tellp() > 0) pairs << ',';
                pairs << pair;
            }
            ROS_WARN("[nlp_recovery][initial_guess] colliding_pairs=%s",
                     pairs.str().c_str());
        }
    }

    void logSolveResult(const NlpSolveResult& result,
                        const std::string& case_id) const {
        ROS_INFO("[nlp_recovery][solver] case=%s vehicles=%zu N=%zu T=%.3f "
                 "status=%s solver_success=%d iterations=%d wall=%.3f objective=%.6f "
                 "max_violation=%.3g validation=%s publish_eligible=%d reason=%s",
                 case_id.c_str(), result.vehicles.size(), result.node_count,
                 result.total_time, result.statistics.return_status.c_str(),
                 result.solver_success, result.statistics.iterations,
                 result.statistics.wall_time,
                 result.statistics.objective,
                 result.statistics.max_constraint_violation,
                 result.validation_passed ? "passed" : "failed",
                 result.execution_publish_eligible,
                 result.reason.c_str());
        for (const TerminalStateDiagnostics& terminal :
             result.validation.terminal_states) {
            ROS_INFO("[COOP_NLP][terminal] V%d specified=(%.6f,%.6f,%.6f) "
                     "optimized=(%.6f,%.6f,%.6f) position_error=%.6f "
                     "heading_error=%.6f speed_error=%.3g penalty=%.6f",
                     terminal.vehicle_id,
                     terminal.specified_pose.x, terminal.specified_pose.y,
                     terminal.specified_pose.yaw,
                     terminal.optimized_pose.x, terminal.optimized_pose.y,
                     terminal.optimized_pose.yaw,
                     terminal.position_error, terminal.heading_error,
                     terminal.speed_error, terminal.penalty);
        }
        if (!result.validation_passed) {
            ROS_WARN("[nlp_recovery][solver] independent validation: "
                     "start=%.3g terminal=(position %.3g,heading %.3g,speed %.3g) "
                     "dynamics=(%.3g,%.3g,%.3g,%.3g) "
                     "bounds=(v %.3g,steer %.3g,a %.3g,omega %.3g) "
                     "aabb=%.3g/%zu obb_sat=(pair %zu,static %zu) "
                     "map_samples=%zu min_obb_margin=(pair %.3g,static %.3g)",
                     result.validation.max_start_error,
                     result.validation.max_terminal_position_error,
                     result.validation.max_terminal_heading_error,
                     result.validation.max_terminal_speed_error,
                     result.validation.max_kinematic_position_residual,
                     result.validation.max_kinematic_heading_residual,
                     result.validation.max_kinematic_speed_residual,
                     result.validation.max_kinematic_steer_residual,
                     result.validation.max_speed_violation,
                     result.validation.max_steer_violation,
                     result.validation.max_acceleration_violation,
                     result.validation.max_steer_rate_violation,
                     result.validation.max_aabb_violation,
                     result.validation.aabb_violation_samples,
                     result.validation.participant_obb_collision_samples,
                     result.validation.static_obb_collision_samples,
                     result.validation.static_map_violation_samples,
                     result.validation.minimum_participant_obb_separation_margin,
                     result.validation.minimum_static_obb_separation_margin);
            for (const StaticMapViolation& violation :
                 result.validation.static_map_violations) {
                ROS_WARN("[nlp_recovery][validation][static_map] vehicle=%d "
                         "interval=%zu substep=%zu time=%.6f center=(%.6f,%.6f) "
                         "type=%s shelf=%d distance=%.6f",
                         violation.vehicle_id, violation.interval_index,
                         violation.substep_index, violation.sample_time,
                         violation.disc_center.x, violation.disc_center.y,
                         violation.type.c_str(), violation.shelf_index,
                         violation.violation_distance);
            }
        }
    }

    bool appendCooperativeRejoin(NlpOptimizationInput& input, NlpSolveResult& result,
                                 const CaseSaveResult& saved, std::string& reason) {
        auto connection = input;
        for (size_t i = 0; i < connection.vehicles.size(); ++i) {
            auto& v = connection.vehicles[i];
            if (v.terminal.path_gen != v.path_gen ||
                v.terminal.path_s <= v.frozen_path_s + 1e-4 || v.original_path.empty() ||
                v.terminal.path_s > v.original_path.back().s + 1e-6) {
                reason = "no forward rejoin on the frozen path of V" + std::to_string(v.id);
                return false;
            }
            const auto& last = result.vehicles[i].nodes.back();
            if (std::abs(last.signed_speed) > 1e-5) {
                reason = "nonstationary cooperative endpoint";
                return false;
            }
            v.frozen_initial_state.rear_axle_pose = last.rear_axle_pose;
            v.frozen_initial_state.steering_valid = true;
            v.frozen_initial_state.steering_angle = last.front_steer;
            v.initial_state = v.frozen_initial_state;
        }
        // In a narrow STC, returning to distant soft targets may require two
        // trucks to exchange places. Rejoin the longer leg before that crossing.
        for (auto& v : connection.vehicles) {
            const auto& start = v.initial_state.rear_axle_pose;
            for (const auto& other : connection.vehicles) {
                if (v.id == other.id || v.terminal.path_s - v.frozen_path_s <=
                    other.terminal.path_s - other.frozen_path_s) continue;
                const auto& p = other.initial_state.rear_axle_pose;
                const auto& q = other.terminal.pose;
                if ((start.x - p.x) * (v.terminal.pose.x - q.x) +
                    (start.y - p.y) * (v.terminal.pose.y - q.y) >= 0) continue;
                for (const auto& point : v.original_path) {
                    if (point.s < v.frozen_path_s + 0.05 || point.s >= v.terminal.path_s) continue;
                    if ((start.x - p.x) * (point.pose.x - q.x) +
                        (start.y - p.y) * (point.pose.y - q.y) <= 0) continue;
                    v.terminal = {point.pose, point.s, v.path_gen, point.type};
                    break;
                }
            }
        }
        auto grid = initial_guess_config_;
        grid.node_count = std::max<size_t>(41, grid.node_count);
        auto guess = CooperativeInitialGuessGenerator(grid).generate(connection);
        if (!guess.generated) { reason = guess.reason; return false; }
        // A lateral correction can need multiple gear changes at low speed.
        guess.total_time = std::max(7.0, guess.total_time);
        auto connector = cooperative_nlp_solver_->connect(connection, guess);
        const bool valid = optimizedTrajectoryComplete(connection, connector, reason) &&
                           connector.validation.max_terminal_error <= 1e-5;
        connector.task_path_rejoin_eligible = valid;
        if (saved.success) {
            const auto directory = saved.case_directory + "/connector";
            std::error_code ec;
            std::filesystem::create_directories(directory, ec);
            std::string error;
            if (ec || !saveNlpSolveResult(connector, directory, error))
                ROS_WARN("[COOP_NLP] connector log error: %s", error.c_str());
        }
        if (!valid) {
            reason = "connector: " + connector.reason + " / " + reason;
            return false;
        }
        for (size_t i = 0; i < result.vehicles.size(); ++i) {
            input.vehicles[i].terminal = connection.vehicles[i].terminal;
            auto& nodes = result.vehicles[i].nodes;
            const auto& suffix = connector.vehicles[i].nodes;
            nodes.back().acceleration = suffix.front().acceleration;
            nodes.back().steer_rate = suffix.front().steer_rate;
            for (size_t j = 1; j < suffix.size(); ++j) {
                auto point = suffix[j];
                point.index = nodes.size();
                point.time += result.total_time;
                nodes.push_back(point);
            }
        }
        result.node_count += connector.node_count - 1;
        result.total_time += connector.total_time;
        result.average_dt = result.total_time / (result.node_count - 1);
        result.reason = "validated soft-terminal solve and synchronized Euler rejoin";
        return true;
    }

    NlpSolveResult solveAndSave(OptimizationInputBuildResult& build,
                                const NlpInitialGuess& guess,
                                const CaseSaveResult& saved,
                                bool cooperative = false) {
        NlpSolveResult result = cooperative ?
            cooperative_nlp_solver_->solve(build.input, guess) :
            nlp_solver_->solve(build.input, guess);
        std::string completeness_reason;
        const bool trajectory_complete = optimizedTrajectoryComplete(
            build.input, result, completeness_reason);
        result.execution_publish_eligible = trajectory_complete;
        if (cooperative) {
            if (saved.success) {
                const auto directory = saved.case_directory + "/soft_terminal";
                std::error_code ec;
                std::filesystem::create_directories(directory, ec);
                std::string error;
                result.execution_publish_eligible = false;
                if (ec || !saveNlpSolveResult(result, directory, error))
                    ROS_WARN("[COOP_NLP] soft terminal record failed: %s", error.c_str());
            }
            result.task_path_rejoin_eligible = trajectory_complete &&
                appendCooperativeRejoin(build.input, result, saved, completeness_reason);
            if (saved.success && result.task_path_rejoin_eligible) {
                std::string error;
                if (!writeOptimizationInputDebugFile(build, saved.case_directory + "/rejoin_targets.yaml", error))
                    ROS_WARN("[COOP_NLP] rejoin record failed: %s", error.c_str());
            }
            result.execution_publish_eligible = result.task_path_rejoin_eligible;
            if (trajectory_complete && !result.task_path_rejoin_eligible) result.reason = completeness_reason;
        }
        if (!cooperative && result.solver_success &&
            !result.execution_publish_eligible) {
            ROS_ERROR("[nlp_recovery][solver] IPOPT succeeded but trajectory is not "
                      "publishable: %s", completeness_reason.c_str());
        }
        logSolveResult(result, saved.case_id);
        if (!saved.success) {
            ROS_ERROR("[nlp_recovery][solver] case files unavailable; solve result not saved: %s",
                      saved.reason.c_str());
            return result;
        }
        std::string error;
        if (!saveNlpSolveResult(result, saved.case_directory, error)) {
            ROS_ERROR("[nlp_recovery][solver] result save failed: %s",
                      error.c_str());
        } else {
            ROS_INFO("[nlp_recovery][solver] saved optimized_trajectory.csv and "
                     "solver_report.yaml at %s", saved.case_directory.c_str());
        }
        if (locked_.result_directory.success &&
            locked_.result_directory.path == saved.case_directory) {
            const bool success = result.solver_success && result.validation_passed &&
                                 result.execution_publish_eligible;
            case_manager_->writeRunStatus(locked_.result_directory, "solver", true,
                                          success, result.reason, error);
        }
        return result;
    }

    void addOptimizedResult(visualization_msgs::MarkerArray& markers,
                            const NlpSolveResult& result,
                            const std::string& prefix) const {
        if (!result.problem_built && result.reason.empty()) return;
        const std_msgs::ColorRGBA status_color = result.validation_passed ?
            color(0.05f, 0.95f, 0.35f, 0.95f) :
            color(1.0f, 0.1f, 0.1f, 0.95f);
        const std_msgs::ColorRGBA trajectory_color = color(0.72f, 0.20f, 0.95f, 1.0f);
        for (size_t vehicle_index = 0; vehicle_index < result.vehicles.size();
             ++vehicle_index) {
            const auto& vehicle = result.vehicles[vehicle_index];
            auto path = baseMarker(prefix + "_optimized_path", vehicle.id,
                                   visualization_msgs::Marker::LINE_STRIP);
            path.scale.x = 0.012;
            path.color = trajectory_color;
            auto centers = baseMarker(prefix + "_optimized_centers", vehicle.id,
                                      visualization_msgs::Marker::SPHERE_LIST);
            centers.scale.x = 0.025;
            centers.scale.y = 0.025;
            centers.scale.z = 0.025;
            centers.color = trajectory_color;
            const size_t body_stride = std::max<size_t>(
                1, vehicle.nodes.size() / 10);
            for (size_t node_index = 0; node_index < vehicle.nodes.size();
                 ++node_index) {
                const auto& node = vehicle.nodes[node_index];
                path.points.push_back(point(node.rear_axle_pose.x,
                                            node.rear_axle_pose.y, 0.22));
                centers.points.push_back(point(node.disc_center.x,
                                               node.disc_center.y, 0.21));
                if (node_index % body_stride == 0 ||
                    node_index + 1 == vehicle.nodes.size()) {
                    addBody(markers, prefix + "_optimized_body_V" +
                            std::to_string(vehicle.id),
                            static_cast<int>(node_index), node.rear_axle_pose,
                            color(trajectory_color.r, trajectory_color.g,
                                  trajectory_color.b, 0.16f));
                }
            }
            markers.markers.push_back(path);
            markers.markers.push_back(centers);
            if (!vehicle.nodes.empty()) {
                const Pose2d& actual_end = vehicle.nodes.back().rear_axle_pose;
                addSolidPoint(markers, prefix + "_actual_terminal_point",
                              vehicle.id, actual_end,
                              color(1.0f, 0.65f, 0.0f, 1.0f));
                addArrow(markers, prefix + "_actual_terminal_arrow",
                         vehicle.id, actual_end,
                         color(1.0f, 0.65f, 0.0f, 1.0f));
                addText(markers, prefix + "_actual_terminal_text", vehicle.id,
                        actual_end.x, actual_end.y, 0.34,
                        poseText("V" + std::to_string(vehicle.id) +
                                 " optimized end rear", actual_end),
                        color(1.0f, 0.65f, 0.0f, 1.0f), 0.055);
            }
        }
        std::ostringstream status;
        status << "IPOPT " << result.statistics.return_status
               << " T=" << std::fixed << std::setprecision(2)
               << result.total_time << "s iter=" << result.statistics.iterations
               << " validation=" << (result.validation_passed ? "PASS" : "FAIL")
               << " publish=" << (result.execution_publish_eligible ? "YES" : "NO")
               << " rejoin=" << (result.task_path_rejoin_eligible ? "YES" : "NO");
        addText(markers, prefix + "_solver_status", 0,
                map_param_.field_width * 0.5,
                map_param_.field_height - 0.22, 0.32, status.str(),
                status_color, 0.065);
    }

    struct PreparedGuess {
        NlpInitialGuess original;
        NlpInitialGuess actual;
    };

    PreparedGuess prepareInitialGuess(OptimizationInputBuildResult& build,
                                      bool save_case,
                                      CaseSaveResult* case_result = nullptr) {
        if (case_result != nullptr) *case_result = CaseSaveResult{};
        PreparedGuess prepared;
        InitialGuessPreparationResult result = initial_guess_generator_->prepare(build.input);
        prepared.original = std::move(result.original_guess);
        prepared.actual = std::move(result.actual_guess);
        build.reason = build.input.reason;
        if (save_case || build.input.source_mode == "auto") {
            logInitialGuess(prepared.actual);
        }
        if (!save_case) return prepared;
        const CaseSaveResult saved = saveInitialGuessCase(
            build, prepared.original, prepared.actual,
            results_directory_, case_prefix_);
        if (saved.success) {
            if (case_result != nullptr) *case_result = saved;
            ROS_INFO("[nlp_recovery][initial_guess] saved %s at %s "
                     "(pre-offset/actual synchronized grids)",
                     saved.case_id.c_str(), saved.case_directory.c_str());
        } else {
            ROS_ERROR("[nlp_recovery][initial_guess] save failed: %s",
                      saved.reason.c_str());
        }
        return prepared;
    }

    void addAutoMarkers(visualization_msgs::MarkerArray& markers,
                        const sandbox_msgs::RecoverySnapshot& snapshot) {
        if (snapshot.recovery_phase !=
            sandbox_msgs::RecoverySnapshot::PHASE_NLP_PREP) {
            clearLockedTransaction();
            for (const auto& vehicle : snapshot.vehicles) {
                addOrangeVehicle(markers, vehicle);
            }
            return;
        }

        if (locked_.active && !snapshotMatchesLocked(snapshot)) {
            clearLockedTransaction();
        }

        const std::vector<int>& cycle_ids = snapshot.deadlock_cycle_ids.empty() ?
            snapshot.nlp_vehicle_ids : snapshot.deadlock_cycle_ids;
        if (!ensureOnlineCase(snapshot, cycle_ids)) {
            ROS_WARN_THROTTLE(1.0, "[nlp_recovery][case] waiting for complete frozen scene");
            return;
        }
        const unsigned int case_number = online_case_numbers_.at(snapshot.recovery_id);
        if (locked_.active && locked_.bridge_escape_pending) {
            updateBridgeEscape(snapshot, cycle_ids);
        }

        if (!locked_.active && cycle_ids.size() == 3) {
            locked_.active = true;
            locked_.recovery_id = snapshot.recovery_id;
            locked_.frame_id = snapshot.header.frame_id;
            locked_.case_number = case_number;
            std::ostringstream participants;
            for (size_t i = 0; i < cycle_ids.size(); ++i) {
                if (i != 0) participants << ',';
                participants << "V" << cycle_ids[i];
            }
            ROS_INFO("[COOP_NLP] recovery_id=%llu participants=%s",
                     static_cast<unsigned long long>(snapshot.recovery_id),
                     participants.str().c_str());
            trySolveCooperative(snapshot, cycle_ids);
        }

        if (!locked_.active && cycle_ids.size() != 3) {
            const CandidateSelectionResult selection = candidate_selector_->evaluate(
                snapshot, cycle_ids);
            if (!selection.complete_snapshot) {
                ROS_WARN_THROTTLE(1.0,
                    "[nlp_recovery][auto] waiting for a fresh stopped snapshot: %s",
                    selection.reason.c_str());
                return;
            }
            locked_.active = true;
            locked_.recovery_id = snapshot.recovery_id;
            locked_.frame_id = snapshot.header.frame_id;
            locked_.case_number = case_number;
            for (CandidateEvaluation candidate : selection.ranked) {
                if (candidate.build.input.vehicles.size() == 1) {
                    locked_.geometry_vehicles.push_back(
                        candidate.build.input.vehicles.front());
                }
                std::ostringstream attempt;
                attempt << "V" << candidate.vehicle_id << " N="
                        << candidate.positive_gain_count << " G="
                        << candidate.total_positive_gain << " worst="
                        << candidate.worst_gain << " reason=" << candidate.reason;
                locked_.attempts.push_back(attempt.str());
                ROS_INFO("[nlp_recovery][candidate] %s", attempt.str().c_str());
                if (trySolveCandidate(std::move(candidate))) break;
            }
            if (locked_.build.input.vehicles.empty() && !locked_.submitted) {
                const BridgeEscapeSelectionResult bridge =
                    candidate_selector_->evaluateBridgeEscapes(snapshot, cycle_ids);
                const BridgeEscapeEvaluation* selected_escape = nullptr;
                bool bridge_solved = false;
                for (const BridgeEscapeEvaluation& escape : bridge.ranked) {
                    if (escape.intersects_bridge) {
                        locked_.bridge_evaluations.push_back(escape);
                        if (escape.candidate.build.input.vehicles.size() == 1) {
                            locked_.geometry_vehicles.push_back(
                                escape.candidate.build.input.vehicles.front());
                        }
                    }
                    std::ostringstream attempt;
                    attempt << "bridge V" << escape.vehicle_id << " A=";
                    if (escape.escape_valid) attempt << "d=" << escape.escape_distance;
                    else attempt << "invalid";
                    attempt << " reason=" << escape.reason;
                    locked_.attempts.push_back(attempt.str());
                    ROS_INFO("[nlp_recovery][candidate] %s", attempt.str().c_str());
                    if (selected_escape == nullptr && escape.eligible &&
                        (execute_after_solve_ || offline_case_number_ > 0)) {
                        selected_escape = &escape;
                    }
                }
                if (selected_escape != nullptr) {
                    if (offline_case_number_ > 0) {
                        bridge_solved = trySolveOfflineBridgeEscape(
                            snapshot, cycle_ids, *selected_escape);
                    } else if (execute_after_solve_) {
                        requestBridgeEscape(*selected_escape);
                    }
                }
                if (!locked_.bridge_escape_pending && !bridge_solved) {
                    saveFailureResult(OptimizationInputBuildResult{},
                                      "candidate_selection", bridge.reason);
                    ROS_ERROR("[nlp_recovery][auto] regular and bridge candidates exhausted: %s",
                              bridge.reason.c_str());
                }
            }
        }

        if (!locked_.active) {
            for (const auto& vehicle : snapshot.vehicles) {
                addOrangeVehicle(markers, vehicle);
            }
            addText(markers, "auto_status", 0, map_param_.field_width * 0.5,
                    map_param_.field_height - 0.12, 0.3,
                    "NLP_PREP waiting for valid participant snapshots",
                    color(1.0f, 0.1f, 0.1f, 1.0f), 0.065);
            ROS_WARN_THROTTLE(2.0, "[nlp_recovery][auto] NLP_PREP participant "
                                   "list is empty or has invalid pose/path");
            return;
        }

        for (const auto& vehicle : snapshot.vehicles) {
            const auto found = std::find_if(
                locked_.geometry_vehicles.begin(), locked_.geometry_vehicles.end(),
                [&](const NlpVehicleInput& geometry) { return geometry.id == vehicle.id; });
            if (found == locked_.geometry_vehicles.end()) {
                addOrangeVehicle(markers, vehicle);
            }
        }
        std::ostringstream ids;
        const auto& input = locked_.build.input;
        for (size_t i = 0; i < locked_.geometry_vehicles.size(); ++i) {
            if (i != 0) ids << ",";
            const NlpVehicleInput& vehicle = locked_.geometry_vehicles[i];
            ids << "V" << vehicle.id;
            const bool bridge_geometry = std::any_of(
                locked_.bridge_evaluations.begin(), locked_.bridge_evaluations.end(),
                [&](const BridgeEscapeEvaluation& escape) {
                    return escape.vehicle_id == vehicle.id;
                });
            addVehicleAnalysis(markers, vehicle,
                               "nlp_V" + std::to_string(vehicle.id),
                               1000 + static_cast<int>(i) * 1000,
                               analysisColor(i), !bridge_geometry);
        }
        for (size_t i = 0; i < locked_.bridge_evaluations.size(); ++i) {
            addBridgeEscapeAnalysis(markers, locked_.bridge_evaluations[i],
                                    20000 + static_cast<int>(i) * 100);
        }
        const std::string input_reason = locked_.build.input.vehicles.empty() ?
            "geometry-only" : locked_.build.reason;
        addText(markers, "auto_status", 0, map_param_.field_width * 0.5,
                map_param_.field_height - 0.12, 0.3,
                "NLP_PREP geometry: " + ids.str() + " " + snapshot.reason +
                    " input=" + input_reason,
                color(1.0f, 0.2f, 0.2f, 1.0f), 0.06);
        if (!input.vehicles.empty()) {
            appendRecoveryStageMarkers(markers, map_param_.frame_id,
                map_param_.field_width, map_param_.field_height,
                initial_guess_config_.containment_tolerance, input,
                locked_.original_initial_guess, locked_.actual_initial_guess, "auto");
        }
        addOptimizedResult(markers, locked_.solver_result, "auto");
    }

    void addDebugMarkers(visualization_msgs::MarkerArray& markers,
                         const sandbox_msgs::RecoverySnapshot& snapshot) {
        for (const auto& vehicle : snapshot.vehicles) {
            if (std::find(debug_vehicle_ids_.begin(), debug_vehicle_ids_.end(),
                          vehicle.id) == debug_vehicle_ids_.end()) {
                addOrangeVehicle(markers, vehicle);
            }
        }
        OptimizationInputBuildResult build = input_builder_->build(
            snapshot, debug_vehicle_ids_, "debug");
        const std::string identity = inputIdentity(build);
        const bool save_case = build.complete && build.input.valid &&
                               identity != last_debug_case_identity_;
        CaseSaveResult saved;
        PreparedGuess prepared;
        if (build.complete && build.input.valid) {
            if (build.input.vehicles.size() == 3) {
                prepared.actual = cooperative_initial_guess_generator_->generate(build.input);
                prepared.original = prepared.actual;
                if (save_case) {
                    saved = saveInitialGuessCase(build, prepared.original, prepared.actual,
                        results_directory_, case_prefix_ + "_coop");
                }
            } else {
                prepared = prepareInitialGuess(build, save_case, &saved);
            }
            latest_debug_original_guess_ = prepared.original;
            latest_debug_actual_guess_ = prepared.actual;
        }
        writeDebugInput(build);
        if (save_case) {
            latest_debug_solver_result_ = NlpSolveResult{};
            if (latest_debug_actual_guess_.generated) {
                latest_debug_solver_result_ = solveAndSave(
                    build, latest_debug_actual_guess_, saved,
                    build.input.vehicles.size() == 3);
            }
            if (saved.success) last_debug_case_identity_ = identity;
        }
        for (size_t i = 0; i < build.input.vehicles.size(); ++i) {
            const NlpVehicleInput& vehicle = build.input.vehicles[i];
            addVehicleAnalysis(markers, vehicle,
                               "debug_V" + std::to_string(vehicle.id),
                               1000 + static_cast<int>(i) * 1000,
                               analysisColor(i));
        }
        if (!build.complete) {
            addText(markers, "status", 0, map_param_.field_width * 0.5,
                    map_param_.field_height - 0.12, 0.3, build.reason,
                    color(1.0f, 0.1f, 0.1f, 1.0f), 0.07);
            ROS_WARN_THROTTLE(2.0, "[nlp_recovery] %s", build.reason.c_str());
        }
        if (!latest_debug_original_guess_.vehicles.empty()) {
            appendRecoveryStageMarkers(markers, map_param_.frame_id,
                map_param_.field_width, map_param_.field_height,
                initial_guess_config_.containment_tolerance, build.input,
                latest_debug_original_guess_, latest_debug_actual_guess_, "debug");
        }
        addOptimizedResult(markers, latest_debug_solver_result_, "debug");
    }

    void snapshotCallback(const sandbox_msgs::RecoverySnapshot::ConstPtr& snapshot) {
        visualization_msgs::MarkerArray markers;
        auto clear = baseMarker("clear", 0, visualization_msgs::Marker::CUBE);
        clear.action = visualization_msgs::Marker::DELETEALL;
        markers.markers.push_back(clear);
        addMap(markers);

        if (mode_ == OperatingMode::AUTO) addAutoMarkers(markers, *snapshot);
        else addDebugMarkers(markers, *snapshot);
        marker_pub_.publish(markers);
    }

    struct LockedTransaction {
        bool active = false;
        bool submitted = false;
        uint64_t recovery_id = 0;
        std::string frame_id;
        std::string case_directory;
        unsigned int case_number = 0;
        ResultDirectory result_directory;
        bool result_saved = false;
        OptimizationInputBuildResult build;
        NlpInitialGuess original_initial_guess;
        NlpInitialGuess actual_initial_guess;
        NlpSolveResult solver_result;
        std::vector<std::string> attempts;
        std::vector<NlpVehicleInput> geometry_vehicles;
        std::vector<BridgeEscapeEvaluation> bridge_evaluations;
        bool bridge_escape_pending = false;
        int bridge_vehicle_id = -1;
        int bridge_path_gen = -1;
        bool virtual_bridge_escape = false;
        geometry_msgs::Pose2D bridge_frozen_pose;
        geometry_msgs::Pose2D bridge_target_pose;
        double bridge_escape_distance = 0.0;
        int bridge_motion_direction = 0;
    };

    ros::NodeHandle private_nh_;
    ros::Publisher marker_pub_;
    ros::Publisher trajectory_pub_;
    ros::Publisher bridge_escape_pub_;
    ros::Subscriber snapshot_sub_;
    MapParam map_param_;
    std::unique_ptr<ForkliftMap> map_;
    CorridorConfig config_;
    std::unique_ptr<CorridorBuilder> builder_;
    std::unique_ptr<OptimizationInputBuilder> input_builder_;
    std::unique_ptr<CandidateSelector> candidate_selector_;
    std::unique_ptr<HybridAstarPlanner> hybrid_planner_;
    std::unique_ptr<InitialGuessGenerator> initial_guess_generator_;
    std::unique_ptr<NlpSolver> nlp_solver_;
    std::unique_ptr<CooperativeInitialGuessGenerator>
        cooperative_initial_guess_generator_;
    std::unique_ptr<CooperativeNlpSolver> cooperative_nlp_solver_;
    InitialGuessConfig initial_guess_config_;
    NlpSolverConfig solver_config_;
    CandidateSelectionConfig candidate_config_;
    HybridAstarConfig hybrid_config_;
    OperatingMode mode_ = OperatingMode::DEBUG;
    std::string mode_name_ = "debug";
    LockedTransaction locked_;
    std::vector<int> debug_vehicle_ids_;
    std::string snapshot_topic_;
    std::string debug_output_file_;
    std::string results_directory_;
    std::string case_directory_;
    std::unique_ptr<CaseManager> case_manager_;
    std::string case_prefix_;
    bool execute_after_solve_ = false;
    std::string last_debug_case_identity_;
    NlpInitialGuess latest_debug_original_guess_;
    NlpInitialGuess latest_debug_actual_guess_;
    NlpSolveResult latest_debug_solver_result_;
    std::set<std::string> attempted_recovery_targets_;
    std::unordered_map<uint64_t, unsigned int> online_case_numbers_;
    int offline_case_number_ = 0;
};

}  // namespace forklift_nlp_recovery

int main(int argc, char** argv) {
    ros::init(argc, argv, "forklift_nlp_recovery");
    forklift_nlp_recovery::RecoveryVisualizerNode node;
    ros::spin();
    return 0;
}
