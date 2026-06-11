#include "robot_path_planner.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

RobotPathPlanner::RobotPathPlanner(const ModelConfig& config)
    : config_(config) {}

RobotPathPlanner::BladeSurfacePoint RobotPathPlanner::parametricToPoint(
    float u, float v, float blade_radius, float chord) {
    BladeSurfacePoint pt;
    pt.u = u;
    pt.v = v;
    pt.x = u * chord * std::cos(v * 0.3f);
    pt.y = u * chord * std::sin(v * 0.3f);
    pt.z = v * blade_radius;
    return pt;
}

std::vector<RobotPathPlanner::BladeSurfacePoint> RobotPathPlanner::generateZoneSurface(
    uint8_t zone_id, float radius, float chord) {
    float u_min, u_max;
    if (zone_id == 1) {
        u_min = 0.0f;
        u_max = 0.33f;
    } else if (zone_id == 2) {
        u_min = 0.33f;
        u_max = 0.67f;
    } else {
        u_min = 0.67f;
        u_max = 1.0f;
    }

    std::vector<BladeSurfacePoint> points;
    points.reserve(15);
    for (int i = 0; i < 3; i++) {
        float u = u_min + (u_max - u_min) * static_cast<float>(i) / 2.0f;
        for (int j = 0; j < 5; j++) {
            float v = static_cast<float>(j) / 4.0f;
            points.push_back(parametricToPoint(u, v, radius, chord));
        }
    }
    return points;
}

RobotAction RobotPathPlanner::determineAction(float damage) {
    if (damage < 0.5f) return RobotAction::INSPECT;
    if (damage <= 0.8f) return RobotAction::GRIND;
    return RobotAction::WELD;
}

float RobotPathPlanner::computeActionDuration(RobotAction action, float area_mm2) {
    switch (action) {
        case RobotAction::GRIND:
            return area_mm2 / config_.robot_grind_speed_mm_s + config_.robot_grind_depth_mm * 0.5f;
        case RobotAction::WELD:
            return area_mm2 / config_.robot_weld_speed_mm_s + config_.robot_weld_thickness_mm * 0.8f;
        default:
            return area_mm2 / config_.robot_inspect_speed_mm_s;
    }
}

float RobotPathPlanner::distance(const BladeSurfacePoint& a, const BladeSurfacePoint& b) {
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    float dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::vector<RobotWaypoint> RobotPathPlanner::optimizeWaypointOrder(
    std::vector<RobotWaypoint>& waypoints) {
    if (waypoints.size() <= 1) return waypoints;

    size_t start_idx = 0;
    float min_dist = std::sqrt(waypoints[0].x * waypoints[0].x +
                               waypoints[0].y * waypoints[0].y +
                               waypoints[0].z * waypoints[0].z);
    for (size_t i = 1; i < waypoints.size(); i++) {
        float d = std::sqrt(waypoints[i].x * waypoints[i].x +
                            waypoints[i].y * waypoints[i].y +
                            waypoints[i].z * waypoints[i].z);
        if (d < min_dist) {
            min_dist = d;
            start_idx = i;
        }
    }

    std::vector<RobotWaypoint> result;
    result.reserve(waypoints.size());
    std::vector<bool> visited(waypoints.size(), false);
    size_t current = start_idx;
    visited[current] = true;
    result.push_back(waypoints[current]);

    for (size_t step = 1; step < waypoints.size(); step++) {
        float nearest_dist = std::numeric_limits<float>::max();
        size_t nearest_idx = 0;
        for (size_t i = 0; i < waypoints.size(); i++) {
            if (visited[i]) continue;
            float dx = waypoints[current].x - waypoints[i].x;
            float dy = waypoints[current].y - waypoints[i].y;
            float dz = waypoints[current].z - waypoints[i].z;
            float d = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d < nearest_dist) {
                nearest_dist = d;
                nearest_idx = i;
            }
        }
        visited[nearest_idx] = true;
        result.push_back(waypoints[nearest_idx]);
        current = nearest_idx;
    }

    return result;
}

RobotPathPlan RobotPathPlanner::planPath(uint8_t turbine_id,
                                          const std::vector<BladeDamage>& damages) {
    RobotPathPlan plan;
    plan.turbine_id = turbine_id;
    plan.timestamp_ms = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());

    float radius = config_.robot_blade_radius_mm;
    float chord = config_.robot_blade_chord_mm;
    float area_per_point = (chord / 3.0f) * (radius / 5.0f);

    std::vector<BladeDamage> filtered;
    for (const auto& d : damages) {
        if (d.cumulative_damage >= config_.robot_fatigue_threshold) {
            filtered.push_back(d);
        }
    }

    float max_damage = 0.0f;

    if (filtered.empty()) {
        for (const auto& d : damages) {
            auto surface = generateZoneSurface(d.zone_id, radius, chord);
            for (const auto& pt : surface) {
                RobotWaypoint wp;
                wp.blade_id = d.blade_id;
                wp.zone_id = d.zone_id;
                wp.x = pt.x;
                wp.y = pt.y;
                wp.z = pt.z;
                wp.action = RobotAction::INSPECT;
                wp.duration_s = computeActionDuration(RobotAction::INSPECT, area_per_point);
                wp.depth_mm = 0.0f;
                plan.waypoints.push_back(wp);
            }
            if (d.cumulative_damage > max_damage) max_damage = d.cumulative_damage;
        }
    } else {
        for (const auto& d : filtered) {
            RobotAction action = determineAction(d.cumulative_damage);
            float depth = 0.0f;
            if (action == RobotAction::GRIND) depth = config_.robot_grind_depth_mm;
            else if (action == RobotAction::WELD) depth = config_.robot_weld_thickness_mm;

            auto surface = generateZoneSurface(d.zone_id, radius, chord);
            for (const auto& pt : surface) {
                RobotWaypoint wp;
                wp.blade_id = d.blade_id;
                wp.zone_id = d.zone_id;
                wp.x = pt.x;
                wp.y = pt.y;
                wp.z = pt.z;
                wp.action = action;
                wp.duration_s = computeActionDuration(action, area_per_point);
                wp.depth_mm = depth;
                plan.waypoints.push_back(wp);
            }
            if (d.cumulative_damage > max_damage) max_damage = d.cumulative_damage;
        }
    }

    plan.waypoints = optimizeWaypointOrder(plan.waypoints);

    float total_duration = 0.0f;
    for (const auto& wp : plan.waypoints) {
        total_duration += wp.duration_s;
    }
    plan.estimated_duration_h = total_duration / 3600.0f;
    plan.priority = max_damage;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_plans_[turbine_id] = plan;
        blade_damages_[turbine_id] = filtered.empty()
            ? std::vector<BladeDamage>(damages.begin(), damages.end())
            : filtered;
        drift_states_.erase(turbine_id);
    }

    return plan;
}

std::vector<RobotPathPlan> RobotPathPlanner::getAllPlans() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<RobotPathPlan> plans;
    plans.reserve(latest_plans_.size());
    for (const auto& [id, plan] : latest_plans_) {
        plans.push_back(plan);
    }
    return plans;
}

RobotPathPlan RobotPathPlanner::getLatestPlan(uint8_t turbine_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = latest_plans_.find(turbine_id);
    if (it != latest_plans_.end()) return it->second;
    return RobotPathPlan{};
}

bool RobotPathPlanner::hasCriticalBlade(uint8_t turbine_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = blade_damages_.find(turbine_id);
    if (it == blade_damages_.end()) return false;
    for (const auto& d : it->second) {
        if (d.cumulative_damage > 0.8f) return true;
    }
    return false;
}

float RobotPathPlanner::computeDrift(float current_velocity_ms, float time_s, float thrust_n) {
    constexpr float water_density = 1000.0f;
    constexpr float drag_coeff = 0.5f;
    float drag_force = 0.5f * water_density * current_velocity_ms * current_velocity_ms * drag_coeff;
    float drift = current_velocity_ms * time_s * (1.0f - thrust_n / (thrust_n + drag_force));
    return drift * 1000.0f;
}

RobotWaypoint RobotPathPlanner::computeCorrectedWaypoint(
    const RobotWaypoint& planned, const DriftState& drift, float correction_gain) {
    RobotWaypoint corrected = planned;

    float correction_x = drift.drift_x * correction_gain;
    float correction_y = drift.drift_y * correction_gain;
    float correction_z = drift.drift_z * correction_gain;

    float tolerance = config_.robot_position_tolerance_mm;
    if (std::abs(correction_x) > tolerance) correction_x = tolerance * (correction_x > 0 ? 1.0f : -1.0f);
    if (std::abs(correction_y) > tolerance) correction_y = tolerance * (correction_y > 0 ? 1.0f : -1.0f);
    if (std::abs(correction_z) > tolerance) correction_z = tolerance * (correction_z > 0 ? 1.0f : -1.0f);

    corrected.x = planned.x - correction_x;
    corrected.y = planned.y - correction_y;
    corrected.z = planned.z - correction_z;

    if (drift.cumulative_drift_mm > tolerance) {
        corrected.duration_s += drift.cumulative_drift_mm / config_.robot_inspect_speed_mm_s;
    }

    return corrected;
}

std::vector<RobotWaypoint> RobotPathPlanner::correctTrajectory(
    uint8_t turbine_id, const std::vector<float>& current_position,
    float current_velocity_ms, float time_elapsed_s) {
    float drift_magnitude = computeDrift(current_velocity_ms, time_elapsed_s, config_.robot_thrust_capacity_n);

    std::lock_guard<std::mutex> lock(mutex_);
    auto& drift_state = drift_states_[turbine_id];

    float drift_x = 0.0f, drift_y = 0.0f, drift_z = 0.0f;
    if (current_position.size() >= 3) {
        auto it = latest_plans_.find(turbine_id);
        if (it != latest_plans_.end() && !it->second.waypoints.empty()) {
            const auto& first_wp = it->second.waypoints[0];
            drift_x = first_wp.x - current_position[0];
            drift_y = first_wp.y - current_position[1];
            drift_z = first_wp.z - current_position[2];
        }
    }

    float drift_norm = std::sqrt(drift_x * drift_x + drift_y * drift_y + drift_z * drift_z);
    if (drift_norm > 1e-6f) {
        drift_state.drift_x += (drift_x / drift_norm) * drift_magnitude;
        drift_state.drift_y += (drift_y / drift_norm) * drift_magnitude;
        drift_state.drift_z += (drift_z / drift_norm) * drift_magnitude;
    }
    drift_state.cumulative_drift_mm += drift_magnitude;

    auto it = latest_plans_.find(turbine_id);
    if (it == latest_plans_.end()) return {};

    float correction_gain = config_.robot_drift_correction_gain;
    float tolerance = config_.robot_position_tolerance_mm;

    std::vector<RobotWaypoint> corrected;
    corrected.reserve(it->second.waypoints.size() + it->second.waypoints.size() / 2);

    for (size_t i = 0; i < it->second.waypoints.size(); i++) {
        const auto& wp = it->second.waypoints[i];

        if (drift_state.cumulative_drift_mm > tolerance && wp.action != RobotAction::INSPECT) {
            RobotWaypoint reposition;
            reposition.blade_id = wp.blade_id;
            reposition.zone_id = wp.zone_id;
            reposition.x = wp.x - drift_state.drift_x * correction_gain;
            reposition.y = wp.y - drift_state.drift_y * correction_gain;
            reposition.z = wp.z - drift_state.drift_z * correction_gain;
            reposition.action = RobotAction::INSPECT;
            reposition.duration_s = drift_state.cumulative_drift_mm / config_.robot_inspect_speed_mm_s;
            reposition.depth_mm = 0.0f;
            corrected.push_back(reposition);
        }

        corrected.push_back(computeCorrectedWaypoint(wp, drift_state, correction_gain));
    }

    return corrected;
}
