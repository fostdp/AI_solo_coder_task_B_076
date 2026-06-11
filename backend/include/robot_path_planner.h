#pragma once

#include "common.h"
#include <vector>
#include <mutex>
#include <unordered_map>

class RobotPathPlanner {
public:
    explicit RobotPathPlanner(const ModelConfig& config);

    struct BladeDamage {
        uint8_t blade_id;
        uint8_t zone_id;
        float cumulative_damage;
        float remaining_life_hours;
    };

    RobotPathPlan planPath(uint8_t turbine_id, const std::vector<BladeDamage>& damages);
    std::vector<RobotWaypoint> correctTrajectory(uint8_t turbine_id, const std::vector<float>& current_position, float current_velocity_ms, float time_elapsed_s);
    std::vector<RobotPathPlan> getAllPlans() const;
    RobotPathPlan getLatestPlan(uint8_t turbine_id) const;
    bool hasCriticalBlade(uint8_t turbine_id) const;

private:
    struct DriftState {
        float drift_x = 0;
        float drift_y = 0;
        float drift_z = 0;
        float cumulative_drift_mm = 0;
    };

    struct BladeSurfacePoint {
        float u;
        float v;
        float x, y, z;
    };

    ModelConfig config_;
    mutable std::mutex mutex_;
    std::unordered_map<uint8_t, RobotPathPlan> latest_plans_;
    std::unordered_map<uint8_t, std::vector<BladeDamage>> blade_damages_;
    std::unordered_map<uint8_t, DriftState> drift_states_;

    BladeSurfacePoint parametricToPoint(float u, float v, float blade_radius, float chord);
    std::vector<BladeSurfacePoint> generateZoneSurface(uint8_t zone_id, float radius, float chord);
    RobotAction determineAction(float damage);
    float computeActionDuration(RobotAction action, float area_mm2);
    std::vector<RobotWaypoint> optimizeWaypointOrder(std::vector<RobotWaypoint>& waypoints);
    float distance(const BladeSurfacePoint& a, const BladeSurfacePoint& b);
    float computeDrift(float current_velocity_ms, float time_s, float thrust_n);
    RobotWaypoint computeCorrectedWaypoint(const RobotWaypoint& planned, const DriftState& drift, float correction_gain);
};
