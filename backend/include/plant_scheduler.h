#pragma once
#include "common.h"
#include <vector>
#include <mutex>
#include <unordered_map>

class PlantScheduler {
public:
    explicit PlantScheduler(const ModelConfig& config);

    struct TurbineInfo {
        uint8_t turbine_id;
        bool is_online;
        float current_power;
        float cavitation_risk;
        float efficiency;
        float max_power;
        float min_power;
    };

    PlantSchedule optimize(float total_demand_mw, const std::vector<TurbineInfo>& turbines);
    PlantSchedule getLatestSchedule() const;
    void updateTurbineInfo(uint8_t turbine_id, float cavitation_risk, float efficiency);

private:
    struct LPNode {
        std::vector<float> power;
        std::vector<int> binary;
        double objective;
        bool feasible;
    };

    struct TurbineTiming {
        uint64_t last_switch_time_ms = 0;
        bool was_running = false;
    };

    ModelConfig config_;
    mutable std::mutex mutex_;
    PlantSchedule latest_schedule_;
    std::unordered_map<uint8_t, TurbineInfo> turbine_info_;
    std::unordered_map<uint8_t, TurbineTiming> turbine_timings_;

    double computeObjective(const std::vector<float>& power,
                           const std::vector<int>& binary,
                           const std::vector<TurbineInfo>& info,
                           const std::vector<int>& prev_binary,
                           uint64_t current_time_ms);
    LPNode solveLP(const std::vector<TurbineInfo>& info, float demand,
                   const std::vector<int>& fixed_binary,
                   const std::vector<int>& prev_binary,
                   uint64_t current_time_ms);
    PlantSchedule branchAndBound(const std::vector<TurbineInfo>& info, float demand,
                                 const std::vector<int>& prev_binary,
                                 uint64_t current_time_ms);
    float estimateEfficiency(uint8_t tid, float power, float base_efficiency);
    float estimateCavitationRisk(uint8_t tid, float power, float base_risk);
};
