#include "plant_scheduler.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

PlantScheduler::PlantScheduler(const ModelConfig& config)
    : config_(config) {}

PlantSchedule PlantScheduler::optimize(float total_demand_mw,
                                        const std::vector<TurbineInfo>& turbines) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::system_clock::now();
    uint64_t current_time_ms = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()).count());

    for (const auto& t : turbines) {
        auto it = turbine_info_.find(t.turbine_id);
        if (it != turbine_info_.end()) {
            it->second.is_online = t.is_online;
            it->second.current_power = t.current_power;
            it->second.cavitation_risk = t.cavitation_risk;
            it->second.efficiency = t.efficiency;
            it->second.max_power = t.max_power;
            it->second.min_power = t.min_power;
        } else {
            turbine_info_[t.turbine_id] = t;
        }
    }

    std::vector<TurbineInfo> merged;
    merged.reserve(turbine_info_.size());
    for (const auto& [id, info] : turbine_info_) {
        merged.push_back(info);
    }

    std::vector<int> prev_binary;
    prev_binary.reserve(merged.size());
    for (const auto& m : merged) {
        auto tit = turbine_timings_.find(m.turbine_id);
        if (tit != turbine_timings_.end()) {
            prev_binary.push_back(tit->second.was_running ? 1 : 0);
        } else {
            prev_binary.push_back(m.is_online ? 1 : 0);
        }
    }

    PlantSchedule result = branchAndBound(merged, total_demand_mw, prev_binary, current_time_ms);

    result.timestamp_ms = current_time_ms;
    result.total_demand_mw = total_demand_mw;

    for (const auto& ts : result.turbine_schedules) {
        auto tit = turbine_timings_.find(ts.turbine_id);
        if (tit != turbine_timings_.end()) {
            bool now_running = ts.is_running;
            if (now_running != tit->second.was_running) {
                tit->second.last_switch_time_ms = current_time_ms;
                tit->second.was_running = now_running;
            }
        } else {
            turbine_timings_[ts.turbine_id] = {current_time_ms, ts.is_running};
        }
    }

    latest_schedule_ = result;
    return result;
}

PlantSchedule PlantScheduler::getLatestSchedule() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_schedule_;
}

void PlantScheduler::updateTurbineInfo(uint8_t turbine_id,
                                        float cavitation_risk,
                                        float efficiency) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = turbine_info_.find(turbine_id);
    if (it != turbine_info_.end()) {
        it->second.cavitation_risk = cavitation_risk;
        it->second.efficiency = efficiency;
    }
}

float PlantScheduler::estimateEfficiency(uint8_t, float power,
                                          float base_efficiency) {
    float best_point = config_.mip_max_power_per_turbine * 0.75f;
    float ratio = (power - best_point) / best_point;
    float eff = base_efficiency * (1.0f - 0.3f * ratio * ratio);
    return std::clamp(eff, 0.3f, 1.0f);
}

float PlantScheduler::estimateCavitationRisk(uint8_t, float power,
                                              float base_risk) {
    float risk = base_risk + 0.3f * std::pow(power / config_.mip_max_power_per_turbine, 2.0f);
    return std::clamp(risk, 0.0f, 1.0f);
}

double PlantScheduler::computeObjective(const std::vector<float>& power,
                                         const std::vector<int>& binary,
                                         const std::vector<TurbineInfo>& info,
                                         const std::vector<int>& prev_binary,
                                         uint64_t current_time_ms) {
    double obj = 0.0;
    for (size_t i = 0; i < power.size(); ++i) {
        float risk = estimateCavitationRisk(info[i].turbine_id, power[i],
                                            info[i].cavitation_risk);
        float eff = estimateEfficiency(info[i].turbine_id, power[i],
                                       info[i].efficiency);
        obj += static_cast<double>(config_.mip_cavitation_penalty) * risk * power[i];
        if (binary[i] == 1 && !info[i].is_online) {
            obj += static_cast<double>(config_.mip_startup_cost);
        }
        obj -= static_cast<double>(eff) * power[i] * 0.01;

        if (i < prev_binary.size() && binary[i] != prev_binary[i]) {
            obj += static_cast<double>(config_.mip_switching_penalty);

            auto it = turbine_timings_.find(info[i].turbine_id);
            if (it != turbine_timings_.end() && current_time_ms > 0) {
                double elapsed_s = static_cast<double>(current_time_ms - it->second.last_switch_time_ms) / 1000.0;
                if (elapsed_s < static_cast<double>(config_.mip_min_stable_time_s)) {
                    obj += static_cast<double>(config_.mip_switching_penalty) * 5.0;
                }
            }
        }
    }
    return obj;
}

PlantScheduler::LPNode PlantScheduler::solveLP(const std::vector<TurbineInfo>& info,
                                                 float demand,
                                                 const std::vector<int>& fixed_binary,
                                                 const std::vector<int>& prev_binary,
                                                 uint64_t current_time_ms) {
    LPNode node;
    size_t n = info.size();
    node.power.resize(n, 0.0f);
    node.binary = fixed_binary;
    node.feasible = true;
    node.objective = std::numeric_limits<double>::max();

    float total_min = 0.0f;
    float total_max = 0.0f;

    for (size_t i = 0; i < n; ++i) {
        if (node.binary[i] == 0) {
            node.power[i] = 0.0f;
        } else if (node.binary[i] == 1) {
            node.power[i] = info[i].min_power;
            total_min += info[i].min_power;
            total_max += info[i].max_power;
        } else {
            total_max += info[i].max_power;
        }
    }

    if (demand < total_min - 1e-6f || demand > total_max + 1e-6f) {
        node.feasible = false;
        return node;
    }

    float remaining = demand - total_min;

    std::vector<float> merit(n, 0.0f);
    std::vector<float> capacity_left(n, 0.0f);

    for (size_t i = 0; i < n; ++i) {
        if (node.binary[i] == 0) continue;
        merit[i] = info[i].efficiency / (1.0f + info[i].cavitation_risk);
        if (node.binary[i] == 1) {
            capacity_left[i] = info[i].max_power - info[i].min_power;
        } else {
            capacity_left[i] = info[i].max_power;
        }
    }

    while (remaining > 1e-6f) {
        float total_merit = 0.0f;
        for (size_t i = 0; i < n; ++i) {
            if (capacity_left[i] > 1e-6f) {
                total_merit += merit[i];
            }
        }

        if (total_merit < 1e-9f) {
            bool has_capacity = false;
            for (size_t i = 0; i < n; ++i) {
                if (capacity_left[i] > 1e-6f) {
                    has_capacity = true;
                    break;
                }
            }
            if (!has_capacity) {
                node.feasible = false;
                return node;
            }
            for (size_t i = 0; i < n; ++i) {
                if (capacity_left[i] > 1e-6f) {
                    total_merit += 1.0f;
                    merit[i] = 1.0f;
                }
            }
        }

        bool any_capped = false;
        for (size_t i = 0; i < n; ++i) {
            if (capacity_left[i] <= 1e-6f) continue;
            float share = (merit[i] / total_merit) * remaining;
            if (share > capacity_left[i]) {
                node.power[i] += capacity_left[i];
                remaining -= capacity_left[i];
                capacity_left[i] = 0.0f;
                any_capped = true;
            }
        }

        if (any_capped) continue;

        for (size_t i = 0; i < n; ++i) {
            if (capacity_left[i] <= 1e-6f) continue;
            float share = (merit[i] / total_merit) * remaining;
            node.power[i] += share;
            capacity_left[i] -= share;
        }
        remaining = 0.0f;
    }

    node.objective = computeObjective(node.power, node.binary, info, prev_binary, current_time_ms);
    return node;
}

PlantSchedule PlantScheduler::branchAndBound(const std::vector<TurbineInfo>& info,
                                              float demand,
                                              const std::vector<int>& prev_binary,
                                              uint64_t current_time_ms) {
    size_t n = info.size();

    if (n == 0) {
        PlantSchedule empty{};
        empty.total_demand_mw = demand;
        empty.total_cavitation_risk = 0.0f;
        empty.total_efficiency = 0.0f;
        return empty;
    }

    std::vector<int> initial_binary(n, -1);
    LPNode root = solveLP(info, demand, initial_binary, prev_binary, current_time_ms);

    if (!root.feasible) {
        PlantSchedule empty{};
        empty.total_demand_mw = demand;
        empty.total_cavitation_risk = 0.0f;
        empty.total_efficiency = 0.0f;
        return empty;
    }

    double best_obj = std::numeric_limits<double>::max();
    std::vector<float> best_power(n, 0.0f);
    std::vector<int> best_binary(n, 0);
    bool found_integer = false;

    struct BranchNode {
        std::vector<int> binary;
        double bound;
    };

    std::vector<BranchNode> stack;
    stack.push_back({initial_binary, root.objective});

    int branch_count = 0;

    while (!stack.empty() && branch_count < config_.mip_max_branches) {
        BranchNode current = std::move(stack.back());
        stack.pop_back();

        if (current.bound >= best_obj) {
            continue;
        }

        LPNode lp = solveLP(info, demand, current.binary, prev_binary, current_time_ms);
        branch_count++;

        if (!lp.feasible || lp.objective >= best_obj) {
            continue;
        }

        int branch_idx = -1;
        float min_dist = 1.0f;

        for (size_t i = 0; i < n; ++i) {
            if (lp.binary[i] != -1) continue;

            float implicit_bin;
            if (info[i].min_power > 0.0f) {
                implicit_bin = lp.power[i] / info[i].min_power;
            } else {
                implicit_bin = lp.power[i] > 0.0f ? 1.0f : 0.0f;
            }
            implicit_bin = std::clamp(implicit_bin, 0.0f, 1.0f);

            if (implicit_bin > 1e-6f && implicit_bin < 1.0f - 1e-6f) {
                float dist = std::abs(implicit_bin - 0.5f);
                if (dist < min_dist) {
                    min_dist = dist;
                    branch_idx = static_cast<int>(i);
                }
            }
        }

        if (branch_idx == -1) {
            if (lp.objective < best_obj) {
                best_obj = lp.objective;
                best_power = lp.power;
                for (size_t i = 0; i < n; ++i) {
                    if (lp.binary[i] != -1) {
                        best_binary[i] = lp.binary[i];
                    } else {
                        best_binary[i] = lp.power[i] > 1e-6f ? 1 : 0;
                    }
                }
                found_integer = true;

                double best_bound = std::numeric_limits<double>::max();
                for (const auto& s : stack) {
                    best_bound = std::min(best_bound, s.bound);
                }
                if (best_bound < std::numeric_limits<double>::max() && best_obj > 0.0) {
                    double gap = (best_obj - best_bound) / best_obj;
                    if (gap < static_cast<double>(config_.mip_optimality_gap)) {
                        break;
                    }
                }
            }
            continue;
        }

        std::vector<int> binary_off = current.binary;
        binary_off[branch_idx] = 0;
        stack.push_back({std::move(binary_off), lp.objective});

        std::vector<int> binary_on = current.binary;
        binary_on[branch_idx] = 1;
        stack.push_back({std::move(binary_on), lp.objective});
    }

    PlantSchedule schedule{};
    schedule.total_demand_mw = demand;
    schedule.total_cavitation_risk = 0.0f;
    schedule.total_efficiency = 0.0f;

    if (found_integer) {
        float total_power = 0.0f;
        for (size_t i = 0; i < n; ++i) {
            TurbineSchedule ts;
            ts.turbine_id = info[i].turbine_id;
            ts.assigned_power = best_power[i];
            ts.is_running = best_binary[i] == 1;
            ts.predicted_cavitation_risk = estimateCavitationRisk(
                info[i].turbine_id, best_power[i], info[i].cavitation_risk);
            ts.efficiency = estimateEfficiency(
                info[i].turbine_id, best_power[i], info[i].efficiency);
            schedule.turbine_schedules.push_back(ts);
            total_power += best_power[i];
            schedule.total_cavitation_risk += ts.predicted_cavitation_risk;
            schedule.total_efficiency += ts.efficiency * best_power[i];
        }
        if (total_power > 0.0f) {
            schedule.total_efficiency /= total_power;
        }
    }

    return schedule;
}
