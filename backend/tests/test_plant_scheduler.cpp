#include "test_framework.h"
#include "plant_scheduler.h"
#include <chrono>
#include <cmath>

static ModelConfig makeConfig() {
    ModelConfig cfg;
    cfg.mip_num_turbines = 6;
    cfg.mip_min_power_per_turbine = 50.0f;
    cfg.mip_max_power_per_turbine = 300.0f;
    cfg.mip_startup_cost = 100.0f;
    cfg.mip_cavitation_penalty = 50.0f;
    cfg.mip_max_branches = 1000;
    cfg.mip_optimality_gap = 0.01f;
    return cfg;
}

static std::vector<PlantScheduler::TurbineInfo> makeDefaultTurbines() {
    std::vector<PlantScheduler::TurbineInfo> turbines;
    for (uint8_t i = 1; i <= 6; i++) {
        PlantScheduler::TurbineInfo t;
        t.turbine_id = i;
        t.is_online = true;
        t.current_power = 200.0f;
        t.cavitation_risk = 0.1f + static_cast<float>(i - 1) * 0.05f;
        t.efficiency = 0.92f - static_cast<float>(i - 1) * 0.02f;
        t.max_power = 300.0f;
        t.min_power = 50.0f;
        turbines.push_back(t);
    }
    return turbines;
}

TEST_CASE(test_schedule_basic_optimization) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    auto schedule = scheduler.optimize(1000.0f, turbines);

    ASSERT_GT(schedule.turbine_schedules.size(), static_cast<size_t>(0));
    ASSERT_NEAR(schedule.total_demand_mw, 1000.0f, 1e-5f);
}

TEST_CASE(test_schedule_solve_speed) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();

    auto t0 = std::chrono::high_resolution_clock::now();
    auto schedule = scheduler.optimize(1000.0f, turbines);
    auto t1 = std::chrono::high_resolution_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    ASSERT_LT(ms, 5000.0);
    ASSERT_GT(schedule.turbine_schedules.size(), static_cast<size_t>(0));
}

TEST_CASE(test_schedule_power_completion) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    float demand = 900.0f;
    auto turbines = makeDefaultTurbines();
    auto schedule = scheduler.optimize(demand, turbines);

    float total_assigned = 0.0f;
    for (const auto& ts : schedule.turbine_schedules) {
        total_assigned += ts.assigned_power;
    }
    float completion = total_assigned / demand;
    ASSERT_GT(completion, 0.95f);
}

TEST_CASE(test_schedule_cavitation_reduction) {
    ModelConfig cfg = makeConfig();
    cfg.mip_cavitation_penalty = 200.0f;
    PlantScheduler scheduler(cfg);

    std::vector<PlantScheduler::TurbineInfo> turbines;
    for (uint8_t i = 1; i <= 6; i++) {
        PlantScheduler::TurbineInfo t;
        t.turbine_id = i;
        t.is_online = true;
        t.current_power = 200.0f;
        t.cavitation_risk = (i <= 3) ? 0.1f : 0.8f;
        t.efficiency = 0.9f;
        t.max_power = 300.0f;
        t.min_power = 50.0f;
        turbines.push_back(t);
    }

    auto schedule = scheduler.optimize(900.0f, turbines);

    float low_risk_power = 0.0f;
    float high_risk_power = 0.0f;
    for (const auto& ts : schedule.turbine_schedules) {
        if (ts.turbine_id <= 3) low_risk_power += ts.assigned_power;
        else high_risk_power += ts.assigned_power;
    }

    float total = low_risk_power + high_risk_power;
    if (total > 0.0f) {
        float low_risk_ratio = low_risk_power / total;
        ASSERT_GT(low_risk_ratio, 0.4f);
    }
}

TEST_CASE(test_schedule_efficiency_valid) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    auto schedule = scheduler.optimize(1000.0f, turbines);

    for (const auto& ts : schedule.turbine_schedules) {
        ASSERT_GE(ts.efficiency, 0.3f);
        ASSERT_LE(ts.efficiency, 1.0f);
    }
}

TEST_CASE(test_schedule_cavitation_risk_valid) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    auto schedule = scheduler.optimize(1000.0f, turbines);

    for (const auto& ts : schedule.turbine_schedules) {
        ASSERT_GE(ts.predicted_cavitation_risk, 0.0f);
        ASSERT_LE(ts.predicted_cavitation_risk, 1.0f);
    }
}

TEST_CASE(test_schedule_power_bounds) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    auto schedule = scheduler.optimize(1200.0f, turbines);

    for (const auto& ts : schedule.turbine_schedules) {
        if (ts.is_running) {
            ASSERT_GE(ts.assigned_power, cfg.mip_min_power_per_turbine - 1.0f);
            ASSERT_LE(ts.assigned_power, cfg.mip_max_power_per_turbine + 1.0f);
        }
    }
}

TEST_CASE(test_schedule_infeasible_high_demand) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    float impossible_demand = 6 * 300.0f + 100.0f;
    auto schedule = scheduler.optimize(impossible_demand, turbines);

    ASSERT_EQ(schedule.turbine_schedules.size(), static_cast<size_t>(0));
}

TEST_CASE(test_schedule_infeasible_zero_turbines) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    std::vector<PlantScheduler::TurbineInfo> empty;
    auto schedule = scheduler.optimize(500.0f, empty);

    ASSERT_EQ(schedule.turbine_schedules.size(), static_cast<size_t>(0));
}

TEST_CASE(test_schedule_all_offline) {
    ModelConfig cfg = makeConfig();
    cfg.mip_startup_cost = 10000.0f;
    PlantScheduler scheduler(cfg);

    std::vector<PlantScheduler::TurbineInfo> turbines;
    for (uint8_t i = 1; i <= 6; i++) {
        PlantScheduler::TurbineInfo t;
        t.turbine_id = i;
        t.is_online = false;
        t.current_power = 0.0f;
        t.cavitation_risk = 0.1f;
        t.efficiency = 0.9f;
        t.max_power = 300.0f;
        t.min_power = 50.0f;
        turbines.push_back(t);
    }

    auto schedule = scheduler.optimize(500.0f, turbines);
    for (const auto& ts : schedule.turbine_schedules) {
        if (ts.is_running) {
            ASSERT_GT(ts.assigned_power, 0.0f);
        }
    }
}

TEST_CASE(test_schedule_single_turbine) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    std::vector<PlantScheduler::TurbineInfo> turbines;
    PlantScheduler::TurbineInfo t;
    t.turbine_id = 1;
    t.is_online = true;
    t.current_power = 150.0f;
    t.cavitation_risk = 0.2f;
    t.efficiency = 0.9f;
    t.max_power = 300.0f;
    t.min_power = 50.0f;
    turbines.push_back(t);

    auto schedule = scheduler.optimize(200.0f, turbines);

    ASSERT_EQ(schedule.turbine_schedules.size(), static_cast<size_t>(1));
    ASSERT_NEAR(schedule.turbine_schedules[0].assigned_power, 200.0f, 1.0f);
}

TEST_CASE(test_schedule_low_demand) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    auto schedule = scheduler.optimize(60.0f, turbines);

    if (!schedule.turbine_schedules.empty()) {
        int running = 0;
        for (const auto& ts : schedule.turbine_schedules) {
            if (ts.is_running) running++;
        }
        ASSERT_GE(running, 1);
        ASSERT_LE(running, 2);
    }
}

TEST_CASE(test_schedule_update_turbine_info) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    scheduler.optimize(1000.0f, turbines);

    scheduler.updateTurbineInfo(1, 0.9f, 0.7f);

    auto schedule = scheduler.optimize(1000.0f, {});
    ASSERT_GT(schedule.turbine_schedules.size(), static_cast<size_t>(0));
}

TEST_CASE(test_schedule_get_latest) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    scheduler.optimize(1000.0f, turbines);

    auto latest = scheduler.getLatestSchedule();
    ASSERT_NEAR(latest.total_demand_mw, 1000.0f, 1e-5f);
}

TEST_CASE(test_schedule_total_efficiency_weighted) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    auto schedule = scheduler.optimize(1000.0f, turbines);

    if (schedule.total_efficiency > 0.0f) {
        ASSERT_GE(schedule.total_efficiency, 0.3f);
        ASSERT_LE(schedule.total_efficiency, 1.0f);
    }
}

TEST_CASE(test_schedule_running_turbines_consistent) {
    ModelConfig cfg = makeConfig();
    PlantScheduler scheduler(cfg);

    auto turbines = makeDefaultTurbines();
    auto schedule = scheduler.optimize(1000.0f, turbines);

    for (const auto& ts : schedule.turbine_schedules) {
        if (ts.is_running) {
            ASSERT_GT(ts.assigned_power, 0.0f);
        } else {
            ASSERT_NEAR(ts.assigned_power, 0.0f, 1.0f);
        }
    }
}
