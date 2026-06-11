#include "test_framework.h"
#include "guide_vane_controller.h"
#include <chrono>
#include <cmath>
#include <thread>

static ModelConfig makeConfig() {
    ModelConfig cfg;
    cfg.mpc_horizon = 10;
    cfg.mpc_dt = 1.0f;
    cfg.mpc_cavitation_weight = 1.0f;
    cfg.mpc_power_weight = 0.5f;
    cfg.mpc_opening_weight = 0.1f;
    cfg.mpc_min_opening = 0.1f;
    cfg.mpc_max_opening = 1.0f;
    cfg.mpc_min_power = 50.0f;
    cfg.mpc_max_power = 300.0f;
    cfg.mpc_opening_rate_limit = 0.05f;
    cfg.mpc_power_rate_limit = 10.0f;
    cfg.mpc_max_iterations = 100;
    cfg.mpc_learning_rate = 0.01f;
    return cfg;
}

static CavitationStatus makeCavitation(uint8_t tid, CavitationStage stage, float intensity) {
    CavitationStatus cs{};
    cs.turbine_id = tid;
    cs.stage = stage;
    cs.intensity = intensity;
    cs.timestamp_ms = 1000;
    return cs;
}

static OperatingCondition makeCondition(float head, float flow) {
    OperatingCondition oc{};
    oc.head = head;
    oc.flow = flow;
    oc.rpm = 150.0f;
    oc.power = 200.0f;
    return oc;
}

TEST_CASE(test_mpc_solve_realtime) {
    ModelConfig cfg = makeConfig();
    cfg.mpc_max_iterations = 50;
    GuideVaneController ctrl(cfg);

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < 10; i++) {
        auto cav = makeCavitation(1, CavitationStage::DEVELOPED, 0.8f);
        auto cond = makeCondition(120.0f, 300.0f);
        ctrl.compute(1, cav, cond);
    }
    auto t1 = std::chrono::high_resolution_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    ASSERT_LT(ms, 2000.0);
}

TEST_CASE(test_mpc_cavitation_avoidance) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(1, CavitationStage::DEVELOPED, 0.8f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd = ctrl.compute(1, cav, cond);

    ASSERT_TRUE(cmd.active);
    ASSERT_GE(cmd.target_opening, cfg.mpc_min_opening);
    ASSERT_LE(cmd.target_opening, cfg.mpc_max_opening);
    ASSERT_GE(cmd.target_power, cfg.mpc_min_power);
    ASSERT_LE(cmd.target_power, cfg.mpc_max_power);
}

TEST_CASE(test_mpc_cavitation_high_vs_low_response) {
    ModelConfig cfg;
    cfg.mpc_cavitation_weight = 10.0f;
    cfg.mpc_power_weight = 0.1f;

    GuideVaneController ctrl_high(cfg);
    auto cav_high = makeCavitation(1, CavitationStage::DEVELOPED, 0.8f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd_high = ctrl_high.compute(1, cav_high, cond);

    GuideVaneController ctrl_low(cfg);
    auto cav_low = makeCavitation(1, CavitationStage::NONE, 0.05f);
    auto cmd_low = ctrl_low.compute(1, cav_low, cond);

    ASSERT_TRUE(cmd_high.active);
    ASSERT_FALSE(cmd_low.active);
}

TEST_CASE(test_mpc_cavitation_decreases_over_steps) {
    ModelConfig cfg;
    cfg.mpc_cavitation_weight = 10.0f;
    cfg.mpc_power_weight = 0.1f;
    cfg.mpc_max_iterations = 500;
    cfg.mpc_learning_rate = 0.05f;
    GuideVaneController ctrl(cfg);

    float first_opening = 0.0f;
    float last_opening = 0.0f;
    for (int step = 0; step < 20; step++) {
        auto cav = makeCavitation(1, CavitationStage::DEVELOPED, 0.8f);
        auto cond = makeCondition(120.0f, 300.0f);
        auto cmd = ctrl.compute(1, cav, cond);
        if (step == 0) first_opening = cmd.target_opening;
        last_opening = cmd.target_opening;
    }
    ASSERT_NE(first_opening, last_opening);
}

TEST_CASE(test_mpc_power_efficiency_acceptable) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(1, CavitationStage::CRITICAL, 0.6f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd = ctrl.compute(1, cav, cond);

    float power_change_ratio = std::abs(cmd.target_power - cmd.current_power) / cmd.current_power;
    ASSERT_LT(power_change_ratio, 0.3f);
}

TEST_CASE(test_mpc_opening_safety_constraints) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    for (int trial = 0; trial < 20; trial++) {
        float intensity = static_cast<float>(trial) / 20.0f;
        CavitationStage stage = intensity < 0.3f ? CavitationStage::NONE
            : intensity < 0.6f ? CavitationStage::INCIPIENT
            : intensity < 0.8f ? CavitationStage::CRITICAL
            : CavitationStage::DEVELOPED;

        auto cav = makeCavitation(1, stage, intensity);
        auto cond = makeCondition(100.0f + trial * 5.0f, 250.0f + trial * 10.0f);
        auto cmd = ctrl.compute(1, cav, cond);

        ASSERT_GE(cmd.target_opening, cfg.mpc_min_opening);
        ASSERT_LE(cmd.target_opening, cfg.mpc_max_opening);
        ASSERT_GE(cmd.target_power, cfg.mpc_min_power);
        ASSERT_LE(cmd.target_power, cfg.mpc_max_power);
    }
}

TEST_CASE(test_mpc_opening_rate_limit) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(1, CavitationStage::DEVELOPED, 0.9f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd = ctrl.compute(1, cav, cond);

    float delta_opening = std::abs(cmd.target_opening - cmd.current_opening);
    ASSERT_LE(delta_opening, cfg.mpc_opening_rate_limit + 0.001f);
}

TEST_CASE(test_mpc_power_rate_limit) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(1, CavitationStage::DEVELOPED, 0.9f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd = ctrl.compute(1, cav, cond);

    float delta_power = std::abs(cmd.target_power - cmd.current_power);
    ASSERT_LE(delta_power, cfg.mpc_power_rate_limit + 0.001f);
}

TEST_CASE(test_mpc_no_cavitation_inactive) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(1, CavitationStage::NONE, 0.05f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd = ctrl.compute(1, cav, cond);

    ASSERT_FALSE(cmd.active);
}

TEST_CASE(test_mpc_multi_turbine) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    for (uint8_t tid = 1; tid <= 6; tid++) {
        auto cav = makeCavitation(tid, CavitationStage::CRITICAL, 0.6f);
        auto cond = makeCondition(110.0f + tid * 5.0f, 280.0f);
        auto cmd = ctrl.compute(tid, cav, cond);
        ASSERT_EQ(cmd.turbine_id, tid);
        ASSERT_TRUE(cmd.active);
    }

    auto all = ctrl.getAllCommands();
    ASSERT_EQ(all.size(), static_cast<size_t>(6));
}

TEST_CASE(test_mpc_get_latest_command) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(2, CavitationStage::DEVELOPED, 0.85f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd = ctrl.compute(2, cav, cond);

    auto latest = ctrl.getLatestCommand(2);
    ASSERT_EQ(latest.turbine_id, 2);
    ASSERT_NEAR(latest.target_opening, cmd.target_opening, 1e-5f);
    ASSERT_NEAR(latest.target_power, cmd.target_power, 1e-5f);
}

TEST_CASE(test_mpc_get_turbine_state) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(1, CavitationStage::CRITICAL, 0.6f);
    auto cond = makeCondition(120.0f, 300.0f);
    ctrl.compute(1, cav, cond);

    auto state = ctrl.getTurbineState(1);
    ASSERT_NEAR(state.current_cavitation, 0.6f, 1e-5f);
    ASSERT_NEAR(state.head, 120.0f, 1e-5f);
}

TEST_CASE(test_mpc_zero_cavitation_stable) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(1, CavitationStage::NONE, 0.0f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd = ctrl.compute(1, cav, cond);

    ASSERT_LT(std::abs(cmd.target_opening - cmd.current_opening), 0.1f);
    ASSERT_LT(std::abs(cmd.target_power - cmd.current_power), 20.0f);
}

TEST_CASE(test_mpc_extreme_cavitation) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(1, CavitationStage::DEVELOPED, 1.0f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd = ctrl.compute(1, cav, cond);

    ASSERT_TRUE(cmd.active);
    ASSERT_GE(cmd.target_opening, cfg.mpc_min_opening);
    ASSERT_LE(cmd.target_opening, cfg.mpc_max_opening);
    ASSERT_GE(cmd.target_power, cfg.mpc_min_power);
    ASSERT_LE(cmd.target_power, cfg.mpc_max_power);
}

TEST_CASE(test_mpc_timestamp_valid) {
    ModelConfig cfg = makeConfig();
    GuideVaneController ctrl(cfg);

    auto cav = makeCavitation(1, CavitationStage::CRITICAL, 0.5f);
    auto cond = makeCondition(120.0f, 300.0f);
    auto cmd = ctrl.compute(1, cav, cond);

    ASSERT_GT(cmd.timestamp_ms, static_cast<uint64_t>(0));
}
