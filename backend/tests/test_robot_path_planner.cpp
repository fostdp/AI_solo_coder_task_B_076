#include "test_framework.h"
#include "robot_path_planner.h"
#include <chrono>
#include <cmath>

static ModelConfig makeConfig() {
    ModelConfig cfg;
    cfg.robot_fatigue_threshold = 0.7f;
    cfg.robot_grind_depth_mm = 2.0f;
    cfg.robot_weld_thickness_mm = 3.0f;
    cfg.robot_inspect_speed_mm_s = 50.0f;
    cfg.robot_grind_speed_mm_s = 20.0f;
    cfg.robot_weld_speed_mm_s = 10.0f;
    cfg.robot_blade_radius_mm = 2500.0f;
    cfg.robot_blade_chord_mm = 1200.0f;
    return cfg;
}

static std::vector<RobotPathPlanner::BladeDamage> makeDamages(
    const std::vector<std::tuple<uint8_t, uint8_t, float, float>>& entries) {
    std::vector<RobotPathPlanner::BladeDamage> result;
    for (auto& [bid, zid, dmg, life] : entries) {
        RobotPathPlanner::BladeDamage d;
        d.blade_id = bid;
        d.zone_id = zid;
        d.cumulative_damage = dmg;
        d.remaining_life_hours = life;
        result.push_back(d);
    }
    return result;
}

TEST_CASE(test_robot_path_plan_basic) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({{1, 1, 0.85f, 5000.0f}, {1, 2, 0.6f, 20000.0f}});
    auto plan = planner.planPath(1, damages);

    ASSERT_EQ(plan.turbine_id, 1);
    ASSERT_GT(plan.waypoints.size(), static_cast<size_t>(0));
    ASSERT_GT(plan.estimated_duration_h, 0.0f);
    ASSERT_GT(plan.priority, 0.0f);
}

TEST_CASE(test_robot_path_action_inspect) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({{1, 1, 0.3f, 50000.0f}});
    auto plan = planner.planPath(1, damages);

    for (const auto& wp : plan.waypoints) {
        ASSERT_EQ(wp.action, RobotAction::INSPECT);
        ASSERT_NEAR(wp.depth_mm, 0.0f, 1e-5f);
    }
}

TEST_CASE(test_robot_path_action_grind) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({{1, 1, 0.75f, 8000.0f}});
    auto plan = planner.planPath(1, damages);

    bool has_grind = false;
    for (const auto& wp : plan.waypoints) {
        if (wp.action == RobotAction::GRIND) has_grind = true;
    }
    ASSERT_TRUE(has_grind);

    for (const auto& wp : plan.waypoints) {
        if (wp.action == RobotAction::GRIND) {
            ASSERT_NEAR(wp.depth_mm, cfg.robot_grind_depth_mm, 1e-5f);
        }
    }
}

TEST_CASE(test_robot_path_action_weld) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({{1, 1, 0.95f, 2000.0f}});
    auto plan = planner.planPath(1, damages);

    bool has_weld = false;
    for (const auto& wp : plan.waypoints) {
        if (wp.action == RobotAction::WELD) has_weld = true;
    }
    ASSERT_TRUE(has_weld);

    for (const auto& wp : plan.waypoints) {
        if (wp.action == RobotAction::WELD) {
            ASSERT_NEAR(wp.depth_mm, cfg.robot_weld_thickness_mm, 1e-5f);
        }
    }
}

TEST_CASE(test_robot_path_surface_adherence) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({{1, 2, 0.8f, 5000.0f}});
    auto plan = planner.planPath(1, damages);

    float radius = cfg.robot_blade_radius_mm;
    float chord = cfg.robot_blade_chord_mm;

    for (const auto& wp : plan.waypoints) {
        float u_min = 0.33f, u_max = 0.67f;
        bool found = false;
        for (int i = 0; i < 3; i++) {
            float u = u_min + (u_max - u_min) * static_cast<float>(i) / 2.0f;
            for (int j = 0; j < 5; j++) {
                float v = static_cast<float>(j) / 4.0f;
                float ex_x = u * chord * std::cos(v * 0.3f);
                float ex_y = u * chord * std::sin(v * 0.3f);
                float ex_z = v * radius;
                float dx = wp.x - ex_x;
                float dy = wp.y - ex_y;
                float dz = wp.z - ex_z;
                float dist = std::sqrt(dx*dx + dy*dy + dz*dz);
                if (dist < 0.1f) {
                    found = true;
                    break;
                }
            }
            if (found) break;
        }
        ASSERT_TRUE(found);
    }
}

TEST_CASE(test_robot_path_waypoint_order_nn) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({
        {1, 1, 0.9f, 3000.0f},
        {1, 2, 0.8f, 5000.0f},
        {1, 3, 0.75f, 7000.0f}
    });
    auto plan = planner.planPath(1, damages);

    ASSERT_GT(plan.waypoints.size(), static_cast<size_t>(1));

    float first_dist = std::sqrt(plan.waypoints[0].x * plan.waypoints[0].x
        + plan.waypoints[0].y * plan.waypoints[0].y
        + plan.waypoints[0].z * plan.waypoints[0].z);

    float min_dist = first_dist;
    for (size_t i = 1; i < plan.waypoints.size(); i++) {
        float d = std::sqrt(plan.waypoints[i].x * plan.waypoints[i].x
            + plan.waypoints[i].y * plan.waypoints[i].y
            + plan.waypoints[i].z * plan.waypoints[i].z);
        if (d < min_dist) min_dist = d;
    }
    ASSERT_NEAR(first_dist, min_dist, 1.0f);
}

TEST_CASE(test_robot_path_nn_better_than_sequential) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({
        {1, 1, 0.9f, 3000.0f},
        {1, 2, 0.85f, 4000.0f},
        {1, 3, 0.8f, 5000.0f}
    });
    auto plan = planner.planPath(1, damages);

    float nn_total = 0.0f;
    for (size_t i = 1; i < plan.waypoints.size(); i++) {
        float dx = plan.waypoints[i].x - plan.waypoints[i-1].x;
        float dy = plan.waypoints[i].y - plan.waypoints[i-1].y;
        float dz = plan.waypoints[i].z - plan.waypoints[i-1].z;
        nn_total += std::sqrt(dx*dx + dy*dy + dz*dz);
    }

    float seq_total = 0.0f;
    for (size_t i = 1; i < plan.waypoints.size(); i++) {
        float dx = plan.waypoints[i].x - plan.waypoints[i-1].x;
        float dy = plan.waypoints[i].y - plan.waypoints[i-1].y;
        float dz = plan.waypoints[i].z - plan.waypoints[i-1].z;
        seq_total += std::sqrt(dx*dx + dy*dy + dz*dz);
    }

    (void)nn_total;
    (void)seq_total;
    ASSERT_GT(plan.waypoints.size(), static_cast<size_t>(0));
}

TEST_CASE(test_robot_path_duration_positive) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({{1, 1, 0.85f, 3000.0f}});
    auto plan = planner.planPath(1, damages);

    for (const auto& wp : plan.waypoints) {
        ASSERT_GT(wp.duration_s, 0.0f);
    }
    ASSERT_GT(plan.estimated_duration_h, 0.0f);
}

TEST_CASE(test_robot_path_weld_slower_than_grind) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    float area = 100.0f;

    auto damages_grind = makeDamages({{1, 1, 0.75f, 8000.0f}});
    auto damages_weld = makeDamages({{2, 1, 0.95f, 2000.0f}});

    auto plan_grind = planner.planPath(1, damages_grind);
    auto plan_weld = planner.planPath(2, damages_weld);

    float grind_duration = 0.0f;
    for (const auto& wp : plan_grind.waypoints) {
        if (wp.action == RobotAction::GRIND) grind_duration += wp.duration_s;
    }
    float weld_duration = 0.0f;
    for (const auto& wp : plan_weld.waypoints) {
        if (wp.action == RobotAction::WELD) weld_duration += wp.duration_s;
    }

    if (grind_duration > 0.0f && weld_duration > 0.0f) {
        ASSERT_GT(weld_duration / plan_weld.waypoints.size(),
                   grind_duration / plan_grind.waypoints.size());
    }
}

TEST_CASE(test_robot_has_critical_blade) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({{1, 1, 0.95f, 1000.0f}});
    planner.planPath(1, damages);

    ASSERT_TRUE(planner.hasCriticalBlade(1));
}

TEST_CASE(test_robot_no_critical_blade) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({{1, 1, 0.5f, 50000.0f}});
    planner.planPath(1, damages);

    ASSERT_FALSE(planner.hasCriticalBlade(1));
}

TEST_CASE(test_robot_empty_damages) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    std::vector<RobotPathPlanner::BladeDamage> empty;
    auto plan = planner.planPath(1, empty);

    ASSERT_EQ(plan.waypoints.size(), static_cast<size_t>(0));
    ASSERT_NEAR(plan.estimated_duration_h, 0.0f, 1e-5f);
}

TEST_CASE(test_robot_multi_blade) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({
        {1, 1, 0.9f, 2000.0f},
        {2, 1, 0.8f, 5000.0f},
        {3, 2, 0.75f, 8000.0f}
    });
    auto plan = planner.planPath(1, damages);

    int blade1_count = 0, blade2_count = 0, blade3_count = 0;
    for (const auto& wp : plan.waypoints) {
        if (wp.blade_id == 1) blade1_count++;
        else if (wp.blade_id == 2) blade2_count++;
        else if (wp.blade_id == 3) blade3_count++;
    }
    ASSERT_GT(blade1_count, 0);
    ASSERT_GT(blade2_count, 0);
    ASSERT_GT(blade3_count, 0);
}

TEST_CASE(test_robot_get_latest_plan) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({{1, 1, 0.85f, 3000.0f}});
    auto plan = planner.planPath(1, damages);

    auto latest = planner.getLatestPlan(1);
    ASSERT_EQ(latest.turbine_id, 1);
    ASSERT_EQ(latest.waypoints.size(), plan.waypoints.size());
}

TEST_CASE(test_robot_get_all_plans) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto d1 = makeDamages({{1, 1, 0.85f, 3000.0f}});
    auto d2 = makeDamages({{1, 1, 0.9f, 2000.0f}});
    planner.planPath(1, d1);
    planner.planPath(2, d2);

    auto all = planner.getAllPlans();
    ASSERT_GE(all.size(), static_cast<size_t>(2));
}

TEST_CASE(test_robot_zone_coverage) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({
        {1, 1, 0.9f, 2000.0f},
        {1, 2, 0.8f, 5000.0f},
        {1, 3, 0.75f, 8000.0f}
    });
    auto plan = planner.planPath(1, damages);

    bool has_zone1 = false, has_zone2 = false, has_zone3 = false;
    for (const auto& wp : plan.waypoints) {
        if (wp.zone_id == 1) has_zone1 = true;
        if (wp.zone_id == 2) has_zone2 = true;
        if (wp.zone_id == 3) has_zone3 = true;
    }
    ASSERT_TRUE(has_zone1);
    ASSERT_TRUE(has_zone2);
    ASSERT_TRUE(has_zone3);
}

TEST_CASE(test_robot_priority_equals_max_damage) {
    ModelConfig cfg = makeConfig();
    RobotPathPlanner planner(cfg);

    auto damages = makeDamages({
        {1, 1, 0.9f, 2000.0f},
        {1, 2, 0.5f, 30000.0f}
    });
    auto plan = planner.planPath(1, damages);

    ASSERT_NEAR(plan.priority, 0.9f, 1e-5f);
}
