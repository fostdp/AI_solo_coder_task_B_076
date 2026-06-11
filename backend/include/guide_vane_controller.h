#pragma once
#include "common.h"
#include <vector>
#include <mutex>
#include <unordered_map>

class GuideVaneController {
public:
    explicit GuideVaneController(const ModelConfig& config);

    struct TurbineState {
        float current_opening = 0.5f;
        float current_power = 150.0f;
        float current_cavitation = 0.0f;
        float head = 120.0f;
        float flow = 300.0f;
    };

    GuideVaneCommand compute(uint8_t turbine_id, const CavitationStatus& cavitation,
                            const OperatingCondition& condition);
    std::vector<GuideVaneCommand> getAllCommands() const;
    GuideVaneCommand getLatestCommand(uint8_t turbine_id) const;
    TurbineState getTurbineState(uint8_t turbine_id) const;

private:
    struct MPCState {
        float cavitation;
        float opening;
        float power;
    };

    struct MPCControl {
        float delta_opening;
        float delta_power;
    };

    struct ActuatorDelayModel {
        std::vector<float> opening_buffer;
        std::vector<float> power_buffer;
        size_t index = 0;
        size_t delay_steps;
    };

    ModelConfig config_;
    mutable std::mutex mutex_;
    std::unordered_map<uint8_t, TurbineState> turbine_states_;
    std::unordered_map<uint8_t, GuideVaneCommand> latest_commands_;
    std::unordered_map<uint8_t, ActuatorDelayModel> actuator_models_;
    std::unordered_map<uint8_t, float> previous_cavitation_;

    float predictCavitation(const MPCState& state, const MPCControl& ctrl, float head);
    float computeCost(const std::vector<MPCState>& states,
                      const std::vector<MPCControl>& controls,
                      float target_power, float target_cavitation);
    MPCControl solveMPC(const MPCState& current, float head, float target_power);
    MPCState applyActuatorDelay(uint8_t turbine_id, const MPCState& desired, const MPCState& current);
    float clip(float val, float lo, float hi);
};
