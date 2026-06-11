#include "cavitation_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>

CavitationController::CavitationController(const ModelConfig& config)
    : config_(config) {}

CavitationController::~CavitationController() {
    stop();
}

float CavitationController::clip(float val, float lo, float hi) {
    return std::max(lo, std::min(val, hi));
}

float CavitationController::predictCavitation(const MPCState& state,
                                             const MPCControl& ctrl,
                                             float head) {
    constexpr float a1 = 0.8f;
    constexpr float a2 = 0.3f;
    constexpr float a3 = 0.2f;
    constexpr float a4 = -0.001f;
    constexpr float b1 = -0.4f;
    constexpr float b2 = 0.15f;
    float norm_power = state.power / 300.0f;
    float norm_delta_power = ctrl.delta_power / 300.0f;
    return a1 * state.cavitation
         + a2 * state.opening
         + a3 * norm_power
         + a4 * head
         + b1 * ctrl.delta_opening
         + b2 * norm_delta_power;
}

float CavitationController::computeCost(const std::vector<MPCState>& states,
                                       const std::vector<MPCControl>& controls,
                                       float target_power,
                                       float target_cavitation) {
    float cost = 0.0f;
    for (const auto& s : states) {
        float cav_err = s.cavitation - target_cavitation;
        float pwr_err = s.power - target_power;
        cost += config_.mpc_cavitation_weight * cav_err * cav_err
              + config_.mpc_power_weight * pwr_err * pwr_err;
    }
    for (const auto& c : controls) {
        cost += config_.mpc_opening_weight * (c.delta_opening * c.delta_opening
                                            + c.delta_power * c.delta_power);
    }
    return cost;
}

CavitationController::MPCControl CavitationController::solveMPC(const MPCState& current,
                                                              float head,
                                                              float target_power) {
    int N = config_.mpc_horizon;
    float lr = config_.mpc_learning_rate;
    float eps = 1e-4f;
    float target_cav = 0.1f;

    std::vector<MPCControl> controls(N, {0.0f, 0.0f});

    for (int iter = 0; iter < config_.mpc_max_iterations; iter++) {
        std::vector<MPCState> states(N);
        states[0].cavitation = predictCavitation(current, controls[0], head);
        states[0].opening = clip(current.opening + controls[0].delta_opening,
                                 config_.mpc_min_opening, config_.mpc_max_opening);
        states[0].power = clip(current.power + controls[0].delta_power,
                               config_.mpc_min_power, config_.mpc_max_power);

        for (int k = 1; k < N; k++) {
            states[k].cavitation = predictCavitation(states[k - 1], controls[k], head);
            states[k].opening = clip(states[k - 1].opening + controls[k].delta_opening,
                                     config_.mpc_min_opening, config_.mpc_max_opening);
            states[k].power = clip(states[k - 1].power + controls[k].delta_power,
                                   config_.mpc_min_power, config_.mpc_max_power);
        }

        for (int k = 0; k < N; k++) {
            MPCControl orig = controls[k];

            controls[k].delta_opening = orig.delta_opening + eps;
            std::vector<MPCState> sp = states;
            sp[k].opening = clip((k == 0 ? current.opening : states[k - 1].opening)
                                 + controls[k].delta_opening,
                                 config_.mpc_min_opening, config_.mpc_max_opening);
            for (int j = k; j < N; j++) {
                if (j > k) {
                    sp[j].opening = clip(sp[j - 1].opening + controls[j].delta_opening,
                                         config_.mpc_min_opening, config_.mpc_max_opening);
                }
                sp[j].cavitation = predictCavitation(j == 0 ? current : sp[j - 1],
                                                     controls[j], head);
            }
            float cost_p = computeCost(sp, controls, target_power, target_cav);

            controls[k].delta_opening = orig.delta_opening - eps;
            std::vector<MPCState> sm = states;
            sm[k].opening = clip((k == 0 ? current.opening : states[k - 1].opening)
                                 + controls[k].delta_opening,
                                 config_.mpc_min_opening, config_.mpc_max_opening);
            for (int j = k; j < N; j++) {
                if (j > k) {
                    sm[j].opening = clip(sm[j - 1].opening + controls[j].delta_opening,
                                         config_.mpc_min_opening, config_.mpc_max_opening);
                }
                sm[j].cavitation = predictCavitation(j == 0 ? current : sm[j - 1],
                                                     controls[j], head);
            }
            float cost_m = computeCost(sm, controls, target_power, target_cav);

            float grad_opening = (cost_p - cost_m) / (2.0f * eps);
            controls[k].delta_opening = clip(orig.delta_opening - lr * grad_opening,
                                             -config_.mpc_opening_rate_limit,
                                             config_.mpc_opening_rate_limit);

            controls[k].delta_power = orig.delta_power + eps;
            sp = states;
            sp[k].power = clip((k == 0 ? current.power : states[k - 1].power)
                               + controls[k].delta_power,
                               config_.mpc_min_power, config_.mpc_max_power);
            for (int j = k; j < N; j++) {
                if (j > k) {
                    sp[j].power = clip(sp[j - 1].power + controls[j].delta_power,
                                       config_.mpc_min_power, config_.mpc_max_power);
                }
                sp[j].cavitation = predictCavitation(j == 0 ? current : sp[j - 1],
                                                     controls[j], head);
            }
            cost_p = computeCost(sp, controls, target_power, target_cav);

            controls[k].delta_power = orig.delta_power - eps;
            sm = states;
            sm[k].power = clip((k == 0 ? current.power : states[k - 1].power)
                               + controls[k].delta_power,
                               config_.mpc_min_power, config_.mpc_max_power);
            for (int j = k; j < N; j++) {
                if (j > k) {
                    sm[j].power = clip(sm[j - 1].power + controls[j].delta_power,
                                       config_.mpc_min_power, config_.mpc_max_power);
                }
                sm[j].cavitation = predictCavitation(j == 0 ? current : sm[j - 1],
                                                     controls[j], head);
            }
            cost_m = computeCost(sm, controls, target_power, target_cav);

            float grad_power = (cost_p - cost_m) / (2.0f * eps);
            controls[k].delta_power = clip(orig.delta_power - lr * grad_power,
                                           -config_.mpc_power_rate_limit,
                                           config_.mpc_power_rate_limit);
        }

        states[0].cavitation = predictCavitation(current, controls[0], head);
        states[0].opening = clip(current.opening + controls[0].delta_opening,
                                 config_.mpc_min_opening, config_.mpc_max_opening);
        states[0].power = clip(current.power + controls[0].delta_power,
                               config_.mpc_min_power, config_.mpc_max_power);
        for (int k = 1; k < N; k++) {
            states[k].cavitation = predictCavitation(states[k - 1], controls[k], head);
            states[k].opening = clip(states[k - 1].opening + controls[k].delta_opening,
                                     config_.mpc_min_opening, config_.mpc_max_opening);
            states[k].power = clip(states[k - 1].power + controls[k].delta_power,
                                   config_.mpc_min_power, config_.mpc_max_power);
        }
    }

    return controls[0];
}

CavitationController::MPCState CavitationController::applyActuatorDelay(
    uint8_t turbine_id, const MPCState& desired, const MPCState& current) {
    auto it = actuator_models_.find(turbine_id);
    if (it == actuator_models_.end()) {
        return current;
    }

    auto& model = it->second;
    size_t buf_size = model.opening_buffer.size();

    model.opening_buffer[model.index] = desired.opening;
    model.power_buffer[model.index] = desired.power;

    size_t delayed_index = (model.index + buf_size - model.delay_steps) % buf_size;

    model.index = (model.index + 1) % buf_size;

    MPCState effective;
    effective.cavitation = current.cavitation;
    effective.opening = model.opening_buffer[delayed_index];
    effective.power = model.power_buffer[delayed_index];
    return effective;
}

GuideVaneCommand CavitationController::compute(uint8_t turbine_id,
                                              const CavitationStatus& cavitation,
                                              const OperatingCondition& condition) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto& state = turbine_states_[turbine_id];
    state.current_cavitation = cavitation.intensity;
    state.head = condition.head;
    state.flow = condition.flow;

    if (actuator_models_.find(turbine_id) == actuator_models_.end()) {
        size_t delay_steps = static_cast<size_t>(config_.mpc_actuator_delay_steps);
        ActuatorDelayModel model;
        model.delay_steps = delay_steps;
        model.opening_buffer.assign(delay_steps + 1, state.current_opening);
        model.power_buffer.assign(delay_steps + 1, state.current_power);
        model.index = 0;
        actuator_models_[turbine_id] = std::move(model);
    }

    if (previous_cavitation_.find(turbine_id) == previous_cavitation_.end()) {
        previous_cavitation_[turbine_id] = state.current_cavitation;
    }

    float prev_cav = previous_cavitation_[turbine_id];
    float dt = config_.mpc_dt;
    float cav_rate = (state.current_cavitation - prev_cav) / dt;

    float ff_gain = config_.mpc_feedforward_gain;
    float delay_steps = config_.mpc_actuator_delay_steps;
    float ff_opening = -ff_gain * cav_rate * delay_steps * dt;
    float ff_power = -ff_gain * cav_rate * delay_steps * dt * 0.5f;

    previous_cavitation_[turbine_id] = state.current_cavitation;

    MPCState mpc_current;
    mpc_current.cavitation = state.current_cavitation;
    mpc_current.opening = state.current_opening;
    mpc_current.power = state.current_power;

    mpc_current.opening = clip(mpc_current.opening + ff_opening,
                               config_.mpc_min_opening, config_.mpc_max_opening);
    mpc_current.power = clip(mpc_current.power + ff_power,
                             config_.mpc_min_power, config_.mpc_max_power);

    MPCControl ctrl = solveMPC(mpc_current, state.head, state.current_power);

    float new_opening = clip(state.current_opening + ctrl.delta_opening,
                             config_.mpc_min_opening, config_.mpc_max_opening);
    float new_power = clip(state.current_power + ctrl.delta_power,
                           config_.mpc_min_power, config_.mpc_max_power);

    MPCState desired;
    desired.cavitation = mpc_current.cavitation;
    desired.opening = new_opening;
    desired.power = new_power;

    MPCState effective = applyActuatorDelay(turbine_id, desired, mpc_current);

    MPCState next;
    next.cavitation = effective.cavitation;
    next.opening = effective.opening;
    next.power = effective.power;
    float predicted = predictCavitation(next, ctrl, state.head);

    state.current_opening = new_opening;
    state.current_power = new_power;

    GuideVaneCommand cmd;
    cmd.turbine_id = turbine_id;
    cmd.timestamp_ms = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    cmd.current_opening = mpc_current.opening;
    cmd.target_opening = new_opening;
    cmd.current_power = mpc_current.power;
    cmd.target_power = new_power;
    cmd.current_cavitation = state.current_cavitation;
    cmd.predicted_cavitation = predicted;
    cmd.active = cavitation.stage != CavitationStage::NONE;

    latest_commands_[turbine_id] = cmd;
    return cmd;
}

std::vector<GuideVaneCommand> CavitationController::getAllCommands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<GuideVaneCommand> result;
    result.reserve(latest_commands_.size());
    for (const auto& [id, cmd] : latest_commands_) {
        result.push_back(cmd);
    }
    return result;
}

GuideVaneCommand CavitationController::getLatestCommand(uint8_t turbine_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = latest_commands_.find(turbine_id);
    if (it != latest_commands_.end()) {
        return it->second;
    }
    GuideVaneCommand cmd;
    cmd.turbine_id = turbine_id;
    cmd.timestamp_ms = 0;
    cmd.current_opening = 0.5f;
    cmd.target_opening = 0.5f;
    cmd.current_power = 150.0f;
    cmd.target_power = 150.0f;
    cmd.current_cavitation = 0.0f;
    cmd.predicted_cavitation = 0.0f;
    cmd.active = false;
    return cmd;
}

CavitationController::TurbineState CavitationController::getTurbineState(uint8_t turbine_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = turbine_states_.find(turbine_id);
    if (it != turbine_states_.end()) {
        return it->second;
    }
    return TurbineState{};
}

void CavitationController::start() {
    running_ = true;
    worker_thread_ = std::thread(&CavitationController::workerLoop, this);
}

void CavitationController::stop() {
    running_ = false;
    queue_cv_.notify_all();
    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
}

std::future<GuideVaneCommand> CavitationController::computeAsync(
    uint8_t turbine_id, const CavitationStatus& cavitation,
    const OperatingCondition& condition) {
    AsyncTask task;
    task.turbine_id = turbine_id;
    task.cavitation = cavitation;
    task.condition = condition;
    auto fut = task.promise.get_future();
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        task_queue_.push(std::move(task));
    }
    queue_cv_.notify_one();
    return fut;
}

void CavitationController::workerLoop() {
    while (running_) {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait(lock, [this] { return !task_queue_.empty() || !running_; });
        if (!running_ && task_queue_.empty()) {
            return;
        }
        if (task_queue_.empty()) {
            continue;
        }
        AsyncTask task = std::move(task_queue_.front());
        task_queue_.pop();
        lock.unlock();
        GuideVaneCommand result = compute(task.turbine_id, task.cavitation, task.condition);
        task.promise.set_value(std::move(result));
    }
}
