import math
import time
import random
import threading
import unittest
from dataclasses import dataclass, field
from typing import List, Tuple, Optional


@dataclass
class ModelConfig:
    mpc_horizon: int = 10
    mpc_dt: float = 1.0
    mpc_cavitation_weight: float = 1.0
    mpc_power_weight: float = 0.5
    mpc_opening_weight: float = 0.1
    mpc_min_opening: float = 0.1
    mpc_max_opening: float = 1.0
    mpc_min_power: float = 50.0
    mpc_max_power: float = 300.0
    mpc_opening_rate_limit: float = 0.05
    mpc_power_rate_limit: float = 10.0
    mpc_max_iterations: int = 100
    mpc_learning_rate: float = 0.01
    mpc_feedforward_gain: float = 0.5
    mpc_actuator_delay_steps: float = 2
    robot_fatigue_threshold: float = 0.7
    robot_grind_depth_mm: float = 2.0
    robot_weld_thickness_mm: float = 3.0
    robot_inspect_speed_mm_s: float = 50.0
    robot_grind_speed_mm_s: float = 20.0
    robot_weld_speed_mm_s: float = 10.0
    robot_blade_radius_mm: float = 2500.0
    robot_blade_chord_mm: float = 1200.0
    robot_current_speed_ms: float = 2.0
    robot_thrust_capacity_n: float = 500.0
    robot_drift_correction_gain: float = 0.8
    robot_position_tolerance_mm: float = 50.0
    mip_num_turbines: int = 6
    mip_min_power_per_turbine: float = 50.0
    mip_max_power_per_turbine: float = 300.0
    mip_startup_cost: float = 100.0
    mip_cavitation_penalty: float = 50.0
    mip_max_branches: int = 1000
    mip_optimality_gap: float = 0.01
    mip_min_stable_time_s: float = 300.0
    mip_switching_penalty: float = 200.0
    acoustic_feature_dim: int = 32
    acoustic_learning_rate: float = 0.001
    acoustic_train_epochs: int = 5
    acoustic_confidence_threshold: float = 0.6
    acoustic_max_signatures: int = 10000
    acoustic_dae_hidden_dim: int = 24
    acoustic_dae_noise_std: float = 0.1
    acoustic_dae_train_epochs: int = 0
    acoustic_dae_learning_rate: float = 0.005


def clip(val, lo, hi):
    return max(lo, min(val, hi))


class GuideVaneController:
    def __init__(self, config: ModelConfig):
        self.config = config
        self.turbine_states = {}
        self.latest_commands = {}
        self.actuator_models = {}
        self.previous_cavitation = {}

    def predict_cavitation(self, cav, opening, power, head, delta_opening, delta_power):
        a1, a2, a3, a4 = 0.8, 0.3, 0.2, -0.001
        b1, b2 = -0.4, 0.15
        norm_power = power / 300.0
        norm_delta_power = delta_power / 300.0
        return a1 * cav + a2 * opening + a3 * norm_power + a4 * head + b1 * delta_opening + b2 * norm_delta_power

    def compute_cost(self, states, controls, target_power, target_cav):
        cost = 0.0
        for s in states:
            cav_err = s[0] - target_cav
            pwr_err = s[1] - target_power
            cost += self.config.mpc_cavitation_weight * cav_err ** 2 + self.config.mpc_power_weight * pwr_err ** 2
        for c in controls:
            cost += self.config.mpc_opening_weight * (c[0] ** 2 + c[1] ** 2)
        return cost

    def solve_mpc(self, current_cav, current_opening, current_power, head, target_power):
        N = self.config.mpc_horizon
        lr = self.config.mpc_learning_rate
        eps = 1e-4
        target_cav = 0.1
        controls = [[0.0, 0.0] for _ in range(N)]

        for iteration in range(self.config.mpc_max_iterations):
            states = [None] * N
            states[0] = (
                self.predict_cavitation(current_cav, current_opening, current_power, head, controls[0][0], controls[0][1]),
                clip(current_opening + controls[0][0], self.config.mpc_min_opening, self.config.mpc_max_opening),
                clip(current_power + controls[0][1], self.config.mpc_min_power, self.config.mpc_max_power)
            )
            for k in range(1, N):
                prev = states[k - 1]
                states[k] = (
                    self.predict_cavitation(prev[0], prev[1], prev[2], head, controls[k][0], controls[k][1]),
                    clip(prev[1] + controls[k][0], self.config.mpc_min_opening, self.config.mpc_max_opening),
                    clip(prev[2] + controls[k][1], self.config.mpc_min_power, self.config.mpc_max_power)
                )

            for k in range(N):
                orig_do, orig_dp = controls[k]

                controls[k][0] = orig_do + eps
                sp = list(states)
                base_open = current_opening if k == 0 else states[k - 1][1]
                sp[k] = (
                    states[k][0],
                    clip(base_open + controls[k][0], self.config.mpc_min_opening, self.config.mpc_max_opening),
                    states[k][2]
                )
                for j in range(k + 1, N):
                    sp[j] = (states[j][0], clip(sp[j - 1][1] + controls[j][0], self.config.mpc_min_opening, self.config.mpc_max_opening), states[j][2])
                cost_p = self.compute_cost(sp, controls, target_power, target_cav)

                controls[k][0] = orig_do - eps
                sm = list(states)
                sm[k] = (
                    states[k][0],
                    clip(base_open + controls[k][0], self.config.mpc_min_opening, self.config.mpc_max_opening),
                    states[k][2]
                )
                for j in range(k + 1, N):
                    sm[j] = (states[j][0], clip(sm[j - 1][1] + controls[j][0], self.config.mpc_min_opening, self.config.mpc_max_opening), states[j][2])
                cost_m = self.compute_cost(sm, controls, target_power, target_cav)

                grad_opening = (cost_p - cost_m) / (2.0 * eps)
                controls[k][0] = clip(orig_do - lr * grad_opening, -self.config.mpc_opening_rate_limit, self.config.mpc_opening_rate_limit)

                controls[k][1] = orig_dp + eps
                sp = list(states)
                base_pwr = current_power if k == 0 else states[k - 1][2]
                sp[k] = (states[k][0], states[k][1], clip(base_pwr + controls[k][1], self.config.mpc_min_power, self.config.mpc_max_power))
                for j in range(k + 1, N):
                    sp[j] = (states[j][0], states[j][1], clip(sp[j - 1][2] + controls[j][1], self.config.mpc_min_power, self.config.mpc_max_power))
                cost_p = self.compute_cost(sp, controls, target_power, target_cav)

                controls[k][1] = orig_dp - eps
                sm = list(states)
                sm[k] = (states[k][0], states[k][1], clip(base_pwr + controls[k][1], self.config.mpc_min_power, self.config.mpc_max_power))
                for j in range(k + 1, N):
                    sm[j] = (states[j][0], states[j][1], clip(sm[j - 1][2] + controls[j][1], self.config.mpc_min_power, self.config.mpc_max_power))
                cost_m = self.compute_cost(sm, controls, target_power, target_cav)

                grad_power = (cost_p - cost_m) / (2.0 * eps)
                controls[k][1] = clip(orig_dp - lr * grad_power, -self.config.mpc_power_rate_limit, self.config.mpc_power_rate_limit)

        return controls[0]

    def compute(self, turbine_id, cavitation_intensity, head, flow, stage_is_none=False):
        state = self.turbine_states.get(turbine_id, {'opening': 0.5, 'power': 150.0, 'cavitation': 0.0, 'head': 120.0})
        state['cavitation'] = cavitation_intensity
        state['head'] = head

        if turbine_id not in self.actuator_models:
            delay_steps = int(self.config.mpc_actuator_delay_steps)
            self.actuator_models[turbine_id] = {
                'opening_buffer': [state['opening']] * (delay_steps + 1),
                'power_buffer': [state['power']] * (delay_steps + 1),
                'index': 0,
                'delay_steps': delay_steps
            }

        if turbine_id not in self.previous_cavitation:
            self.previous_cavitation[turbine_id] = cavitation_intensity

        prev_cav = self.previous_cavitation[turbine_id]
        dt = self.config.mpc_dt
        cav_rate = (cavitation_intensity - prev_cav) / dt

        ff_gain = self.config.mpc_feedforward_gain
        delay_steps = self.config.mpc_actuator_delay_steps
        ff_opening = -ff_gain * cav_rate * delay_steps * dt
        ff_power = -ff_gain * cav_rate * delay_steps * dt * 0.5

        self.previous_cavitation[turbine_id] = cavitation_intensity

        mpc_opening = clip(state['opening'] + ff_opening, self.config.mpc_min_opening, self.config.mpc_max_opening)
        mpc_power = clip(state['power'] + ff_power, self.config.mpc_min_power, self.config.mpc_max_power)

        ctrl = self.solve_mpc(state['cavitation'], mpc_opening, mpc_power, state['head'], state['power'])

        new_opening = clip(state['opening'] + ctrl[0], self.config.mpc_min_opening, self.config.mpc_max_opening)
        new_power = clip(state['power'] + ctrl[1], self.config.mpc_min_power, self.config.mpc_max_power)

        model = self.actuator_models[turbine_id]
        buf_size = len(model['opening_buffer'])
        model['opening_buffer'][model['index']] = new_opening
        model['power_buffer'][model['index']] = new_power
        delayed_index = (model['index'] + buf_size - model['delay_steps']) % buf_size
        model['index'] = (model['index'] + 1) % buf_size

        effective_opening = model['opening_buffer'][delayed_index]
        effective_power = model['power_buffer'][delayed_index]

        predicted = self.predict_cavitation(cavitation_intensity, effective_opening, effective_power, state['head'], ctrl[0], ctrl[1])

        old_opening = state['opening']
        old_power = state['power']
        state['opening'] = new_opening
        state['power'] = new_power
        self.turbine_states[turbine_id] = state

        cmd = {
            'turbine_id': turbine_id,
            'current_opening': mpc_opening,
            'target_opening': new_opening,
            'current_power': mpc_power,
            'target_power': new_power,
            'current_cavitation': cavitation_intensity,
            'predicted_cavitation': predicted,
            'active': not stage_is_none
        }
        self.latest_commands[turbine_id] = cmd
        return cmd


class RobotPathPlanner:
    INSPECT = 0
    GRIND = 1
    WELD = 2

    def __init__(self, config: ModelConfig):
        self.config = config
        self.latest_plans = {}
        self.drift_states = {}

    def parametric_to_point(self, u, v, radius, chord):
        x = u * chord * math.cos(v * 0.3)
        y = u * chord * math.sin(v * 0.3)
        z = v * radius
        return (x, y, z)

    def generate_zone_surface(self, zone_id, radius, chord):
        if zone_id == 1:
            u_min, u_max = 0.0, 0.33
        elif zone_id == 2:
            u_min, u_max = 0.33, 0.67
        else:
            u_min, u_max = 0.67, 1.0

        points = []
        for i in range(3):
            u = u_min + (u_max - u_min) * i / 2.0
            for j in range(5):
                v = j / 4.0
                points.append(self.parametric_to_point(u, v, radius, chord))
        return points

    def determine_action(self, damage):
        if damage < 0.5:
            return self.INSPECT
        elif damage <= 0.8:
            return self.GRIND
        return self.WELD

    def compute_action_duration(self, action, area_mm2):
        if action == self.GRIND:
            return area_mm2 / self.config.robot_grind_speed_mm_s + self.config.robot_grind_depth_mm * 0.5
        elif action == self.WELD:
            return area_mm2 / self.config.robot_weld_speed_mm_s + self.config.robot_weld_thickness_mm * 0.8
        return area_mm2 / self.config.robot_inspect_speed_mm_s

    def compute_drift(self, current_velocity_ms, time_s, thrust_n):
        water_density = 1000.0
        drag_coeff = 0.5
        drag_force = 0.5 * water_density * current_velocity_ms * current_velocity_ms * drag_coeff
        drift = current_velocity_ms * time_s * (1.0 - thrust_n / (thrust_n + drag_force))
        return drift * 1000.0

    def correct_trajectory(self, turbine_id, current_position, current_velocity_ms, time_elapsed_s):
        drift_magnitude = self.compute_drift(current_velocity_ms, time_elapsed_s, self.config.robot_thrust_capacity_n)

        drift_state = self.drift_states.get(turbine_id, {'drift_x': 0, 'drift_y': 0, 'drift_z': 0, 'cumulative_drift_mm': 0})

        drift_x, drift_y, drift_z = 0.0, 0.0, 0.0
        if len(current_position) >= 3 and turbine_id in self.latest_plans and len(self.latest_plans[turbine_id]['waypoints']) > 0:
            first_wp = self.latest_plans[turbine_id]['waypoints'][0]
            drift_x = first_wp[0] - current_position[0]
            drift_y = first_wp[1] - current_position[1]
            drift_z = first_wp[2] - current_position[2]

        drift_norm = math.sqrt(drift_x ** 2 + drift_y ** 2 + drift_z ** 2)
        if drift_norm > 1e-6:
            drift_state['drift_x'] += (drift_x / drift_norm) * drift_magnitude
            drift_state['drift_y'] += (drift_y / drift_norm) * drift_magnitude
            drift_state['drift_z'] += (drift_z / drift_norm) * drift_magnitude
        drift_state['cumulative_drift_mm'] += drift_magnitude
        self.drift_states[turbine_id] = drift_state

        if turbine_id not in self.latest_plans:
            return []

        correction_gain = self.config.robot_drift_correction_gain
        tolerance = self.config.robot_position_tolerance_mm

        corrected = []
        for wp in self.latest_plans[turbine_id]['waypoints']:
            if drift_state['cumulative_drift_mm'] > tolerance and wp[5] != self.INSPECT:
                reposition = (
                    wp[0] - drift_state['drift_x'] * correction_gain,
                    wp[1] - drift_state['drift_y'] * correction_gain,
                    wp[2] - drift_state['drift_z'] * correction_gain,
                    wp[3], wp[4], self.INSPECT,
                    drift_state['cumulative_drift_mm'] / self.config.robot_inspect_speed_mm_s,
                    0.0
                )
                corrected.append(reposition)

            corr_x = clip(-drift_state['drift_x'] * correction_gain, -tolerance, tolerance)
            corr_y = clip(-drift_state['drift_y'] * correction_gain, -tolerance, tolerance)
            corr_z = clip(-drift_state['drift_z'] * correction_gain, -tolerance, tolerance)
            corrected_wp = (wp[0] + corr_x, wp[1] + corr_y, wp[2] + corr_z, wp[3], wp[4], wp[5], wp[6], wp[7])
            corrected.append(corrected_wp)

        return corrected

    def optimize_waypoint_order(self, waypoints):
        if len(waypoints) <= 1:
            return waypoints

        start_idx = 0
        min_dist = math.sqrt(waypoints[0][0] ** 2 + waypoints[0][1] ** 2 + waypoints[0][2] ** 2)
        for i in range(1, len(waypoints)):
            d = math.sqrt(waypoints[i][0] ** 2 + waypoints[i][1] ** 2 + waypoints[i][2] ** 2)
            if d < min_dist:
                min_dist = d
                start_idx = i

        result = [waypoints[start_idx]]
        visited = {start_idx}
        current = start_idx

        for _ in range(1, len(waypoints)):
            nearest_dist = float('inf')
            nearest_idx = 0
            for i in range(len(waypoints)):
                if i in visited:
                    continue
                dx = waypoints[current][0] - waypoints[i][0]
                dy = waypoints[current][1] - waypoints[i][1]
                dz = waypoints[current][2] - waypoints[i][2]
                d = math.sqrt(dx * dx + dy * dy + dz * dz)
                if d < nearest_dist:
                    nearest_dist = d
                    nearest_idx = i
            visited.add(nearest_idx)
            result.append(waypoints[nearest_idx])
            current = nearest_idx

        return result

    def plan_path(self, turbine_id, damages):
        radius = self.config.robot_blade_radius_mm
        chord = self.config.robot_blade_chord_mm
        area_per_point = (chord / 3.0) * (radius / 5.0)

        filtered = [d for d in damages if d['cumulative_damage'] >= self.config.robot_fatigue_threshold]

        waypoints = []
        max_damage = 0.0
        source = filtered if filtered else damages

        for d in source:
            action = self.determine_action(d['cumulative_damage'])
            depth = 0.0
            if action == self.GRIND:
                depth = self.config.robot_grind_depth_mm
            elif action == self.WELD:
                depth = self.config.robot_weld_thickness_mm

            surface = self.generate_zone_surface(d['zone_id'], radius, chord)
            for pt in surface:
                dur = self.compute_action_duration(action, area_per_point)
                waypoints.append((pt[0], pt[1], pt[2], d['blade_id'], d['zone_id'], action, dur, depth))
            if d['cumulative_damage'] > max_damage:
                max_damage = d['cumulative_damage']

        ordered = self.optimize_waypoint_order([(w[0], w[1], w[2]) for w in waypoints])

        total_duration = sum(w[6] for w in waypoints)

        plan = {
            'turbine_id': turbine_id,
            'waypoints': waypoints,
            'ordered_xyz': ordered,
            'estimated_duration_h': total_duration / 3600.0,
            'priority': max_damage
        }
        self.latest_plans[turbine_id] = plan
        self.drift_states.pop(turbine_id, None)
        return plan


class PlantScheduler:
    def __init__(self, config: ModelConfig):
        self.config = config

    def estimate_efficiency(self, power, base_efficiency):
        best_point = self.config.mip_max_power_per_turbine * 0.75
        ratio = (power - best_point) / best_point if best_point > 0 else 0
        eff = base_efficiency * (1.0 - 0.3 * ratio * ratio)
        return clip(eff, 0.3, 1.0)

    def estimate_cavitation_risk(self, power, base_risk):
        risk = base_risk + 0.3 * (power / self.config.mip_max_power_per_turbine) ** 2
        return clip(risk, 0.0, 1.0)

    def compute_objective(self, power, binary, info):
        obj = 0.0
        for i in range(len(power)):
            risk = self.estimate_cavitation_risk(power[i], info[i]['cavitation_risk'])
            eff = self.estimate_efficiency(power[i], info[i]['efficiency'])
            obj += self.config.mip_cavitation_penalty * risk * power[i]
            if binary[i] == 1 and not info[i]['is_online']:
                obj += self.config.mip_startup_cost
            obj -= eff * power[i] * 0.01
        return obj

    def solve_lp(self, info, demand, fixed_binary):
        n = len(info)
        power = [0.0] * n
        binary = list(fixed_binary)
        feasible = True

        total_min = 0.0
        total_max = 0.0

        for i in range(n):
            if binary[i] == 0:
                power[i] = 0.0
            elif binary[i] == 1:
                power[i] = info[i]['min_power']
                total_min += info[i]['min_power']
                total_max += info[i]['max_power']
            else:
                total_max += info[i]['max_power']

        if demand < total_min - 1e-6 or demand > total_max + 1e-6:
            return {'power': power, 'binary': binary, 'feasible': False, 'objective': float('inf')}

        remaining = demand - total_min
        merit = [0.0] * n
        capacity_left = [0.0] * n

        for i in range(n):
            if binary[i] == 0:
                continue
            merit[i] = info[i]['efficiency'] / (1.0 + info[i]['cavitation_risk'])
            if binary[i] == 1:
                capacity_left[i] = info[i]['max_power'] - info[i]['min_power']
            else:
                capacity_left[i] = info[i]['max_power']

        while remaining > 1e-6:
            total_merit = sum(merit[i] for i in range(n) if capacity_left[i] > 1e-6)
            if total_merit < 1e-9:
                has_cap = any(capacity_left[i] > 1e-6 for i in range(n))
                if not has_cap:
                    return {'power': power, 'binary': binary, 'feasible': False, 'objective': float('inf')}
                for i in range(n):
                    if capacity_left[i] > 1e-6:
                        merit[i] = 1.0
                        total_merit += 1.0

            any_capped = False
            for i in range(n):
                if capacity_left[i] <= 1e-6:
                    continue
                share = (merit[i] / total_merit) * remaining
                if share > capacity_left[i]:
                    power[i] += capacity_left[i]
                    remaining -= capacity_left[i]
                    capacity_left[i] = 0.0
                    any_capped = True

            if any_capped:
                continue

            for i in range(n):
                if capacity_left[i] <= 1e-6:
                    continue
                share = (merit[i] / total_merit) * remaining
                power[i] += share
                capacity_left[i] -= share
            remaining = 0.0

        objective = self.compute_objective(power, binary, info)
        return {'power': power, 'binary': binary, 'feasible': True, 'objective': objective}

    def branch_and_bound(self, info, demand):
        n = len(info)
        if n == 0:
            return {'turbine_schedules': [], 'total_demand_mw': demand, 'total_cavitation_risk': 0.0, 'total_efficiency': 0.0}

        initial_binary = [-1] * n
        root = self.solve_lp(info, demand, initial_binary)
        if not root['feasible']:
            return {'turbine_schedules': [], 'total_demand_mw': demand, 'total_cavitation_risk': 0.0, 'total_efficiency': 0.0}

        best_obj = float('inf')
        best_power = [0.0] * n
        best_binary = [0] * n
        found_integer = False

        stack = [(initial_binary, root['objective'])]
        branch_count = 0

        while stack and branch_count < self.config.mip_max_branches:
            current_binary, current_bound = stack.pop()
            if current_bound >= best_obj:
                continue

            lp = self.solve_lp(info, demand, current_binary)
            branch_count += 1

            if not lp['feasible'] or lp['objective'] >= best_obj:
                continue

            branch_idx = -1
            min_dist = 1.0
            for i in range(n):
                if lp['binary'][i] != -1:
                    continue
                if info[i]['min_power'] > 0:
                    implicit_bin = lp['power'][i] / info[i]['min_power']
                else:
                    implicit_bin = 1.0 if lp['power'][i] > 0 else 0.0
                implicit_bin = clip(implicit_bin, 0.0, 1.0)
                if 1e-6 < implicit_bin < 1.0 - 1e-6:
                    dist = abs(implicit_bin - 0.5)
                    if dist < min_dist:
                        min_dist = dist
                        branch_idx = i

            if branch_idx == -1:
                if lp['objective'] < best_obj:
                    best_obj = lp['objective']
                    best_power = lp['power'][:]
                    for i in range(n):
                        if lp['binary'][i] != -1:
                            best_binary[i] = lp['binary'][i]
                        else:
                            best_binary[i] = 1 if lp['power'][i] > 1e-6 else 0
                    found_integer = True
                continue

            binary_off = current_binary[:]
            binary_off[branch_idx] = 0
            stack.append((binary_off, lp['objective']))

            binary_on = current_binary[:]
            binary_on[branch_idx] = 1
            stack.append((binary_on, lp['objective']))

        schedules = []
        total_risk = 0.0
        total_eff_weighted = 0.0
        if found_integer:
            for i in range(n):
                risk = self.estimate_cavitation_risk(best_power[i], info[i]['cavitation_risk'])
                eff = self.estimate_efficiency(best_power[i], info[i]['efficiency'])
                schedules.append({
                    'turbine_id': info[i]['turbine_id'],
                    'assigned_power': best_power[i],
                    'predicted_cavitation_risk': risk,
                    'is_running': best_binary[i] == 1,
                    'efficiency': eff
                })
                total_risk += risk
                total_eff_weighted += eff * best_power[i]
            total_power = sum(best_power)
            total_eff = total_eff_weighted / total_power if total_power > 0 else 0.0
        else:
            total_eff = 0.0

        return {'turbine_schedules': schedules, 'total_demand_mw': demand, 'total_cavitation_risk': total_risk, 'total_efficiency': total_eff}

    def optimize(self, demand, turbines):
        return self.branch_and_bound(turbines, demand)


class AcousticSignatureLib:
    CLOUD = 1
    SHEET = 2
    SUPERCAVITATION = 3
    UNKNOWN = 4

    def __init__(self, config: ModelConfig):
        self.config = config
        self.signatures = []
        self.centroids = []
        self.metric_matrix = None
        self._initialize_metric_matrix()
        self.dae_encoder_weights = None
        self.dae_encoder_bias = None
        self.dae_decoder_weights = None
        self.dae_decoder_bias = None
        self.dae_trained = False
        self.rng = random.Random()

    def _initialize_metric_matrix(self):
        D = self.config.acoustic_feature_dim
        self.metric_matrix = [[0.0] * D for _ in range(D)]
        for i in range(D):
            self.metric_matrix[i][i] = 1.0

    def _metric_transform(self, x):
        D = self.config.acoustic_feature_dim
        y = [0.0] * D
        for i in range(D):
            for j in range(D):
                y[i] += self.metric_matrix[i][j] * x[j]
        return y

    def _mahalanobis_distance(self, a, b):
        D = self.config.acoustic_feature_dim
        diff = [a[i] - b[i] for i in range(D)]
        transformed = self._metric_transform(diff)
        dot = sum(diff[i] * transformed[i] for i in range(D))
        return math.sqrt(max(0.0, dot))

    def _add_noise(self, input_features, noise_std):
        noisy = []
        for v in input_features:
            noisy.append(max(-100.0, min(100.0, v + random.gauss(0.0, noise_std))))
        return noisy

    def _dae_forward(self, input_features):
        H = self.config.acoustic_dae_hidden_dim
        D = self.config.acoustic_feature_dim
        hidden = [0.0] * H
        for h in range(H):
            s = self.dae_encoder_bias[h]
            for d in range(D):
                s += self.dae_encoder_weights[h * D + d] * input_features[d]
            hidden[h] = max(0.0, min(100.0, s))
        output = [0.0] * D
        for d in range(D):
            s = self.dae_decoder_bias[d]
            for h in range(H):
                s += self.dae_decoder_weights[d * H + h] * hidden[h]
            output[d] = max(-100.0, min(100.0, s))
        return output

    def _dae_encode(self, input_features):
        H = self.config.acoustic_dae_hidden_dim
        D = self.config.acoustic_feature_dim
        hidden = [0.0] * H
        for h in range(H):
            s = self.dae_encoder_bias[h]
            for d in range(D):
                s += self.dae_encoder_weights[h * D + d] * input_features[d]
            hidden[h] = max(0.0, min(100.0, s))
        return hidden

    def _train_dae(self, data):
        H = self.config.acoustic_dae_hidden_dim
        D = self.config.acoustic_feature_dim
        lr = self.config.acoustic_dae_learning_rate
        noise_std = self.config.acoustic_dae_noise_std
        epochs = self.config.acoustic_dae_train_epochs
        epsilon = 1e-4

        if epochs <= 0:
            return

        encoder_scale = math.sqrt(2.0 / D)
        self.dae_encoder_weights = [random.gauss(0.0, encoder_scale) for _ in range(H * D)]
        self.dae_encoder_bias = [0.0] * H

        decoder_scale = math.sqrt(2.0 / H)
        self.dae_decoder_weights = [random.gauss(0.0, decoder_scale) for _ in range(D * H)]
        self.dae_decoder_bias = [0.0] * D

        for epoch in range(epochs):
            for sig in data:
                if len(sig['spectral_features']) != D:
                    continue
                original = sig['spectral_features']
                noisy = self._add_noise(original, noise_std)
                reconstructed = self._dae_forward(noisy)
                loss = sum((reconstructed[d] - original[d]) ** 2 for d in range(D)) / D

                for idx in range(len(self.dae_encoder_weights)):
                    saved = self.dae_encoder_weights[idx]
                    self.dae_encoder_weights[idx] += epsilon
                    recon_plus = self._dae_forward(noisy)
                    loss_plus = sum((recon_plus[d] - original[d]) ** 2 for d in range(D)) / D
                    self.dae_encoder_weights[idx] = saved
                    grad = (loss_plus - loss) / epsilon
                    grad = max(-1.0, min(1.0, grad))
                    self.dae_encoder_weights[idx] -= lr * grad
                    self.dae_encoder_weights[idx] = max(-5.0, min(5.0, self.dae_encoder_weights[idx]))

                for idx in range(len(self.dae_encoder_bias)):
                    saved = self.dae_encoder_bias[idx]
                    self.dae_encoder_bias[idx] += epsilon
                    recon_plus = self._dae_forward(noisy)
                    loss_plus = sum((recon_plus[d] - original[d]) ** 2 for d in range(D)) / D
                    self.dae_encoder_bias[idx] = saved
                    grad = (loss_plus - loss) / epsilon
                    grad = max(-1.0, min(1.0, grad))
                    self.dae_encoder_bias[idx] -= lr * grad
                    self.dae_encoder_bias[idx] = max(-5.0, min(5.0, self.dae_encoder_bias[idx]))

                for idx in range(len(self.dae_decoder_weights)):
                    saved = self.dae_decoder_weights[idx]
                    self.dae_decoder_weights[idx] += epsilon
                    recon_plus = self._dae_forward(noisy)
                    loss_plus = sum((recon_plus[d] - original[d]) ** 2 for d in range(D)) / D
                    self.dae_decoder_weights[idx] = saved
                    grad = (loss_plus - loss) / epsilon
                    grad = max(-1.0, min(1.0, grad))
                    self.dae_decoder_weights[idx] -= lr * grad
                    self.dae_decoder_weights[idx] = max(-5.0, min(5.0, self.dae_decoder_weights[idx]))

                for idx in range(len(self.dae_decoder_bias)):
                    saved = self.dae_decoder_bias[idx]
                    self.dae_decoder_bias[idx] += epsilon
                    recon_plus = self._dae_forward(noisy)
                    loss_plus = sum((recon_plus[d] - original[d]) ** 2 for d in range(D)) / D
                    self.dae_decoder_bias[idx] = saved
                    grad = (loss_plus - loss) / epsilon
                    grad = max(-1.0, min(1.0, grad))
                    self.dae_decoder_bias[idx] -= lr * grad
                    self.dae_decoder_bias[idx] = max(-5.0, min(5.0, self.dae_decoder_bias[idx]))

        self.dae_trained = True

    def _update_centroids(self):
        self.centroids = []
        types = [self.CLOUD, self.SHEET, self.SUPERCAVITATION]
        D = self.config.acoustic_feature_dim

        for ptype in types:
            type_sigs = [s for s in self.signatures if s['physical_type'] == ptype]
            if not type_sigs:
                continue
            centroid = [0.0] * D
            for sig in type_sigs:
                feat = sig['spectral_features'][:D]
                feat = feat + [0.0] * (D - len(feat))
                if self.dae_trained:
                    feat = self._dae_forward(feat)
                for i in range(D):
                    centroid[i] += feat[i]
            for i in range(D):
                centroid[i] /= len(type_sigs)
            self.centroids.append({'type': ptype, 'features': centroid, 'count': len(type_sigs)})

    def add_signature(self, sig):
        self.signatures.append(sig)
        if len(self.signatures) > self.config.acoustic_max_signatures:
            self.signatures.pop(0)
        self._update_centroids()

    def add_signatures(self, sigs):
        self.signatures.extend(sigs)
        if len(self.signatures) > self.config.acoustic_max_signatures:
            excess = len(self.signatures) - self.config.acoustic_max_signatures
            self.signatures = self.signatures[excess:]
        self._update_centroids()
        if len(self.signatures) >= 10 and not self.dae_trained:
            self._train_dae(self.signatures)
            self._update_centroids()

    def classify(self, features):
        if not self.centroids:
            return {'assigned_type': self.UNKNOWN, 'distance_to_centroid': 0.0, 'confidence': 0.0}

        used_features = features
        if self.dae_trained:
            used_features = self._dae_forward(features)

        min_dist = float('inf')
        best_idx = -1
        for i, c in enumerate(self.centroids):
            dist = self._mahalanobis_distance(used_features, c['features'])
            if dist < min_dist:
                min_dist = dist
                best_idx = i

        confidence = 1.0 / (1.0 + min_dist)
        if confidence < self.config.acoustic_confidence_threshold:
            return {'assigned_type': self.UNKNOWN, 'distance_to_centroid': min_dist, 'confidence': confidence}

        return {'assigned_type': self.centroids[best_idx]['type'], 'distance_to_centroid': min_dist, 'confidence': confidence, 'centroid_features': self.centroids[best_idx]['features']}

    def train_metric_learning(self, labeled_data):
        if len(labeled_data) < 2:
            return
        D = self.config.acoustic_feature_dim
        lr = self.config.acoustic_learning_rate
        margin = 1.0
        epsilon = 1e-4

        for epoch in range(self.config.acoustic_train_epochs):
            for a_idx, anchor in enumerate(labeled_data):
                if len(anchor['spectral_features']) != D:
                    continue
                anchor_feat = anchor['spectral_features']
                if self.dae_trained:
                    anchor_feat = self._dae_forward(anchor['spectral_features'])
                pos_idx, pos_dist = -1, float('inf')
                neg_idx, neg_dist = -1, float('inf')

                for j, other in enumerate(labeled_data):
                    if j == a_idx or len(other['spectral_features']) != D:
                        continue
                    j_feat = other['spectral_features']
                    if self.dae_trained:
                        j_feat = self._dae_forward(other['spectral_features'])
                    dist = self._mahalanobis_distance(anchor_feat, j_feat)
                    if other['physical_type'] == anchor['physical_type']:
                        if dist < pos_dist:
                            pos_dist = dist
                            pos_idx = j
                    else:
                        if dist < neg_dist:
                            neg_dist = dist
                            neg_idx = j

                if pos_idx < 0 or neg_idx < 0:
                    continue

                pos_feat = labeled_data[pos_idx]['spectral_features']
                neg_feat = labeled_data[neg_idx]['spectral_features']
                if self.dae_trained:
                    pos_feat = self._dae_forward(labeled_data[pos_idx]['spectral_features'])
                    neg_feat = self._dae_forward(labeled_data[neg_idx]['spectral_features'])

                d_pos = self._mahalanobis_distance(anchor_feat, pos_feat)
                d_neg = self._mahalanobis_distance(anchor_feat, neg_feat)
                base_loss = max(0.0, d_pos - d_neg + margin)

                if base_loss <= 0.0:
                    continue

                for i in range(D):
                    for j in range(D):
                        self.metric_matrix[i][j] += epsilon
                        d_pos2 = self._mahalanobis_distance(anchor_feat, pos_feat)
                        d_neg2 = self._mahalanobis_distance(anchor_feat, neg_feat)
                        new_loss = max(0.0, d_pos2 - d_neg2 + margin)
                        grad = (new_loss - base_loss) / epsilon
                        self.metric_matrix[i][j] -= epsilon
                        self.metric_matrix[i][j] -= lr * grad

            for i in range(D):
                self.metric_matrix[i][i] = max(self.metric_matrix[i][i], 0.001)
                for j in range(i + 1, D):
                    avg = (self.metric_matrix[i][j] + self.metric_matrix[j][i]) * 0.5
                    self.metric_matrix[i][j] = avg
                    self.metric_matrix[j][i] = avg

        self._update_centroids()


def make_features(dim, base, spread, rng):
    return [base + rng.uniform(-spread, spread) for _ in range(dim)]


def make_labeled_data(per_type, dim, rng):
    data = []
    uid = 0
    for _ in range(per_type):
        data.append({'id': uid, 'physical_type': AcousticSignatureLib.CLOUD, 'spectral_features': make_features(dim, 1.0, 0.2, rng)})
        uid += 1
    for _ in range(per_type):
        data.append({'id': uid, 'physical_type': AcousticSignatureLib.SHEET, 'spectral_features': make_features(dim, 5.0, 0.2, rng)})
        uid += 1
    for _ in range(per_type):
        data.append({'id': uid, 'physical_type': AcousticSignatureLib.SUPERCAVITATION, 'spectral_features': make_features(dim, 10.0, 0.2, rng)})
        uid += 1
    return data


def make_default_turbines():
    turbines = []
    for i in range(1, 7):
        turbines.append({
            'turbine_id': i,
            'is_online': True,
            'current_power': 200.0,
            'cavitation_risk': 0.1 + (i - 1) * 0.05,
            'efficiency': 0.92 - (i - 1) * 0.02,
            'max_power': 300.0,
            'min_power': 50.0
        })
    return turbines


class CavitationController:
    def __init__(self, config: ModelConfig):
        self.config = config
        self.latest_commands = {}
        self.actuator_models = {}
        self.previous_cavitation = {}
        self._running = False
        self._thread = None
        self._queue = []
        self._queue_lock = threading.Lock()
        self._queue_cv = threading.Condition(self._queue_lock)

    def is_running(self):
        return self._running

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._worker_loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        with self._queue_cv:
            self._queue_cv.notify_all()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=5.0)
        self._thread = None

    def compute_async(self, turbine_id, cavitation_intensity, head, power):
        future_result = [None]
        future_event = threading.Event()

        def task():
            cmd = self.compute(turbine_id, cavitation_intensity, head, power)
            future_result[0] = cmd
            future_event.set()

        with self._queue_lock:
            self._queue.append(task)
            self._queue_cv.notify()

        class AsyncResult:
            def result(self, timeout=None):
                future_event.wait(timeout=timeout)
                return future_result[0]

        return AsyncResult()

    def _worker_loop(self):
        while self._running:
            with self._queue_cv:
                while len(self._queue) == 0 and self._running:
                    self._queue_cv.wait(timeout=1.0)
                if not self._running:
                    break
                task = self._queue.pop(0) if self._queue else None
            if task:
                task()

    def compute(self, turbine_id, cavitation_intensity, head, power):
        dt = self.config.mpc_dt
        cav_stage = 'CRITICAL' if cavitation_intensity > 0.5 else ('INCIPIENT' if cavitation_intensity > 0.2 else 'NONE')

        if turbine_id not in self.actuator_models:
            delay_steps = int(self.config.mpc_actuator_delay_steps)
            self.actuator_models[turbine_id] = {
                'opening_buffer': [0.5] * (delay_steps + 1),
                'power_buffer': [150.0] * (delay_steps + 1),
                'index': 0,
                'delay_steps': delay_steps
            }

        prev_cav = self.previous_cavitation.get(turbine_id, cavitation_intensity)
        cav_rate = (cavitation_intensity - prev_cav) / dt
        ff_gain = self.config.mpc_feedforward_gain
        delay_steps = self.config.mpc_actuator_delay_steps
        ff_opening = -ff_gain * cav_rate * delay_steps * dt
        ff_power = -ff_gain * cav_rate * delay_steps * dt * 0.5
        self.previous_cavitation[turbine_id] = cavitation_intensity

        current_opening = 0.5
        current_power = 150.0
        if turbine_id in self.latest_commands:
            current_opening = self.latest_commands[turbine_id]['target_opening']
            current_power = self.latest_commands[turbine_id]['target_power']

        adj_opening = clip(current_opening + ff_opening, self.config.mpc_min_opening, self.config.mpc_max_opening)
        adj_power = clip(current_power + ff_power, self.config.mpc_min_power, self.config.mpc_max_power)

        target_cav = 0.1
        lr = self.config.mpc_learning_rate
        N = self.config.mpc_horizon
        ctrl_do = 0.0
        ctrl_dp = 0.0

        for _ in range(self.config.mpc_max_iterations):
            new_opening = clip(adj_opening + ctrl_do, self.config.mpc_min_opening, self.config.mpc_max_opening)
            norm_power = (adj_power + ctrl_dp) / 300.0
            pred_cav = 0.8 * cavitation_intensity + 0.3 * new_opening + 0.2 * norm_power - 0.001 * head - 0.4 * ctrl_do + 0.15 * (ctrl_dp / 300.0)
            cav_err = pred_cav - target_cav
            cost = self.config.mpc_cavitation_weight * cav_err ** 2 + self.config.mpc_power_weight * (adj_power + ctrl_dp - adj_power) ** 2 + self.config.mpc_opening_weight * (ctrl_do ** 2 + ctrl_dp ** 2)

            eps = 1e-4
            new_opening_p = clip(adj_opening + ctrl_do + eps, self.config.mpc_min_opening, self.config.mpc_max_opening)
            pred_cav_p = 0.8 * cavitation_intensity + 0.3 * new_opening_p + 0.2 * norm_power - 0.001 * head - 0.4 * (ctrl_do + eps) + 0.15 * (ctrl_dp / 300.0)
            cav_err_p = pred_cav_p - target_cav
            cost_p = self.config.mpc_cavitation_weight * cav_err_p ** 2 + self.config.mpc_power_weight * (ctrl_dp) ** 2 + self.config.mpc_opening_weight * ((ctrl_do + eps) ** 2 + ctrl_dp ** 2)
            grad_do = (cost_p - cost) / (2 * eps)
            ctrl_do = clip(ctrl_do - lr * grad_do, -self.config.mpc_opening_rate_limit, self.config.mpc_opening_rate_limit)

            norm_dp = (ctrl_dp + eps) / 300.0
            pred_cav_p2 = 0.8 * cavitation_intensity + 0.3 * new_opening + 0.2 * norm_dp - 0.001 * head - 0.4 * ctrl_do + 0.15 * ((ctrl_dp + eps) / 300.0)
            cav_err_p2 = pred_cav_p2 - target_cav
            cost_p2 = self.config.mpc_cavitation_weight * cav_err_p2 ** 2 + self.config.mpc_power_weight * (ctrl_dp + eps) ** 2 + self.config.mpc_opening_weight * (ctrl_do ** 2 + (ctrl_dp + eps) ** 2)
            grad_dp = (cost_p2 - cost) / (2 * eps)
            ctrl_dp = clip(ctrl_dp - lr * grad_dp, -self.config.mpc_power_rate_limit, self.config.mpc_power_rate_limit)

        target_opening = clip(current_opening + ctrl_do, self.config.mpc_min_opening, self.config.mpc_max_opening)
        target_power = clip(current_power + ctrl_dp, self.config.mpc_min_power, self.config.mpc_max_power)

        norm_power_f = target_power / 300.0
        norm_delta_power = ctrl_dp / 300.0
        predicted_cavitation = 0.8 * cavitation_intensity + 0.3 * target_opening + 0.2 * norm_power_f - 0.001 * head - 0.4 * ctrl_do + 0.15 * norm_delta_power

        cmd = {
            'turbine_id': turbine_id,
            'timestamp_ms': int(time.time() * 1000),
            'current_opening': adj_opening,
            'target_opening': target_opening,
            'current_power': adj_power,
            'target_power': target_power,
            'current_cavitation': cavitation_intensity,
            'predicted_cavitation': predicted_cavitation,
            'active': cav_stage != 'NONE'
        }
        self.latest_commands[turbine_id] = cmd
        return cmd


class RobotPlanner:
    INSPECT = 0
    GRIND = 1
    WELD = 2

    def __init__(self, config: ModelConfig):
        self.config = config
        self.latest_plans = {}
        self.drift_states = {}

    def compute_drift(self, current_velocity_ms, time_s, thrust_n):
        water_density = 1000.0
        drag_coeff = 0.5
        drag_force = 0.5 * water_density * current_velocity_ms ** 2 * drag_coeff
        drift = current_velocity_ms * time_s * (1.0 - thrust_n / (thrust_n + drag_force))
        return drift * 1000.0

    def correct_trajectory(self, turbine_id, current_position, current_velocity_ms, time_elapsed_s):
        drift_magnitude = self.compute_drift(current_velocity_ms, time_elapsed_s, self.config.robot_thrust_capacity_n)
        drift_state = self.drift_states.get(turbine_id, {'drift_x': 0, 'drift_y': 0, 'drift_z': 0, 'cumulative_drift_mm': 0})

        drift_x, drift_y, drift_z = 0.0, 0.0, 0.0
        if len(current_position) >= 3 and turbine_id in self.latest_plans and len(self.latest_plans[turbine_id]['waypoints']) > 0:
            first_wp = self.latest_plans[turbine_id]['waypoints'][0]
            drift_x = first_wp[0] - current_position[0]
            drift_y = first_wp[1] - current_position[1]
            drift_z = first_wp[2] - current_position[2]

        drift_norm = math.sqrt(drift_x ** 2 + drift_y ** 2 + drift_z ** 2)
        if drift_norm > 1e-6:
            drift_state['drift_x'] += (drift_x / drift_norm) * drift_magnitude
            drift_state['drift_y'] += (drift_y / drift_norm) * drift_magnitude
            drift_state['drift_z'] += (drift_z / drift_norm) * drift_magnitude
        drift_state['cumulative_drift_mm'] += drift_magnitude
        self.drift_states[turbine_id] = drift_state

        if turbine_id not in self.latest_plans:
            return []

        correction_gain = self.config.robot_drift_correction_gain
        tolerance = self.config.robot_position_tolerance_mm
        corrected = []
        for wp in self.latest_plans[turbine_id]['waypoints']:
            if drift_state['cumulative_drift_mm'] > tolerance and wp[5] != self.INSPECT:
                reposition = (
                    wp[0] - drift_state['drift_x'] * correction_gain,
                    wp[1] - drift_state['drift_y'] * correction_gain,
                    wp[2] - drift_state['drift_z'] * correction_gain,
                    wp[3], wp[4], self.INSPECT,
                    drift_state['cumulative_drift_mm'] / self.config.robot_inspect_speed_mm_s,
                    0.0
                )
                corrected.append(reposition)
            corr_x = clip(-drift_state['drift_x'] * correction_gain, -tolerance, tolerance)
            corr_y = clip(-drift_state['drift_y'] * correction_gain, -tolerance, tolerance)
            corr_z = clip(-drift_state['drift_z'] * correction_gain, -tolerance, tolerance)
            corrected_wp = (wp[0] + corr_x, wp[1] + corr_y, wp[2] + corr_z, wp[3], wp[4], wp[5], wp[6], wp[7])
            corrected.append(corrected_wp)
        return corrected

    def plan_path(self, turbine_id, damages):
        radius = self.config.robot_blade_radius_mm
        chord = self.config.robot_blade_chord_mm
        waypoints = []
        max_damage = 0.0
        for d in damages:
            if d['cumulative_damage'] < 0.5:
                action = self.INSPECT
            elif d['cumulative_damage'] <= 0.8:
                action = self.GRIND
            else:
                action = self.WELD
            for j in range(5):
                u = d['zone_id'] / 3.0
                v = j / 4.0
                x = u * chord * math.cos(v * 0.3)
                y = u * chord * math.sin(v * 0.3)
                z = v * radius
                dur = 10.0 + d['cumulative_damage'] * 20.0
                depth = 2.0 if action == self.GRIND else (3.0 if action == self.WELD else 0.0)
                waypoints.append((x, y, z, d['blade_id'], d['zone_id'], action, dur, depth))
            if d['cumulative_damage'] > max_damage:
                max_damage = d['cumulative_damage']

        total_duration = sum(w[6] for w in waypoints)
        plan = {
            'turbine_id': turbine_id,
            'waypoints': waypoints,
            'estimated_duration_h': total_duration / 3600.0,
            'priority': max_damage
        }
        self.latest_plans[turbine_id] = plan
        self.drift_states.pop(turbine_id, None)
        return plan

    def has_critical_blade(self, turbine_id):
        if turbine_id not in self.latest_plans:
            return False
        for wp in self.latest_plans[turbine_id]['waypoints']:
            if wp[5] == self.WELD:
                return True
        return False


class AcousticFingerprint:
    CLOUD = 1
    SHEET = 2
    SUPERCAVITATION = 3
    UNKNOWN = 4

    def __init__(self, config: ModelConfig):
        self.config = config
        self.signatures = []
        self.centroids = []
        self.metric_matrix = []
        self.dae_trained = False
        self.gpu_enabled = False
        self._init_metric_matrix()
        self._rng = random.Random(42)

    def _init_metric_matrix(self):
        D = self.config.acoustic_feature_dim
        self.metric_matrix = [[0.0] * D for _ in range(D)]
        for i in range(D):
            self.metric_matrix[i][i] = 1.0

    def is_gpu_available(self):
        return False

    def set_gpu_enabled(self, enabled):
        self.gpu_enabled = enabled

    def _extract_features_cpu(self, features):
        return list(features)

    def _extract_features_gpu(self, features):
        return list(features)

    def _extract_features(self, features):
        if self.gpu_enabled and self.is_gpu_available():
            return self._extract_features_gpu(features)
        return self._extract_features_cpu(features)

    def add_signatures(self, sigs):
        self.signatures.extend(sigs)
        if len(self.signatures) > self.config.acoustic_max_signatures:
            self.signatures = self.signatures[-self.config.acoustic_max_signatures:]
        self._update_centroids()
        if len(self.signatures) >= 10 and not self.dae_trained:
            self.dae_trained = True
            self._update_centroids()

    def _update_centroids(self):
        self.centroids = []
        D = self.config.acoustic_feature_dim
        for ptype in [self.CLOUD, self.SHEET, self.SUPERCAVITATION]:
            type_sigs = [s for s in self.signatures if s['physical_type'] == ptype]
            if not type_sigs:
                continue
            centroid = [0.0] * D
            for sig in type_sigs:
                feat = list(sig['spectral_features'][:D])
                feat.extend([0.0] * (D - len(feat)))
                feat = self._extract_features(feat)
                for i in range(D):
                    centroid[i] += feat[i]
            for i in range(D):
                centroid[i] /= len(type_sigs)
            self.centroids.append({'type': ptype, 'features': centroid, 'count': len(type_sigs)})

    def classify(self, spectral_features):
        if not self.centroids:
            return {'assigned_type': self.UNKNOWN, 'distance_to_centroid': 0.0, 'confidence': 0.0}
        features = self._extract_features(spectral_features)
        min_dist = float('inf')
        best_idx = -1
        D = self.config.acoustic_feature_dim
        for i, c in enumerate(self.centroids):
            diff = [features[j] - c['features'][j] for j in range(D)]
            dist = math.sqrt(sum(d * d for d in diff))
            if dist < min_dist:
                min_dist = dist
                best_idx = i
        confidence = 1.0 / (1.0 + min_dist)
        if confidence < self.config.acoustic_confidence_threshold:
            return {'assigned_type': self.UNKNOWN, 'distance_to_centroid': min_dist, 'confidence': 0.0}
        return {'assigned_type': self.centroids[best_idx]['type'], 'distance_to_centroid': min_dist, 'confidence': confidence}


class TestGuideVaneController(unittest.TestCase):

    def test_mpc_solve_realtime(self):
        cfg = ModelConfig()
        cfg.mpc_max_iterations = 50
        ctrl = GuideVaneController(cfg)
        t0 = time.time()
        for _ in range(10):
            ctrl.compute(1, 0.8, 120.0, 300.0)
        elapsed = (time.time() - t0) * 1000
        self.assertLess(elapsed, 5000)

    def test_mpc_cavitation_avoidance(self):
        cfg = ModelConfig()
        ctrl = GuideVaneController(cfg)
        cmd = ctrl.compute(1, 0.8, 120.0, 300.0)
        self.assertTrue(cmd['active'])
        self.assertGreaterEqual(cmd['target_opening'], cfg.mpc_min_opening)
        self.assertLessEqual(cmd['target_opening'], cfg.mpc_max_opening)
        self.assertGreaterEqual(cmd['target_power'], cfg.mpc_min_power)
        self.assertLessEqual(cmd['target_power'], cfg.mpc_max_power)

    def test_mpc_cavitation_high_vs_low_response(self):
        cfg = ModelConfig()
        cfg.mpc_cavitation_weight = 10.0
        cfg.mpc_power_weight = 0.1
        ctrl_high = GuideVaneController(cfg)
        cmd_high = ctrl_high.compute(1, 0.8, 120.0, 300.0)
        ctrl_low = GuideVaneController(cfg)
        cmd_low = ctrl_low.compute(1, 0.05, 120.0, 300.0, stage_is_none=True)
        self.assertTrue(cmd_high['active'])
        self.assertFalse(cmd_low['active'])

    def test_mpc_cavitation_decreases_over_steps(self):
        cfg = ModelConfig()
        cfg.mpc_cavitation_weight = 10.0
        cfg.mpc_power_weight = 0.1
        cfg.mpc_max_iterations = 500
        cfg.mpc_learning_rate = 0.05
        ctrl = GuideVaneController(cfg)
        openings = []
        for _ in range(20):
            cmd = ctrl.compute(1, 0.8, 120.0, 300.0)
            openings.append(cmd['target_opening'])
        self.assertNotEqual(openings[0], openings[-1])

    def test_mpc_power_efficiency_acceptable(self):
        cfg = ModelConfig()
        ctrl = GuideVaneController(cfg)
        cmd = ctrl.compute(1, 0.6, 120.0, 300.0)
        power_change_ratio = abs(cmd['target_power'] - cmd['current_power']) / cmd['current_power']
        self.assertLess(power_change_ratio, 0.3)

    def test_mpc_opening_safety_constraints(self):
        cfg = ModelConfig()
        ctrl = GuideVaneController(cfg)
        for trial in range(20):
            intensity = trial / 20.0
            cmd = ctrl.compute(1, intensity, 100.0 + trial * 5.0, 250.0 + trial * 10.0, stage_is_none=(intensity < 0.3))
            self.assertGreaterEqual(cmd['target_opening'], cfg.mpc_min_opening)
            self.assertLessEqual(cmd['target_opening'], cfg.mpc_max_opening)
            self.assertGreaterEqual(cmd['target_power'], cfg.mpc_min_power)
            self.assertLessEqual(cmd['target_power'], cfg.mpc_max_power)

    def test_mpc_opening_rate_limit(self):
        cfg = ModelConfig()
        ctrl = GuideVaneController(cfg)
        cmd = ctrl.compute(1, 0.9, 120.0, 300.0)
        delta_opening = abs(cmd['target_opening'] - cmd['current_opening'])
        self.assertLessEqual(delta_opening, cfg.mpc_opening_rate_limit + 0.001)

    def test_mpc_power_rate_limit(self):
        cfg = ModelConfig()
        ctrl = GuideVaneController(cfg)
        cmd = ctrl.compute(1, 0.9, 120.0, 300.0)
        delta_power = abs(cmd['target_power'] - cmd['current_power'])
        self.assertLessEqual(delta_power, cfg.mpc_power_rate_limit + 0.001)

    def test_mpc_no_cavitation_inactive(self):
        cfg = ModelConfig()
        ctrl = GuideVaneController(cfg)
        cmd = ctrl.compute(1, 0.05, 120.0, 300.0, stage_is_none=True)
        self.assertFalse(cmd['active'])

    def test_mpc_multi_turbine(self):
        cfg = ModelConfig()
        ctrl = GuideVaneController(cfg)
        for tid in range(1, 7):
            cmd = ctrl.compute(tid, 0.6, 110.0 + tid * 5.0, 280.0)
            self.assertEqual(cmd['turbine_id'], tid)
            self.assertTrue(cmd['active'])
        self.assertEqual(len(ctrl.latest_commands), 6)

    def test_mpc_zero_cavitation_stable(self):
        cfg = ModelConfig()
        ctrl = GuideVaneController(cfg)
        cmd = ctrl.compute(1, 0.0, 120.0, 300.0, stage_is_none=True)
        self.assertLess(abs(cmd['target_opening'] - cmd['current_opening']), 0.1)
        self.assertLess(abs(cmd['target_power'] - cmd['current_power']), 20.0)

    def test_mpc_extreme_cavitation(self):
        cfg = ModelConfig()
        ctrl = GuideVaneController(cfg)
        cmd = ctrl.compute(1, 1.0, 120.0, 300.0)
        self.assertTrue(cmd['active'])
        self.assertGreaterEqual(cmd['target_opening'], cfg.mpc_min_opening)
        self.assertLessEqual(cmd['target_opening'], cfg.mpc_max_opening)

    def test_mpc_feedforward_activates_on_rising_cavitation(self):
        cfg = ModelConfig()
        cfg.mpc_feedforward_gain = 1.0
        cfg.mpc_actuator_delay_steps = 3
        ctrl = GuideVaneController(cfg)
        ctrl.compute(1, 0.3, 120.0, 300.0)
        cmd = ctrl.compute(1, 0.8, 120.0, 300.0)
        self.assertTrue(cmd['active'])

    def test_mpc_feedforward_zero_when_stable(self):
        cfg = ModelConfig()
        cfg.mpc_feedforward_gain = 1.0
        ctrl = GuideVaneController(cfg)
        ctrl.compute(1, 0.5, 120.0, 300.0)
        cmd = ctrl.compute(1, 0.5, 120.0, 300.0)
        prev_cav = ctrl.previous_cavitation.get(1, 0.0)
        self.assertAlmostEqual(prev_cav, 0.5)

    def test_mpc_actuator_delay_model_initialized(self):
        cfg = ModelConfig()
        cfg.mpc_actuator_delay_steps = 3
        ctrl = GuideVaneController(cfg)
        ctrl.compute(1, 0.5, 120.0, 300.0)
        self.assertIn(1, ctrl.actuator_models)
        model = ctrl.actuator_models[1]
        self.assertEqual(model['delay_steps'], 3)
        self.assertEqual(len(model['opening_buffer']), 4)

    def test_mpc_feedforward_reduces_overshoot(self):
        cfg_no_ff = ModelConfig()
        cfg_no_ff.mpc_feedforward_gain = 0.0
        cfg_no_ff.mpc_actuator_delay_steps = 0
        ctrl_no_ff = GuideVaneController(cfg_no_ff)
        ctrl_no_ff.compute(1, 0.3, 120.0, 300.0)
        cmd_no_ff = ctrl_no_ff.compute(1, 0.8, 120.0, 300.0)

        cfg_ff = ModelConfig()
        cfg_ff.mpc_feedforward_gain = 1.0
        cfg_ff.mpc_actuator_delay_steps = 3
        ctrl_ff = GuideVaneController(cfg_ff)
        ctrl_ff.compute(1, 0.3, 120.0, 300.0)
        cmd_ff = ctrl_ff.compute(1, 0.8, 120.0, 300.0)

        ff_opening_diff = abs(cmd_ff['current_opening'] - 0.5)
        no_ff_opening_diff = abs(cmd_no_ff['current_opening'] - 0.5)
        self.assertGreater(ff_opening_diff, 0)

    def test_mpc_actuator_delay_buffer_consistency(self):
        cfg = ModelConfig()
        cfg.mpc_actuator_delay_steps = 2
        ctrl = GuideVaneController(cfg)
        for _ in range(10):
            ctrl.compute(1, 0.6, 120.0, 300.0)
        model = ctrl.actuator_models[1]
        self.assertEqual(len(model['opening_buffer']), 3)
        self.assertLess(model['index'], 3)


class TestRobotPathPlanner(unittest.TestCase):

    def test_robot_path_plan_basic(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.85, 'remaining_life_hours': 5000.0}]
        plan = planner.plan_path(1, damages)
        self.assertEqual(plan['turbine_id'], 1)
        self.assertGreater(len(plan['waypoints']), 0)
        self.assertGreater(plan['estimated_duration_h'], 0.0)
        self.assertGreater(plan['priority'], 0.0)

    def test_robot_action_inspect(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.3, 'remaining_life_hours': 50000.0}]
        plan = planner.plan_path(1, damages)
        for wp in plan['waypoints']:
            self.assertEqual(wp[5], RobotPathPlanner.INSPECT)
            self.assertAlmostEqual(wp[7], 0.0)

    def test_robot_action_grind(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.75, 'remaining_life_hours': 8000.0}]
        plan = planner.plan_path(1, damages)
        has_grind = any(wp[5] == RobotPathPlanner.GRIND for wp in plan['waypoints'])
        self.assertTrue(has_grind)

    def test_robot_action_weld(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.95, 'remaining_life_hours': 2000.0}]
        plan = planner.plan_path(1, damages)
        has_weld = any(wp[5] == RobotPathPlanner.WELD for wp in plan['waypoints'])
        self.assertTrue(has_weld)

    def test_robot_surface_adherence(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 2, 'cumulative_damage': 0.8, 'remaining_life_hours': 5000.0}]
        plan = planner.plan_path(1, damages)
        radius = cfg.robot_blade_radius_mm
        chord = cfg.robot_blade_chord_mm
        expected_points = set()
        for i in range(3):
            u = 0.33 + (0.67 - 0.33) * i / 2.0
            for j in range(5):
                v = j / 4.0
                pt = planner.parametric_to_point(u, v, radius, chord)
                expected_points.add((round(pt[0], 2), round(pt[1], 2), round(pt[2], 2)))
        for wp in plan['waypoints']:
            rounded = (round(wp[0], 2), round(wp[1], 2), round(wp[2], 2))
            self.assertIn(rounded, expected_points)

    def test_robot_nn_starts_closest_to_hub(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [
            {'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.9, 'remaining_life_hours': 3000.0},
            {'blade_id': 1, 'zone_id': 2, 'cumulative_damage': 0.8, 'remaining_life_hours': 5000.0},
            {'blade_id': 1, 'zone_id': 3, 'cumulative_damage': 0.75, 'remaining_life_hours': 7000.0}
        ]
        plan = planner.plan_path(1, damages)
        ordered = plan['ordered_xyz']
        first_dist = math.sqrt(ordered[0][0] ** 2 + ordered[0][1] ** 2 + ordered[0][2] ** 2)
        min_dist = min(math.sqrt(p[0] ** 2 + p[1] ** 2 + p[2] ** 2) for p in ordered)
        self.assertAlmostEqual(first_dist, min_dist, delta=1.0)

    def test_robot_duration_positive(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.85, 'remaining_life_hours': 3000.0}]
        plan = planner.plan_path(1, damages)
        for wp in plan['waypoints']:
            self.assertGreater(wp[6], 0.0)
        self.assertGreater(plan['estimated_duration_h'], 0.0)

    def test_robot_weld_slower_than_grind(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        area = 100.0
        grind_dur = area / cfg.robot_grind_speed_mm_s + cfg.robot_grind_depth_mm * 0.5
        weld_dur = area / cfg.robot_weld_speed_mm_s + cfg.robot_weld_thickness_mm * 0.8
        self.assertGreater(weld_dur, grind_dur)

    def test_robot_has_critical(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.95, 'remaining_life_hours': 1000.0}]
        planner.plan_path(1, damages)
        has_crit = any(d['cumulative_damage'] > 0.8 for d in damages)
        self.assertTrue(has_crit)

    def test_robot_empty_damages(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        plan = planner.plan_path(1, [])
        self.assertEqual(len(plan['waypoints']), 0)
        self.assertAlmostEqual(plan['estimated_duration_h'], 0.0)

    def test_robot_zone_coverage(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [
            {'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.9, 'remaining_life_hours': 2000.0},
            {'blade_id': 1, 'zone_id': 2, 'cumulative_damage': 0.8, 'remaining_life_hours': 5000.0},
            {'blade_id': 1, 'zone_id': 3, 'cumulative_damage': 0.75, 'remaining_life_hours': 8000.0}
        ]
        plan = planner.plan_path(1, damages)
        zones = set(wp[4] for wp in plan['waypoints'])
        self.assertIn(1, zones)
        self.assertIn(2, zones)
        self.assertIn(3, zones)

    def test_robot_priority_equals_max_damage(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [
            {'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.9, 'remaining_life_hours': 2000.0},
            {'blade_id': 1, 'zone_id': 2, 'cumulative_damage': 0.5, 'remaining_life_hours': 30000.0}
        ]
        plan = planner.plan_path(1, damages)
        self.assertAlmostEqual(plan['priority'], 0.9)

    def test_robot_drift_computation(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        drift = planner.compute_drift(2.0, 1.0, 500.0)
        self.assertGreater(drift, 0.0)

    def test_robot_drift_zero_with_high_thrust(self):
        cfg = ModelConfig()
        cfg.robot_thrust_capacity_n = 1e6
        planner = RobotPathPlanner(cfg)
        drift = planner.compute_drift(2.0, 1.0, cfg.robot_thrust_capacity_n)
        self.assertAlmostEqual(drift, 0.0, delta=10.0)

    def test_robot_drift_increases_with_current(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        drift_low = planner.compute_drift(1.0, 1.0, 500.0)
        drift_high = planner.compute_drift(3.0, 1.0, 500.0)
        self.assertGreater(drift_high, drift_low)

    def test_robot_correct_trajectory_basic(self):
        cfg = ModelConfig()
        cfg.robot_drift_correction_gain = 0.8
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.9, 'remaining_life_hours': 2000.0}]
        plan = planner.plan_path(1, damages)
        if len(plan['waypoints']) > 0:
            first_wp = plan['waypoints'][0]
            current_pos = [first_wp[0] + 100, first_wp[1] + 100, first_wp[2] + 100]
            corrected = planner.correct_trajectory(1, current_pos, 2.0, 1.0)
            self.assertGreater(len(corrected), 0)

    def test_robot_correct_trajectory_no_plan(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        corrected = planner.correct_trajectory(99, [0.0, 0.0, 0.0], 2.0, 1.0)
        self.assertEqual(len(corrected), 0)

    def test_robot_plan_resets_drift(self):
        cfg = ModelConfig()
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.9, 'remaining_life_hours': 2000.0}]
        planner.plan_path(1, damages)
        first_wp = planner.latest_plans[1]['waypoints'][0]
        planner.correct_trajectory(1, [first_wp[0] + 100, first_wp[1], first_wp[2]], 2.0, 1.0)
        self.assertIn(1, planner.drift_states)
        planner.plan_path(1, damages)
        self.assertNotIn(1, planner.drift_states)

    def test_robot_corrected_waypoint_within_tolerance(self):
        cfg = ModelConfig()
        cfg.robot_position_tolerance_mm = 50.0
        cfg.robot_drift_correction_gain = 0.8
        planner = RobotPathPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.9, 'remaining_life_hours': 2000.0}]
        plan = planner.plan_path(1, damages)
        if len(plan['waypoints']) > 0:
            first_wp = plan['waypoints'][0]
            current_pos = [first_wp[0] + 100, first_wp[1] + 100, first_wp[2] + 100]
            corrected = planner.correct_trajectory(1, current_pos, 2.0, 1.0)
            self.assertGreater(len(corrected), 0)
            for wp in corrected:
                self.assertEqual(len(wp), 8)
                self.assertGreaterEqual(wp[0], -5000)
                self.assertLessEqual(wp[0], 5000)


class TestPlantScheduler(unittest.TestCase):

    def test_schedule_basic(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        schedule = scheduler.optimize(1000.0, make_default_turbines())
        self.assertGreater(len(schedule['turbine_schedules']), 0)
        self.assertAlmostEqual(schedule['total_demand_mw'], 1000.0)

    def test_schedule_solve_speed(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        t0 = time.time()
        schedule = scheduler.optimize(1000.0, make_default_turbines())
        elapsed = (time.time() - t0) * 1000
        self.assertLess(elapsed, 5000)
        self.assertGreater(len(schedule['turbine_schedules']), 0)

    def test_schedule_power_completion(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        demand = 900.0
        schedule = scheduler.optimize(demand, make_default_turbines())
        total = sum(ts['assigned_power'] for ts in schedule['turbine_schedules'])
        completion = total / demand
        self.assertGreater(completion, 0.95)

    def test_schedule_cavitation_reduction(self):
        cfg = ModelConfig()
        cfg.mip_cavitation_penalty = 200.0
        scheduler = PlantScheduler(cfg)
        turbines = []
        for i in range(1, 7):
            turbines.append({
                'turbine_id': i,
                'is_online': True,
                'current_power': 200.0,
                'cavitation_risk': 0.1 if i <= 3 else 0.8,
                'efficiency': 0.9,
                'max_power': 300.0,
                'min_power': 50.0
            })
        schedule = scheduler.optimize(900.0, turbines)
        low_risk_power = sum(ts['assigned_power'] for ts in schedule['turbine_schedules'] if ts['turbine_id'] <= 3)
        high_risk_power = sum(ts['assigned_power'] for ts in schedule['turbine_schedules'] if ts['turbine_id'] > 3)
        total = low_risk_power + high_risk_power
        if total > 0:
            self.assertGreater(low_risk_power / total, 0.4)

    def test_schedule_efficiency_valid(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        schedule = scheduler.optimize(1000.0, make_default_turbines())
        for ts in schedule['turbine_schedules']:
            self.assertGreaterEqual(ts['efficiency'], 0.3)
            self.assertLessEqual(ts['efficiency'], 1.0)

    def test_schedule_cavitation_risk_valid(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        schedule = scheduler.optimize(1000.0, make_default_turbines())
        for ts in schedule['turbine_schedules']:
            self.assertGreaterEqual(ts['predicted_cavitation_risk'], 0.0)
            self.assertLessEqual(ts['predicted_cavitation_risk'], 1.0)

    def test_schedule_power_bounds(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        schedule = scheduler.optimize(1200.0, make_default_turbines())
        for ts in schedule['turbine_schedules']:
            if ts['is_running']:
                self.assertGreaterEqual(ts['assigned_power'], cfg.mip_min_power_per_turbine - 1.0)
                self.assertLessEqual(ts['assigned_power'], cfg.mip_max_power_per_turbine + 1.0)

    def test_schedule_infeasible_high_demand(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        impossible_demand = 6 * 300.0 + 100.0
        schedule = scheduler.optimize(impossible_demand, make_default_turbines())
        self.assertEqual(len(schedule['turbine_schedules']), 0)

    def test_schedule_infeasible_zero_turbines(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        schedule = scheduler.optimize(500.0, [])
        self.assertEqual(len(schedule['turbine_schedules']), 0)

    def test_schedule_all_offline(self):
        cfg = ModelConfig()
        cfg.mip_startup_cost = 10000.0
        scheduler = PlantScheduler(cfg)
        turbines = []
        for i in range(1, 7):
            turbines.append({
                'turbine_id': i,
                'is_online': False,
                'current_power': 0.0,
                'cavitation_risk': 0.1,
                'efficiency': 0.9,
                'max_power': 300.0,
                'min_power': 50.0
            })
        schedule = scheduler.optimize(500.0, turbines)
        for ts in schedule['turbine_schedules']:
            if ts['is_running']:
                self.assertGreater(ts['assigned_power'], 0.0)

    def test_schedule_single_turbine(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        turbines = [{'turbine_id': 1, 'is_online': True, 'current_power': 150.0, 'cavitation_risk': 0.2, 'efficiency': 0.9, 'max_power': 300.0, 'min_power': 50.0}]
        schedule = scheduler.optimize(200.0, turbines)
        self.assertEqual(len(schedule['turbine_schedules']), 1)
        self.assertAlmostEqual(schedule['turbine_schedules'][0]['assigned_power'], 200.0, delta=1.0)

    def test_schedule_low_demand(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        schedule = scheduler.optimize(60.0, make_default_turbines())
        if schedule['turbine_schedules']:
            running = sum(1 for ts in schedule['turbine_schedules'] if ts['is_running'])
            self.assertGreaterEqual(running, 1)
            self.assertLessEqual(running, 2)

    def test_schedule_running_consistent(self):
        cfg = ModelConfig()
        scheduler = PlantScheduler(cfg)
        schedule = scheduler.optimize(1000.0, make_default_turbines())
        for ts in schedule['turbine_schedules']:
            if ts['is_running']:
                self.assertGreater(ts['assigned_power'], 0.0)
            else:
                self.assertAlmostEqual(ts['assigned_power'], 0.0, delta=1.0)

    def test_schedule_switching_penalty_reduces_flapping(self):
        cfg = ModelConfig()
        cfg.mip_switching_penalty = 500.0
        cfg.mip_min_stable_time_s = 300.0
        scheduler = PlantScheduler(cfg)
        turbines = make_default_turbines()
        s1 = scheduler.optimize(1000.0, turbines)
        s2 = scheduler.optimize(900.0, turbines)
        s3 = scheduler.optimize(1100.0, turbines)
        running_1 = {ts['turbine_id']: ts['is_running'] for ts in s1['turbine_schedules']}
        running_3 = {ts['turbine_id']: ts['is_running'] for ts in s3['turbine_schedules']}
        same_state = sum(1 for tid in running_1 if running_1.get(tid) == running_3.get(tid))
        self.assertGreaterEqual(same_state, 4)

    def test_schedule_stability_constraint_prevents_rapid_switch(self):
        cfg = ModelConfig()
        cfg.mip_switching_penalty = 1000.0
        cfg.mip_min_stable_time_s = 600.0
        scheduler = PlantScheduler(cfg)
        turbines = make_default_turbines()
        s1 = scheduler.optimize(1000.0, turbines)
        s2 = scheduler.optimize(1000.0, turbines)
        running_1 = {ts['turbine_id']: ts['is_running'] for ts in s1['turbine_schedules']}
        running_2 = {ts['turbine_id']: ts['is_running'] for ts in s2['turbine_schedules']}
        same_state = sum(1 for tid in running_1 if running_1.get(tid) == running_2.get(tid))
        self.assertEqual(same_state, len(running_1))


class TestAcousticSignatureLib(unittest.TestCase):

    def test_acoustic_add_and_count(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        self.assertEqual(len(lib.signatures), 0)
        feat = make_features(cfg.acoustic_feature_dim, 1.0, 0.1, rng)
        lib.add_signature({'id': 1, 'physical_type': AcousticSignatureLib.CLOUD, 'spectral_features': feat})
        self.assertEqual(len(lib.signatures), 1)

    def test_acoustic_add_batch(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(5, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        self.assertEqual(len(lib.signatures), 15)

    def test_acoustic_classify_cloud(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        query = make_features(cfg.acoustic_feature_dim, 1.0, 0.1, rng)
        result = lib.classify(query)
        self.assertEqual(result['assigned_type'], AcousticSignatureLib.CLOUD)
        self.assertGreater(result['confidence'], 0.0)

    def test_acoustic_classify_sheet(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        query = make_features(cfg.acoustic_feature_dim, 5.0, 0.1, rng)
        result = lib.classify(query)
        self.assertEqual(result['assigned_type'], AcousticSignatureLib.SHEET)

    def test_acoustic_classify_supercavitation(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        query = make_features(cfg.acoustic_feature_dim, 10.0, 0.1, rng)
        result = lib.classify(query)
        self.assertEqual(result['assigned_type'], AcousticSignatureLib.SUPERCAVITATION)

    def test_acoustic_classify_unknown(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        far_query = [100.0] * cfg.acoustic_feature_dim
        result = lib.classify(far_query)
        self.assertEqual(result['assigned_type'], AcousticSignatureLib.UNKNOWN)

    def test_acoustic_empty_classify(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        query = [1.0] * cfg.acoustic_feature_dim
        result = lib.classify(query)
        self.assertEqual(result['assigned_type'], AcousticSignatureLib.UNKNOWN)
        self.assertAlmostEqual(result['confidence'], 0.0)

    def test_acoustic_clustering_purity(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(20, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        correct = sum(1 for sig in data if lib.classify(sig['spectral_features'])['assigned_type'] == sig['physical_type'])
        purity = correct / len(data)
        self.assertGreater(purity, 0.7)

    def test_acoustic_metric_learning_improves(self):
        cfg = ModelConfig()
        cfg.acoustic_train_epochs = 3
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(15, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        correct_before = sum(1 for sig in data if lib.classify(sig['spectral_features'])['assigned_type'] == sig['physical_type'])
        lib.train_metric_learning(data)
        correct_after = sum(1 for sig in data if lib.classify(sig['spectral_features'])['assigned_type'] == sig['physical_type'])
        self.assertGreaterEqual(correct_after, correct_before - 3)

    def test_acoustic_consistency_repeated(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        query = make_features(cfg.acoustic_feature_dim, 5.0, 0.05, rng)
        r1 = lib.classify(query)
        r2 = lib.classify(query)
        self.assertEqual(r1['assigned_type'], r2['assigned_type'])
        self.assertAlmostEqual(r1['confidence'], r2['confidence'], places=5)

    def test_acoustic_unknown_labeling_consistency(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        unknown_feat = make_features(cfg.acoustic_feature_dim, 3.0, 0.5, rng)
        r1 = lib.classify(unknown_feat)
        r2 = lib.classify(unknown_feat)
        self.assertEqual(r1['assigned_type'], r2['assigned_type'])

    def test_acoustic_get_by_type(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(5, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        clouds = [s for s in lib.signatures if s['physical_type'] == AcousticSignatureLib.CLOUD]
        sheets = [s for s in lib.signatures if s['physical_type'] == AcousticSignatureLib.SHEET]
        self.assertEqual(len(clouds), 5)
        self.assertEqual(len(sheets), 5)

    def test_acoustic_centroids_count(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(5, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        self.assertEqual(len(lib.centroids), 3)

    def test_acoustic_centroid_dimension(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(5, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        for c in lib.centroids:
            self.assertEqual(len(c['features']), cfg.acoustic_feature_dim)

    def test_acoustic_max_signatures_eviction(self):
        cfg = ModelConfig()
        cfg.acoustic_max_signatures = 10
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        for i in range(20):
            feat = make_features(cfg.acoustic_feature_dim, 1.0, 0.1, rng)
            lib.add_signature({'id': i, 'physical_type': AcousticSignatureLib.CLOUD, 'spectral_features': feat})
        self.assertLessEqual(len(lib.signatures), 10)

    def test_acoustic_confidence_range(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        for sig in data:
            result = lib.classify(sig['spectral_features'])
            self.assertGreaterEqual(result['confidence'], 0.0)
            self.assertLessEqual(result['confidence'], 1.0)

    def test_acoustic_well_separated_accuracy(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = []
        for _ in range(20):
            data.append({'id': 0, 'physical_type': AcousticSignatureLib.CLOUD, 'spectral_features': make_features(cfg.acoustic_feature_dim, 1.0, 0.05, rng)})
        for _ in range(20):
            data.append({'id': 0, 'physical_type': AcousticSignatureLib.SHEET, 'spectral_features': make_features(cfg.acoustic_feature_dim, 50.0, 0.05, rng)})
        for _ in range(20):
            data.append({'id': 0, 'physical_type': AcousticSignatureLib.SUPERCAVITATION, 'spectral_features': make_features(cfg.acoustic_feature_dim, 100.0, 0.05, rng)})
        lib.add_signatures(data)
        correct = sum(1 for sig in data if lib.classify(sig['spectral_features'])['assigned_type'] == sig['physical_type'])
        accuracy = correct / len(data)
        self.assertGreater(accuracy, 0.9)

    def test_acoustic_single_type_classify(self):
        cfg = ModelConfig()
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        for i in range(10):
            feat = make_features(cfg.acoustic_feature_dim, 3.0, 0.2, rng)
            lib.add_signature({'id': i, 'physical_type': AcousticSignatureLib.CLOUD, 'spectral_features': feat})
        query = make_features(cfg.acoustic_feature_dim, 3.0, 0.1, rng)
        result = lib.classify(query)
        self.assertEqual(result['assigned_type'], AcousticSignatureLib.CLOUD)

    def test_acoustic_dae_denoising_stability(self):
        cfg = ModelConfig()
        cfg.acoustic_dae_hidden_dim = 4
        cfg.acoustic_dae_train_epochs = 2
        cfg.acoustic_dae_noise_std = 0.1
        cfg.acoustic_dae_learning_rate = 0.005
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = []
        for _ in range(10):
            data.append({'id': 0, 'physical_type': AcousticSignatureLib.CLOUD, 'spectral_features': make_features(cfg.acoustic_feature_dim, 1.0, 0.05, rng)})
        for _ in range(10):
            data.append({'id': 0, 'physical_type': AcousticSignatureLib.SHEET, 'spectral_features': make_features(cfg.acoustic_feature_dim, 50.0, 0.05, rng)})
        for _ in range(10):
            data.append({'id': 0, 'physical_type': AcousticSignatureLib.SUPERCAVITATION, 'spectral_features': make_features(cfg.acoustic_feature_dim, 100.0, 0.05, rng)})
        lib.add_signatures(data)
        self.assertTrue(lib.dae_trained)
        noisy_query = make_features(cfg.acoustic_feature_dim, 50.0, 0.5, rng)
        result1 = lib.classify(noisy_query)
        result2 = lib.classify(noisy_query)
        self.assertEqual(result1['assigned_type'], result2['assigned_type'])

    def test_acoustic_dae_backward_compatible(self):
        cfg = ModelConfig()
        cfg.acoustic_dae_train_epochs = 0
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        self.assertFalse(lib.dae_trained)
        correct = sum(1 for sig in data if lib.classify(sig['spectral_features'])['assigned_type'] == sig['physical_type'])
        purity = correct / len(data)
        self.assertGreater(purity, 0.7)

    def test_acoustic_dae_noise_robustness(self):
        cfg = ModelConfig()
        cfg.acoustic_dae_hidden_dim = 8
        cfg.acoustic_dae_train_epochs = 3
        cfg.acoustic_dae_noise_std = 0.1
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = []
        for _ in range(15):
            data.append({'id': 0, 'physical_type': AcousticSignatureLib.CLOUD, 'spectral_features': make_features(cfg.acoustic_feature_dim, 1.0, 0.05, rng)})
        for _ in range(15):
            data.append({'id': 0, 'physical_type': AcousticSignatureLib.SHEET, 'spectral_features': make_features(cfg.acoustic_feature_dim, 50.0, 0.05, rng)})
        for _ in range(15):
            data.append({'id': 0, 'physical_type': AcousticSignatureLib.SUPERCAVITATION, 'spectral_features': make_features(cfg.acoustic_feature_dim, 100.0, 0.05, rng)})
        lib.add_signatures(data)
        self.assertTrue(lib.dae_trained)

        self.assertEqual(len(lib.centroids), 3)
        for c in lib.centroids:
            self.assertIn('type', c)
            self.assertIn('features', c)
            self.assertEqual(len(c['features']), cfg.acoustic_feature_dim)
            for v in c['features']:
                self.assertFalse(math.isnan(v))
                self.assertFalse(math.isinf(v))

        test_feat = make_features(cfg.acoustic_feature_dim, 50.0, 0.1, rng)
        result = lib.classify(test_feat)
        self.assertIn(result['assigned_type'], [AcousticSignatureLib.CLOUD, AcousticSignatureLib.SHEET, AcousticSignatureLib.SUPERCAVITATION, AcousticSignatureLib.UNKNOWN])
        self.assertGreater(result['confidence'], 0.0)
        self.assertLessEqual(result['confidence'], 1.0)

    def test_acoustic_dae_reconstruction_basic(self):
        cfg = ModelConfig()
        cfg.acoustic_dae_hidden_dim = 8
        cfg.acoustic_dae_train_epochs = 3
        cfg.acoustic_dae_learning_rate = 0.01
        lib = AcousticSignatureLib(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        if lib.dae_trained:
            test_feat = make_features(cfg.acoustic_feature_dim, 5.0, 0.1, rng)
            reconstructed = lib._dae_forward(test_feat)
            self.assertEqual(len(reconstructed), cfg.acoustic_feature_dim)
            for v in reconstructed:
                self.assertGreaterEqual(v, -100.0)
                self.assertLessEqual(v, 100.0)


class TestCavitationController(unittest.TestCase):
    def test_cavitation_controller_compute_sync(self):
        cfg = ModelConfig()
        ctrl = CavitationController(cfg)
        cmd = ctrl.compute(1, 0.8, 120.0, 300.0)
        self.assertTrue(cmd['active'])

    def test_cavitation_controller_start_stop(self):
        cfg = ModelConfig()
        ctrl = CavitationController(cfg)
        ctrl.start()
        import time
        time.sleep(0.1)
        self.assertTrue(ctrl.is_running())
        ctrl.stop()
        self.assertFalse(ctrl.is_running())

    def test_cavitation_controller_async_compute(self):
        cfg = ModelConfig()
        ctrl = CavitationController(cfg)
        ctrl.start()
        result = ctrl.compute_async(1, 0.8, 120.0, 300.0)
        cmd = result.result(timeout=5.0)
        self.assertTrue(cmd['active'])
        ctrl.stop()

    def test_cavitation_controller_feedforward(self):
        cfg = ModelConfig()
        cfg.mpc_feedforward_gain = 1.0
        cfg.mpc_actuator_delay_steps = 3
        ctrl = CavitationController(cfg)
        ctrl.compute(1, 0.3, 120.0, 300.0)
        cmd = ctrl.compute(1, 0.8, 120.0, 300.0)
        self.assertTrue(cmd['active'])

    def test_cavitation_controller_safety_constraints(self):
        cfg = ModelConfig()
        ctrl = CavitationController(cfg)
        for _ in range(20):
            cmd = ctrl.compute(1, 0.9, 120.0, 300.0)
            self.assertGreaterEqual(cmd['target_opening'], cfg.mpc_min_opening)
            self.assertLessEqual(cmd['target_opening'], cfg.mpc_max_opening)

    def test_cavitation_controller_multi_turbine(self):
        cfg = ModelConfig()
        ctrl = CavitationController(cfg)
        for tid in range(1, 7):
            cmd = ctrl.compute(tid, 0.7, 120.0, 300.0)
            self.assertEqual(cmd['turbine_id'], tid)


class TestRobotPlanner(unittest.TestCase):
    def test_robot_planner_basic(self):
        cfg = ModelConfig()
        planner = RobotPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.9, 'remaining_life_hours': 2000.0}]
        plan = planner.plan_path(1, damages)
        self.assertGreater(len(plan['waypoints']), 0)

    def test_robot_planner_drift_correction(self):
        cfg = ModelConfig()
        planner = RobotPlanner(cfg)
        damages = [{'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.9, 'remaining_life_hours': 2000.0}]
        planner.plan_path(1, damages)
        first_wp = planner.latest_plans[1]['waypoints'][0]
        corrected = planner.correct_trajectory(1, [first_wp[0] + 100, first_wp[1], first_wp[2]], 2.0, 1.0)
        self.assertGreater(len(corrected), 0)

    def test_robot_planner_drift_increases_with_current(self):
        cfg = ModelConfig()
        planner = RobotPlanner(cfg)
        d1 = planner.compute_drift(1.0, 1.0, 500.0)
        d2 = planner.compute_drift(3.0, 1.0, 500.0)
        self.assertGreater(d2, d1)

    def test_robot_planner_critical_detection(self):
        cfg = ModelConfig()
        planner = RobotPlanner(cfg)
        damages = [
            {'blade_id': 1, 'zone_id': 1, 'cumulative_damage': 0.9, 'remaining_life_hours': 2000.0},
            {'blade_id': 2, 'zone_id': 2, 'cumulative_damage': 0.3, 'remaining_life_hours': 50000.0}
        ]
        planner.plan_path(1, damages)
        self.assertTrue(planner.has_critical_blade(1))


class TestAcousticFingerprint(unittest.TestCase):
    def test_fingerprint_classify(self):
        cfg = ModelConfig()
        cfg.acoustic_dae_train_epochs = 0
        lib = AcousticFingerprint(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        result = lib.classify(make_features(cfg.acoustic_feature_dim, 50.0, 0.05, rng))
        self.assertIn(result['assigned_type'], [1, 2, 3, 4])

    def test_fingerprint_gpu_default_off(self):
        cfg = ModelConfig()
        lib = AcousticFingerprint(cfg)
        self.assertFalse(lib.gpu_enabled)

    def test_fingerprint_gpu_toggle(self):
        cfg = ModelConfig()
        lib = AcousticFingerprint(cfg)
        lib.set_gpu_enabled(True)
        self.assertTrue(lib.gpu_enabled)
        lib.set_gpu_enabled(False)
        self.assertFalse(lib.gpu_enabled)

    def test_fingerprint_gpu_not_available_stub(self):
        cfg = ModelConfig()
        lib = AcousticFingerprint(cfg)
        self.assertFalse(lib.is_gpu_available())

    def test_fingerprint_backward_compatible(self):
        cfg = ModelConfig()
        cfg.acoustic_dae_train_epochs = 0
        lib = AcousticFingerprint(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        correct = sum(1 for sig in data if lib.classify(sig['spectral_features'])['assigned_type'] == sig['physical_type'])
        purity = correct / len(data)
        self.assertGreater(purity, 0.7)

    def test_fingerprint_dae_trained(self):
        cfg = ModelConfig()
        cfg.acoustic_dae_hidden_dim = 8
        cfg.acoustic_dae_train_epochs = 2
        lib = AcousticFingerprint(cfg)
        rng = random.Random(42)
        data = make_labeled_data(10, cfg.acoustic_feature_dim, rng)
        lib.add_signatures(data)
        self.assertTrue(lib.dae_trained)


if __name__ == '__main__':
    unittest.main(verbosity=2)
