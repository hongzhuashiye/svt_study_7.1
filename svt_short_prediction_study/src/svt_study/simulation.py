"""Constrained-kinematic simulation for short-term-prediction SVT multi-UUV enclosing.

The implementation intentionally keeps the first-paper scope narrow:

* 3-D constrained kinematics, not 6-DOF hydrodynamics.
* Sliding-window least-squares target prediction, not a novel estimator.
* SVT nominal enclosing control, not APF as the main method.
* Lightweight pairwise safety projection, not a full CBF-QP theory claim.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import time
from typing import Iterable

import numpy as np
import pandas as pd
from scipy.optimize import linear_sum_assignment


METHODS = (
    "apf_dvpf_delayed",
    "no_prediction_svt",
    "fixed_virtual_points",
    "heuristic_svt",
    "prediction_planar_ring",
    "proposed",
    "proposed_fixed_margin",
    "proposed_no_safety",
    # Backward-compatible alias used by older local outputs.
    "apf_dvpf",
)

SCENARIOS = ("basic", "maneuver", "current", "obstacle_terrain", "delay", "combined_stress")

SCENARIO_ALIASES = {
    "current_obstacle": "combined_stress",
}


def canonical_scenario(scenario: str) -> str:
    return SCENARIO_ALIASES.get(scenario, scenario)


@dataclass(frozen=True)
class SimulationParams:
    n_uuv: int = 6
    dt: float = 0.2
    duration: float = 120.0
    enclosing_radius: float = 22.0
    tube_width: float = 5.0
    vertical_fraction: float = 0.35
    prediction_horizon: float = 1.0
    prediction_window: int = 8
    observation_delay: float = 1.0
    delay_variation: float = 0.4
    measurement_noise_std: float = 0.0
    max_uuv_speed: float = 1.125
    target_speed: float = 0.75
    safety_distance: float = 6.0
    near_miss_distance: float = 16.0
    disturbance_safety_margin: float = 1.0
    current_safety_margin: float = 1.5
    current_compensation: bool = True
    current_scale: float = 1.0
    obstacle_safety_distance: float = 2.0
    obstacle_near_margin: float = 10.0
    protection_radius: float = 32.0
    physical_constraints: bool = True
    max_uuv_accel: float = 0.36
    max_turn_rate: float = 0.18
    min_turn_radius: float = 7.5
    max_pitch_rate: float = 0.13
    max_pitch_angle: float = math.radians(20.0)
    max_vertical_speed: float = 0.30
    stable_window_steps: int = 50
    radius_tol: float = 5.0
    max_gap_tol_deg: float = 130.0
    vertical_tol: float = 5.0
    slot_switching_cost: float = 5.0
    prediction_uncertainty_delay_gain: float = 0.35
    prediction_uncertainty_residual_gain: float = 0.80
    prediction_uncertainty_maneuver_gain: float = 0.35
    max_prediction_uncertainty: float = 3.0
    safety_uncertainty_gain: float = 0.35
    tube_uncertainty_gain: float = 0.40


DEFAULT_PARAMS = SimulationParams()


@dataclass(frozen=True)
class StaticObstacle:
    center: tuple[float, float]
    base_radius: float
    top_radius: float
    base_z: float
    peak_z: float
    aspect: float = 0.75
    angle: float = 0.0


@dataclass(frozen=True)
class SuspendedObstacle:
    center: tuple[float, float, float]
    radius: float


def static_obstacles(scenario: str, params: SimulationParams = DEFAULT_PARAMS) -> tuple[StaticObstacle, ...]:
    scenario = canonical_scenario(scenario)
    if scenario not in ("obstacle_terrain", "combined_stress"):
        return ()
    return (
        StaticObstacle(center=(-6.0, 24.0), base_radius=10.5, top_radius=1.3, base_z=-58.0, peak_z=-36.0, aspect=0.70, angle=0.25),
        StaticObstacle(center=(28.0, -12.0), base_radius=9.5, top_radius=1.2, base_z=-58.0, peak_z=-38.0, aspect=0.76, angle=-0.55),
    )


def suspended_obstacles(scenario: str, params: SimulationParams = DEFAULT_PARAMS) -> tuple[SuspendedObstacle, ...]:
    scenario = canonical_scenario(scenario)
    if scenario not in ("obstacle_terrain", "combined_stress"):
        return ()
    return (
        SuspendedObstacle(center=(-4.0, 17.0, -22.0), radius=3.0),
        SuspendedObstacle(center=(22.0, -8.0, -36.0), radius=2.7),
    )


def obstacle_radius_at_z(obstacle: StaticObstacle, z: float) -> float:
    if z > obstacle.peak_z:
        return 0.0
    if z <= obstacle.base_z:
        return obstacle.base_radius
    height_ratio = (z - obstacle.base_z) / max(obstacle.peak_z - obstacle.base_z, 1e-9)
    height_ratio = float(np.clip(height_ratio, 1e-4, 1.0))
    radius_ratio = math.sqrt(max(-math.log(height_ratio), 0.0) / -math.log(0.16))
    radius_ratio = min(radius_ratio, 1.0)
    return obstacle.top_radius + (obstacle.base_radius - obstacle.top_radius) * radius_ratio


def _unit(v: np.ndarray, fallback: np.ndarray | None = None) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n > 1e-9:
        return v / n
    if fallback is not None:
        return _unit(fallback)
    return np.array([1.0, 0.0, 0.0])


def _clip_norm(v: np.ndarray, max_norm: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n <= max_norm or n < 1e-12:
        return v
    return v * (max_norm / n)


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _limit_angle(current: float, desired: float, max_delta: float) -> tuple[float, bool]:
    delta = _wrap_angle(desired - current)
    if abs(delta) <= max_delta:
        return desired, False
    return current + math.copysign(max_delta, delta), True


def _velocity_angles(v: np.ndarray) -> tuple[float, float, float, float]:
    horizontal_speed = float(np.linalg.norm(v[:2]))
    speed = float(np.linalg.norm(v))
    yaw = math.atan2(v[1], v[0]) if horizontal_speed > 1e-9 else 0.0
    pitch = math.atan2(v[2], horizontal_speed) if speed > 1e-9 else 0.0
    return speed, horizontal_speed, yaw, pitch


def _velocity_from_angles(speed: float, yaw: float, pitch: float) -> np.ndarray:
    horizontal_speed = speed * math.cos(pitch)
    return np.array(
        [
            horizontal_speed * math.cos(yaw),
            horizontal_speed * math.sin(yaw),
            speed * math.sin(pitch),
        ],
        dtype=float,
    )


def _speed_with_accel_limit(
    previous: np.ndarray,
    direction: np.ndarray,
    desired_speed: float,
    max_speed: float,
    max_delta_v: float,
) -> tuple[float, bool]:
    desired_speed = min(max(desired_speed, 0.0), max_speed)
    if max_delta_v <= 0.0:
        return float(np.linalg.norm(previous)), desired_speed > 1e-9

    prev_norm = float(np.linalg.norm(previous))
    along = float(np.dot(previous, direction))
    disc = along * along - (prev_norm * prev_norm - max_delta_v * max_delta_v)
    if disc < 0.0:
        return prev_norm, True

    root = math.sqrt(max(disc, 0.0))
    lo = max(0.0, along - root)
    hi = min(max_speed, along + root)
    if desired_speed < lo:
        return lo, True
    if desired_speed > hi:
        return hi, True
    return desired_speed, False


def enforce_uuv_physical_limits(
    previous: np.ndarray,
    desired: np.ndarray,
    yaw_state: np.ndarray,
    pitch_state: np.ndarray,
    params: SimulationParams,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, float]]:
    """Convert desired water-relative velocities into feasible UUV commands.

    This is a lightweight actuator/kinematic layer. It keeps the study below a
    full 6-DOF claim while preventing physically impossible instant velocity,
    yaw, pitch, and climb-rate changes.
    """
    if not params.physical_constraints:
        clipped = np.vstack([_clip_norm(x, params.max_uuv_speed) for x in desired])
        return clipped, yaw_state.copy(), pitch_state.copy(), {
            "physical_limit_step_count": 0,
            "accel_limit_step_count": 0,
            "turn_limit_step_count": 0,
            "pitch_rate_limit_step_count": 0,
            "pitch_angle_limit_step_count": 0,
            "vertical_speed_limit_step_count": 0,
            "max_command_accel": 0.0,
            "max_yaw_rate": 0.0,
            "max_pitch_rate": 0.0,
            "max_vertical_speed": float(np.max(np.abs(clipped[:, 2]))) if len(clipped) else 0.0,
            "min_turn_radius_observed": math.inf,
        }

    feasible = np.zeros_like(desired)
    new_yaw_state = yaw_state.copy()
    new_pitch_state = pitch_state.copy()
    max_dv = params.max_uuv_accel * params.dt
    max_dyaw = params.max_turn_rate * params.dt
    max_dpitch = params.max_pitch_rate * params.dt
    max_pitch = abs(params.max_pitch_angle)

    accel_limited = 0
    turn_limited = 0
    pitch_rate_limited = 0
    pitch_angle_limited = 0
    vertical_limited = 0
    observed_accel = []
    observed_yaw_rate = []
    observed_pitch_rate = []
    observed_vertical_speed = []
    observed_turn_radius = []

    for idx, cmd in enumerate(desired):
        prev = previous[idx]
        target = _clip_norm(cmd, params.max_uuv_speed)
        target_speed, target_horizontal_speed, target_yaw, target_pitch = _velocity_angles(target)
        _, prev_horizontal_speed, _, _ = _velocity_angles(prev)
        prev_yaw = float(yaw_state[idx])
        prev_pitch = float(pitch_state[idx])

        if target_horizontal_speed <= 1e-6:
            target_yaw = prev_yaw
        if target_speed <= 1e-6:
            target_pitch = prev_pitch

        if target_speed > 1e-9:
            vertical_pitch_limit = max_pitch
            if target_speed > params.max_vertical_speed:
                vertical_pitch_limit = min(max_pitch, math.asin(params.max_vertical_speed / target_speed))
            clamped_pitch = max(-vertical_pitch_limit, min(vertical_pitch_limit, target_pitch))
            if abs(clamped_pitch - target_pitch) > 1e-9:
                pitch_angle_limited += 1
            target_pitch = clamped_pitch

        max_dyaw_vehicle = max_dyaw
        if params.min_turn_radius > 1e-9:
            max_dyaw_vehicle = min(max_dyaw_vehicle, (prev_horizontal_speed / params.min_turn_radius) * params.dt)
        new_yaw, yaw_limited = _limit_angle(prev_yaw, target_yaw, max_dyaw_vehicle)
        new_pitch, pitch_limited = _limit_angle(prev_pitch, target_pitch, max_dpitch)
        turn_limited += int(yaw_limited)
        pitch_rate_limited += int(pitch_limited)

        desired_speed = min(target_speed, params.max_uuv_speed)
        speed = desired_speed
        accel_was_limited = False
        for _ in range(3):
            direction = _velocity_from_angles(1.0, new_yaw, new_pitch)
            speed, speed_limited = _speed_with_accel_limit(prev, direction, desired_speed, params.max_uuv_speed, max_dv)
            accel_was_limited = accel_was_limited or speed_limited
            if params.min_turn_radius <= 1e-9:
                break
            yaw_delta = _wrap_angle(new_yaw - prev_yaw)
            horizontal_speed = speed * math.cos(new_pitch)
            max_yaw_delta_by_radius = (horizontal_speed / params.min_turn_radius) * params.dt
            if abs(yaw_delta) <= max_yaw_delta_by_radius + 1e-9:
                break
            new_yaw = prev_yaw + math.copysign(max_yaw_delta_by_radius, yaw_delta)
            turn_limited += 1
        if accel_was_limited:
            accel_limited += 1

        target = _velocity_from_angles(speed, new_yaw, new_pitch)
        if abs(target[2]) > params.max_vertical_speed + 1e-9:
            vertical_limited += 1
            capped_pitch = math.asin(params.max_vertical_speed / max(speed, params.max_vertical_speed))
            new_pitch = math.copysign(min(abs(new_pitch), capped_pitch), new_pitch)
            new_pitch, pitch_limited_again = _limit_angle(prev_pitch, new_pitch, max_dpitch)
            pitch_rate_limited += int(pitch_limited_again)
            target = _velocity_from_angles(speed, new_yaw, new_pitch)

        direction = _unit(target, _velocity_from_angles(1.0, new_yaw, new_pitch))
        speed, speed_limited = _speed_with_accel_limit(prev, direction, float(np.linalg.norm(target)), params.max_uuv_speed, max_dv)
        if speed_limited:
            accel_limited += 1
        target = direction * speed
        if abs(target[2]) > params.max_vertical_speed:
            target[2] = math.copysign(params.max_vertical_speed, target[2])
            _, _, actual_yaw, actual_pitch = _velocity_angles(target)
            new_yaw = actual_yaw
            new_pitch = actual_pitch

        feasible[idx] = target
        new_yaw_state[idx] = new_yaw
        new_pitch_state[idx] = new_pitch

        _, new_horizontal_speed, _, _ = _velocity_angles(target)
        accel = float(np.linalg.norm(target - prev) / max(params.dt, 1e-9))
        yaw_rate = abs(_wrap_angle(new_yaw - prev_yaw)) / max(params.dt, 1e-9)
        pitch_rate = abs(new_pitch - prev_pitch) / max(params.dt, 1e-9)
        observed_accel.append(accel)
        observed_yaw_rate.append(yaw_rate)
        observed_pitch_rate.append(pitch_rate)
        observed_vertical_speed.append(abs(target[2]))
        if yaw_rate > 1e-6 and new_horizontal_speed > 0.05:
            observed_turn_radius.append(new_horizontal_speed / yaw_rate)

    any_limited = accel_limited + turn_limited + pitch_rate_limited + pitch_angle_limited + vertical_limited
    return feasible, new_yaw_state, new_pitch_state, {
        "physical_limit_step_count": int(any_limited > 0),
        "accel_limit_step_count": accel_limited,
        "turn_limit_step_count": turn_limited,
        "pitch_rate_limit_step_count": pitch_rate_limited,
        "pitch_angle_limit_step_count": pitch_angle_limited,
        "vertical_speed_limit_step_count": vertical_limited,
        "max_command_accel": float(max(observed_accel, default=0.0)),
        "max_yaw_rate": float(max(observed_yaw_rate, default=0.0)),
        "max_pitch_rate": float(max(observed_pitch_rate, default=0.0)),
        "max_vertical_speed": float(max(observed_vertical_speed, default=0.0)),
        "min_turn_radius_observed": float(min(observed_turn_radius, default=math.inf)),
    }


def _angle_gaps(angles: np.ndarray) -> np.ndarray:
    if len(angles) == 0:
        return np.array([])
    a = np.sort((angles + 2.0 * math.pi) % (2.0 * math.pi))
    return np.diff(np.r_[a, a[0] + 2.0 * math.pi])


def target_state(t: float, scenario: str, params: SimulationParams) -> tuple[np.ndarray, np.ndarray]:
    """Return target position and velocity for deterministic scenario models."""
    scenario = canonical_scenario(scenario)
    p0 = np.array([-28.0, -18.0, -4.0])
    if scenario == "basic":
        v = np.array([0.55, 0.30, 0.04])
        return p0 + v * t, v

    if scenario == "safety":
        v = np.array([0.48, 0.22, 0.03])
        return np.array([-18.0, -10.0, -2.0]) + v * t, v

    if scenario in ("current", "obstacle_terrain", "combined_stress"):
        # Same maneuvering target class, evaluated with a nonzero current field.
        p, v = target_state(t, "maneuver", params)
        p = p.copy()
        p[2] -= 25.0
        return p, v

    if scenario == "delay":
        return target_state(t, "maneuver", params)

    if scenario == "maneuver":
        breaks = (0.0, 25.0, 50.0, 75.0)
        velocities = (
            np.array([0.58, 0.24, 0.05]),
            np.array([0.20, 0.68, -0.10]),
            np.array([0.66, -0.18, 0.12]),
            np.array([0.35, 0.42, -0.03]),
        )
        pos = p0.copy()
        last_t = 0.0
        for idx, start in enumerate(breaks):
            if t < start:
                break
            if idx > 0:
                pos += velocities[idx - 1] * (start - last_t)
                last_t = start
        seg_idx = max(i for i, start in enumerate(breaks) if t >= start)
        v = velocities[seg_idx].copy()
        local = t - breaks[seg_idx]
        pos = pos + v * local
        pos[2] += 1.8 * math.sin(0.07 * t)
        v[2] += 0.126 * math.cos(0.07 * t)
        return pos, v

    raise ValueError(f"unknown scenario: {scenario}")


def current_field(t: float, p: np.ndarray, scenario: str, params: SimulationParams = DEFAULT_PARAMS) -> np.ndarray:
    scenario = canonical_scenario(scenario)
    if scenario not in ("current", "combined_stress"):
        return np.zeros(3)
    x, y, z = float(p[0]), float(p[1]), float(p[2])
    depth_shear = 0.72 + 0.24 * math.tanh((-z - 8.0) / 12.0)
    base = np.array(
        [
            depth_shear * (0.105 + 0.045 * math.sin(0.030 * t + 0.055 * y - 0.035 * z) + 0.025 * math.cos(0.040 * x)),
            0.055 * math.cos(0.022 * t + 0.050 * x + 0.025 * z) - 0.035 * math.sin(0.050 * y),
            0.030 * math.sin(0.026 * t + 0.040 * x - 0.035 * y) * math.exp(-abs(z + 9.0) / 24.0),
        ]
    )
    if scenario == "combined_stress":
        for obstacle in static_obstacles(scenario, params):
            diff = np.array([x - obstacle.center[0], y - obstacle.center[1]], dtype=float)
            dist = float(np.linalg.norm(diff))
            if dist < 1e-9:
                continue
            influence = math.exp(-(dist / (obstacle.base_radius + 9.0)) ** 2)
            tangent = np.array([-diff[1], diff[0]]) / dist
            outward = diff / dist
            base[:2] += influence * (0.030 * tangent + 0.015 * outward)
        for obstacle in suspended_obstacles(scenario, params):
            center = np.array(obstacle.center, dtype=float)
            diff = np.array([x - center[0], y - center[1]], dtype=float)
            dist = float(np.linalg.norm(diff))
            if dist < 1e-9:
                continue
            z_decay = math.exp(-((z - center[2]) / 8.0) ** 2)
            influence = z_decay * math.exp(-(dist / (obstacle.radius + 7.0)) ** 2)
            tangent = np.array([-diff[1], diff[0]]) / dist
            base[:2] += influence * 0.020 * tangent
    return params.current_scale * base


def initial_positions(seed: int, scenario: str, params: SimulationParams) -> np.ndarray:
    scenario = canonical_scenario(scenario)
    rng = np.random.default_rng(seed)
    target0, _ = target_state(0.0, scenario, params)
    n = params.n_uuv

    if scenario == "safety":
        # Close but initially feasible. The two staggered groups create crossing
        # paths during fast enclosure without starting inside the safety set.
        center = target0 + np.array([-18.0, -10.0, 0.0])
        base = np.array(
            [
                [-12.0, -7.5, 2.5],
                [-12.0, 7.5, -2.5],
                [-4.5, 0.0, 5.0],
                [12.0, -7.5, -2.5],
                [12.0, 7.5, 2.5],
                [4.5, 0.0, -5.0],
            ]
        )
        pts = center + base[:n] + rng.normal(scale=[0.4, 0.4, 0.2], size=(n, 3))
        return pts

    angles = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    rng.shuffle(angles)
    radius = params.enclosing_radius + 15.0 + rng.normal(0.0, 2.0, size=n)
    z = rng.choice([-1.0, 1.0], size=n) * (params.enclosing_radius * 0.35)
    pts = np.column_stack(
        [
            target0[0] - 16.0 + radius * np.cos(angles),
            target0[1] - 11.0 + radius * np.sin(angles),
            target0[2] + z,
        ]
    )
    return pts


def observation_delay_at(t: float, scenario: str, params: SimulationParams) -> float:
    scenario = canonical_scenario(scenario)
    if scenario not in ("delay", "combined_stress"):
        return params.observation_delay
    bounded = params.observation_delay + params.delay_variation * (
        0.72 * math.sin(0.055 * t + 0.6) + 0.28 * math.sin(0.021 * t + 1.7)
    )
    return float(np.clip(bounded, max(0.0, params.observation_delay - params.delay_variation), params.observation_delay + params.delay_variation))


def estimate_target(history: list[tuple[float, np.ndarray]], params: SimulationParams) -> tuple[np.ndarray, np.ndarray, float, float]:
    """Sliding-window least-squares state estimate."""
    if not history:
        return np.zeros(3), np.zeros(3), 0.0, 0.0
    recent = history[-params.prediction_window :]
    if len(recent) < 2:
        return recent[-1][1].copy(), np.zeros(3), 0.0, 0.0
    ts = np.array([x[0] for x in recent], dtype=float)
    ps = np.vstack([x[1] for x in recent])
    t0 = ts.mean()
    denom = float(np.sum((ts - t0) ** 2))
    if denom < 1e-12:
        return ps[-1].copy(), np.zeros(3), 0.0, 0.0
    vel = ((ts - t0)[:, None] * (ps - ps.mean(axis=0))).sum(axis=0) / denom
    pos = ps[-1].copy()
    fitted = ps.mean(axis=0) + (ts - t0)[:, None] * vel
    residual = float(np.sqrt(np.mean(np.sum((ps - fitted) ** 2, axis=1))))
    if len(recent) >= 3:
        dt = np.diff(ts)
        valid = dt > 1e-9
        if np.any(valid):
            velocities = np.diff(ps, axis=0)[valid] / dt[valid, None]
            maneuver = float(np.sqrt(np.mean(np.sum((velocities - vel) ** 2, axis=1))))
        else:
            maneuver = 0.0
    else:
        maneuver = 0.0
    return pos, vel, residual, maneuver


def prediction_uncertainty(residual: float, maneuver: float, params: SimulationParams, enabled: bool) -> float:
    if not enabled:
        return 0.0
    delay_term = params.prediction_uncertainty_delay_gain * params.target_speed * params.observation_delay
    residual_term = params.prediction_uncertainty_residual_gain * residual
    maneuver_term = params.prediction_uncertainty_maneuver_gain * maneuver * params.prediction_horizon
    return float(np.clip(delay_term + residual_term + maneuver_term, 0.0, params.max_prediction_uncertainty))


def predicted_center(
    history: list[tuple[float, np.ndarray]],
    params: SimulationParams,
    enabled: bool,
) -> tuple[np.ndarray, np.ndarray, float, float, float]:
    pos, vel, residual, maneuver = estimate_target(history, params)
    uncertainty = prediction_uncertainty(residual, maneuver, params, enabled)
    if not enabled:
        return pos, np.zeros(3), uncertainty, residual, maneuver
    return pos + vel * params.prediction_horizon, vel, uncertainty, residual, maneuver


def layered_directions(n: int, vertical_fraction: float) -> np.ndarray:
    dirs = np.zeros((n, 3))
    upper = math.ceil(n / 2)
    lower = n - upper
    xy_upper = math.sqrt(max(1.0 - vertical_fraction**2, 1e-6))
    xy_lower = xy_upper
    for k in range(upper):
        a = 2.0 * math.pi * k / upper
        dirs[k] = [xy_upper * math.cos(a), xy_upper * math.sin(a), vertical_fraction]
    for k in range(lower):
        a = 2.0 * math.pi * (k + 0.5) / max(lower, 1)
        dirs[upper + k] = [xy_lower * math.cos(a), xy_lower * math.sin(a), -vertical_fraction]
    return dirs


def assign_svt_slots(
    positions: np.ndarray,
    center: np.ndarray,
    directions: np.ndarray,
    prev_assignment: np.ndarray | None,
    radius: float,
    params: SimulationParams,
) -> tuple[np.ndarray, dict[str, float]]:
    desired = center + radius * directions
    cost = np.zeros((len(positions), len(directions)))
    switch_penalty = params.slot_switching_cost**2
    for i, p in enumerate(positions):
        for k, q in enumerate(desired):
            cost[i, k] = float(np.sum((p - q) ** 2))
            if prev_assignment is not None and len(prev_assignment) == len(positions) and int(prev_assignment[i]) != k:
                cost[i, k] += switch_penalty
    row_ind, col_ind = linear_sum_assignment(cost)
    assignment = np.zeros(len(positions), dtype=int)
    assignment[row_ind] = col_ind
    distances = np.linalg.norm(positions - desired[assignment], axis=1)
    switch_count = 0
    if prev_assignment is not None and len(prev_assignment) == len(positions):
        switch_count = int(np.sum(assignment != prev_assignment))
    return assignment, {
        "assignment_cost": float(cost[row_ind, col_ind].sum()),
        "switch_count": float(switch_count),
        "mean_slot_distance": float(distances.mean()),
        "max_slot_distance": float(distances.max()),
    }


def heuristic_svt_slots(
    positions: np.ndarray,
    center: np.ndarray,
    directions: np.ndarray,
    prev_assignment: np.ndarray | None,
    radius: float,
) -> tuple[np.ndarray, dict[str, float]]:
    rel = positions - center
    order = np.argsort((np.arctan2(rel[:, 1], rel[:, 0]) + 2.0 * math.pi) % (2.0 * math.pi))
    assignment = np.zeros(len(positions), dtype=int)
    assignment[order] = np.arange(len(positions), dtype=int)
    desired = center + radius * directions
    distances = np.linalg.norm(positions - desired[assignment], axis=1)
    switch_count = 0
    if prev_assignment is not None and len(prev_assignment) == len(positions):
        switch_count = int(np.sum(assignment != prev_assignment))
    return assignment, {
        "assignment_cost": float(np.sum(distances**2)),
        "switch_count": float(switch_count),
        "mean_slot_distance": float(distances.mean()),
        "max_slot_distance": float(distances.max()),
    }


def svt_nominal_control(
    positions: np.ndarray,
    center: np.ndarray,
    center_velocity: np.ndarray,
    prev_u: np.ndarray,
    prev_slot_assignment: np.ndarray | None,
    scenario: str,
    t: float,
    params: SimulationParams,
    dynamic_slots: bool = True,
) -> tuple[np.ndarray, np.ndarray, dict[str, float]]:
    n = len(positions)
    rel = positions - center
    slot_dirs = layered_directions(n, params.vertical_fraction)
    if dynamic_slots:
        assignment, slot_stats = assign_svt_slots(positions, center, slot_dirs, prev_slot_assignment, params.enclosing_radius, params)
    else:
        assignment, slot_stats = heuristic_svt_slots(positions, center, slot_dirs, prev_slot_assignment, params.enclosing_radius)
    xy_angles = np.arctan2(rel[:, 1], rel[:, 0])
    order = np.argsort((xy_angles + 2.0 * math.pi) % (2.0 * math.pi))
    rank = np.empty(n, dtype=int)
    rank[order] = np.arange(n)
    u = np.zeros_like(positions)
    expected_gap = 2.0 * math.pi / n
    for idx in range(n):
        r_vec = rel[idx]
        slot = int(assignment[idx])
        slot_dir = slot_dirs[slot]
        r = float(np.linalg.norm(r_vec))
        e_r = _unit(r_vec, slot_dir)
        angle = math.atan2(r_vec[1], r_vec[0])
        e_t = np.array([-math.sin(angle), math.cos(angle), 0.0])

        sorted_pos = int(rank[idx])
        prev_idx = order[(sorted_pos - 1) % n]
        next_idx = order[(sorted_pos + 1) % n]
        a_prev = math.atan2(rel[prev_idx, 1], rel[prev_idx, 0])
        a_next = math.atan2(rel[next_idx, 1], rel[next_idx, 0])
        gap_prev = (_wrap_angle(angle - a_prev) + 2.0 * math.pi) % (2.0 * math.pi)
        gap_next = (_wrap_angle(a_next - angle) + 2.0 * math.pi) % (2.0 * math.pi)

        slot_angle = math.atan2(slot_dir[1], slot_dir[0])
        slot_angle_error = _wrap_angle(slot_angle - angle)
        desired_z = params.enclosing_radius * slot_dir[2]
        radial = -0.34 * (r - params.enclosing_radius) * e_r
        angular = 0.48 * ((gap_next - gap_prev) / expected_gap) * e_t
        slot_alignment = 0.12 * slot_angle_error * e_t
        vertical = np.array([0.0, 0.0, -0.42 * (r_vec[2] - desired_z)])
        raw = center_velocity + radial + angular + slot_alignment + vertical
        if params.current_compensation:
            raw -= current_field(t, positions[idx], scenario, params)
        u[idx] = 0.82 * raw + 0.18 * prev_u[idx]
    return np.vstack([_clip_norm(x, params.max_uuv_speed) for x in u]), assignment, slot_stats


def fixed_point_control(
    positions: np.ndarray,
    center: np.ndarray,
    center_velocity: np.ndarray,
    prev_u: np.ndarray,
    scenario: str,
    t: float,
    params: SimulationParams,
) -> np.ndarray:
    dirs = layered_directions(len(positions), params.vertical_fraction)
    desired = center + params.enclosing_radius * dirs
    raw = center_velocity + 0.42 * (desired - positions)
    if params.current_compensation:
        for i in range(len(positions)):
            raw[i] -= current_field(t, positions[i], scenario, params)
    raw = 0.85 * raw + 0.15 * prev_u
    return np.vstack([_clip_norm(x, params.max_uuv_speed) for x in raw])


def planar_ring_control(
    positions: np.ndarray,
    center: np.ndarray,
    center_velocity: np.ndarray,
    prev_u: np.ndarray,
    scenario: str,
    t: float,
    params: SimulationParams,
) -> np.ndarray:
    """Prediction-driven horizontal ring baseline without SVT vertical structure."""
    n = len(positions)
    rel = positions - center
    xy_angles = np.arctan2(rel[:, 1], rel[:, 0])
    order = np.argsort((xy_angles + 2.0 * math.pi) % (2.0 * math.pi))
    rank = np.empty(n, dtype=int)
    rank[order] = np.arange(n)

    u = np.zeros_like(positions)
    expected_gap = 2.0 * math.pi / n
    for idx in range(n):
        r_vec = rel[idx]
        xy_vec = np.array([r_vec[0], r_vec[1], 0.0])
        xy_r = float(np.linalg.norm(xy_vec))
        e_r = _unit(xy_vec)
        angle = math.atan2(r_vec[1], r_vec[0])
        e_t = np.array([-math.sin(angle), math.cos(angle), 0.0])

        sorted_pos = int(rank[idx])
        prev_idx = order[(sorted_pos - 1) % n]
        next_idx = order[(sorted_pos + 1) % n]
        a_prev = math.atan2(rel[prev_idx, 1], rel[prev_idx, 0])
        a_next = math.atan2(rel[next_idx, 1], rel[next_idx, 0])
        gap_prev = (_wrap_angle(angle - a_prev) + 2.0 * math.pi) % (2.0 * math.pi)
        gap_next = (_wrap_angle(a_next - angle) + 2.0 * math.pi) % (2.0 * math.pi)

        radial = -0.28 * (xy_r - params.enclosing_radius) * e_r
        angular = 0.42 * ((gap_next - gap_prev) / expected_gap) * e_t
        vertical = np.array([0.0, 0.0, -0.42 * r_vec[2]])
        raw = center_velocity + radial + angular + vertical
        if params.current_compensation:
            raw -= current_field(t, positions[idx], scenario, params)
        u[idx] = 0.82 * raw + 0.18 * prev_u[idx]
    return np.vstack([_clip_norm(x, params.max_uuv_speed) for x in u])


def apf_control(
    positions: np.ndarray,
    target_pos: np.ndarray,
    prev_u: np.ndarray,
    scenario: str,
    t: float,
    params: SimulationParams,
) -> np.ndarray:
    n = len(positions)
    u = np.zeros_like(positions)
    for i in range(n):
        to_target = target_pos - positions[i]
        dist = float(np.linalg.norm(to_target))
        attract = 0.55 * _unit(to_target) * min(dist / params.enclosing_radius, 1.0)
        repel = np.zeros(3)
        for j in range(n):
            if i == j:
                continue
            diff = positions[i] - positions[j]
            d = float(np.linalg.norm(diff))
            if d < params.enclosing_radius * 0.9:
                repel += 0.35 * (1.0 / max(d, 1e-6) - 1.0 / (params.enclosing_radius * 0.9)) * _unit(diff)
        raw = attract + repel
        if params.current_compensation:
            raw -= current_field(t, positions[i], scenario, params)
        u[i] = 0.80 * raw + 0.20 * prev_u[i]
    return np.vstack([_clip_norm(x, params.max_uuv_speed) for x in u])


def apply_pairwise_safety(
    positions: np.ndarray,
    commands: np.ndarray,
    params: SimulationParams,
    enabled: bool,
    currents: np.ndarray | None = None,
    extra_safety_margin: float = 0.0,
    effective_safety_distance: float | None = None,
) -> tuple[np.ndarray, int, int]:
    u = commands.copy()
    drift = np.zeros_like(positions) if currents is None else currents
    safety_distance = params.safety_distance if effective_safety_distance is None else effective_safety_distance
    near_miss_distance = params.near_miss_distance + extra_safety_margin
    correction_count = 0
    near_count = 0
    if not enabled:
        clipped = np.vstack([_clip_norm(x, params.max_uuv_speed) for x in u])
        speed_violations = int(np.sum(np.linalg.norm(u, axis=1) > params.max_uuv_speed + 1e-9))
        return clipped, correction_count, speed_violations

    for _ in range(4):
        next_pos = positions + params.dt * (u + drift)
        for i in range(len(positions)):
            for j in range(i + 1, len(positions)):
                diff = next_pos[i] - next_pos[j]
                d = float(np.linalg.norm(diff))
                if d < near_miss_distance:
                    near_count += 1
                    activation_gap = near_miss_distance - d
                    n = _unit(diff, positions[i] - positions[j])
                    rel_vel = (u[i] + drift[i]) - (u[j] + drift[j])
                    closing_speed = -float(np.dot(n, rel_vel))
                    if closing_speed > 0.0:
                        buffer = max(near_miss_distance - safety_distance, 1e-9)
                        pressure = min(max(activation_gap / buffer, 0.0), 1.0)
                        brake = min(0.35, 0.08 + 0.22 * pressure)
                        u[i] *= 1.0 - brake
                        u[j] *= 1.0 - brake
                    needed = activation_gap / max(params.dt, 1e-9)
                    gain = 0.55 if d < safety_distance else 0.22
                    delta = gain * needed * n
                    u[i] += delta
                    u[j] -= delta
                    correction_count += 1

    speed_violations = int(np.sum(np.linalg.norm(u, axis=1) > params.max_uuv_speed + 1e-9))
    clipped = np.vstack([_clip_norm(x, params.max_uuv_speed) for x in u])
    return clipped, correction_count, speed_violations


def obstacle_metrics(
    positions: np.ndarray,
    scenario: str,
    params: SimulationParams,
    safety_distance: float | None = None,
) -> tuple[float, int, int]:
    terrain_obstacles = static_obstacles(scenario, params)
    sphere_obstacles = suspended_obstacles(scenario, params)
    if not terrain_obstacles and not sphere_obstacles:
        return math.inf, 0, 0
    obstacle_safety_distance = params.obstacle_safety_distance if safety_distance is None else safety_distance
    min_clearance = math.inf
    near_count = 0
    collision_count = 0
    for p in positions:
        for obstacle in terrain_obstacles:
            radius = obstacle_radius_at_z(obstacle, float(p[2]))
            if radius <= 0.0:
                continue
            horizontal = float(np.linalg.norm(p[:2] - np.array(obstacle.center)))
            clearance = horizontal - radius
            min_clearance = min(min_clearance, clearance)
            near_count += int(clearance < obstacle_safety_distance + params.obstacle_near_margin)
            collision_count += int(clearance < obstacle_safety_distance)
        for obstacle in sphere_obstacles:
            center = np.array(obstacle.center, dtype=float)
            clearance = float(np.linalg.norm(p - center) - obstacle.radius)
            min_clearance = min(min_clearance, clearance)
            near_count += int(clearance < obstacle_safety_distance + params.obstacle_near_margin)
            collision_count += int(clearance < obstacle_safety_distance)
    return min_clearance, near_count, collision_count


def apply_static_obstacle_safety(
    positions: np.ndarray,
    commands: np.ndarray,
    scenario: str,
    params: SimulationParams,
    currents: np.ndarray | None = None,
    extra_safety_margin: float = 0.0,
) -> tuple[np.ndarray, int, int, int]:
    terrain_obstacles = static_obstacles(scenario, params)
    sphere_obstacles = suspended_obstacles(scenario, params)
    if not terrain_obstacles and not sphere_obstacles:
        return commands, 0, 0, 0

    u = commands.copy()
    drift = np.zeros_like(positions) if currents is None else currents
    correction_count = 0
    near_count = 0
    collision_count = 0

    for _ in range(4):
        next_pos = positions + params.dt * (u + drift)
        for i, p_next in enumerate(next_pos):
            for obstacle in terrain_obstacles:
                radius = obstacle_radius_at_z(obstacle, float(p_next[2]))
                if radius <= 0.0:
                    continue
                center_xy = np.array(obstacle.center)
                diff_xy = p_next[:2] - center_xy
                horizontal = float(np.linalg.norm(diff_xy))
                safe_radius = radius + params.obstacle_safety_distance + extra_safety_margin
                near_radius = safe_radius + params.obstacle_near_margin
                if horizontal >= near_radius:
                    continue

                near_count += 1
                if horizontal < safe_radius:
                    collision_count += 1
                outward_xy = _unit(diff_xy, positions[i, :2] - center_xy)
                pressure = min((near_radius - horizontal) / max(params.obstacle_near_margin, 1e-9), 1.0)
                needed = max(near_radius - horizontal, 0.0) / max(params.dt, 1e-9)
                horizontal_delta = (0.40 + 0.55 * pressure) * needed * outward_xy
                u[i, :2] += horizontal_delta

                correction_count += 1
            for obstacle in sphere_obstacles:
                center = np.array(obstacle.center, dtype=float)
                diff = p_next - center
                distance = float(np.linalg.norm(diff))
                safe_radius = obstacle.radius + params.obstacle_safety_distance + extra_safety_margin
                near_radius = safe_radius + params.obstacle_near_margin
                if distance >= near_radius:
                    continue

                near_count += 1
                if distance < safe_radius:
                    collision_count += 1
                outward = _unit(diff, positions[i] - center)
                pressure = min((near_radius - distance) / max(params.obstacle_near_margin, 1e-9), 1.0)
                needed = max(near_radius - distance, 0.0) / max(params.dt, 1e-9)
                u[i] += (0.34 + 0.52 * pressure) * needed * outward
                correction_count += 1

    return u, correction_count, near_count, collision_count


def compute_svt_metrics(positions: np.ndarray, center: np.ndarray, params: SimulationParams, tube_width: float | None = None) -> dict[str, float]:
    rel = positions - center
    radii = np.linalg.norm(rel, axis=1)
    radius_error = np.abs(radii - params.enclosing_radius)
    angles = np.arctan2(rel[:, 1], rel[:, 0])
    gaps = _angle_gaps(angles)
    max_gap_deg = float(np.rad2deg(gaps.max())) if len(gaps) else float("nan")
    gap_std_deg = float(np.rad2deg(gaps.std())) if len(gaps) else float("nan")
    z_layer = params.enclosing_radius * params.vertical_fraction
    vertical_error = float(abs(np.mean(np.abs(rel[:, 2])) - z_layer))
    signs = np.sign(rel[:, 2])
    if np.all(signs >= 0) or np.all(signs <= 0):
        vertical_error += z_layer
    width = params.tube_width if tube_width is None else tube_width
    tube_violations = int(np.sum((radii < params.enclosing_radius - width) | (radii > params.enclosing_radius + width)))
    return {
        "radius_error_mean": float(radius_error.mean()),
        "radius_error_max": float(radius_error.max()),
        "max_gap_deg": max_gap_deg,
        "gap_std_deg": gap_std_deg,
        "vertical_error": vertical_error,
        "tube_violations": tube_violations,
    }


def pairwise_metrics(positions: np.ndarray, params: SimulationParams, safety_distance: float | None = None) -> tuple[float, int, int]:
    safety_distance = params.safety_distance if safety_distance is None else safety_distance
    min_d = float("inf")
    near = 0
    collisions = 0
    for i in range(len(positions)):
        for j in range(i + 1, len(positions)):
            d = float(np.linalg.norm(positions[i] - positions[j]))
            min_d = min(min_d, d)
            near += int(d < params.near_miss_distance)
            collisions += int(d < safety_distance)
    return min_d, near, collisions


def method_flags(method: str) -> dict[str, bool]:
    if method in ("apf_dvpf", "apf_dvpf_delayed"):
        return {"prediction": False, "svt": False, "fixed": False, "planar": False, "safety": True, "dynamic_slots": False, "adaptive_margin": False}
    if method == "no_prediction_svt":
        return {"prediction": False, "svt": True, "fixed": False, "planar": False, "safety": True, "dynamic_slots": True, "adaptive_margin": True}
    if method == "fixed_virtual_points":
        return {"prediction": True, "svt": False, "fixed": True, "planar": False, "safety": True, "dynamic_slots": False, "adaptive_margin": True}
    if method == "heuristic_svt":
        return {"prediction": True, "svt": True, "fixed": False, "planar": False, "safety": True, "dynamic_slots": False, "adaptive_margin": True}
    if method == "prediction_planar_ring":
        return {"prediction": True, "svt": False, "fixed": False, "planar": True, "safety": True, "dynamic_slots": False, "adaptive_margin": True}
    if method == "proposed":
        return {"prediction": True, "svt": True, "fixed": False, "planar": False, "safety": True, "dynamic_slots": True, "adaptive_margin": True}
    if method == "proposed_fixed_margin":
        return {"prediction": True, "svt": True, "fixed": False, "planar": False, "safety": True, "dynamic_slots": True, "adaptive_margin": False}
    if method == "proposed_no_safety":
        return {"prediction": True, "svt": True, "fixed": False, "planar": False, "safety": False, "dynamic_slots": True, "adaptive_margin": True}
    raise ValueError(f"unknown method: {method}")


def run_single(
    scenario: str,
    method: str,
    seed: int = 0,
    params: SimulationParams = DEFAULT_PARAMS,
) -> tuple[pd.DataFrame, pd.DataFrame, pd.DataFrame]:
    scenario = canonical_scenario(scenario)
    if scenario not in SCENARIOS:
        raise ValueError(f"unknown scenario: {scenario}")
    if method not in METHODS:
        raise ValueError(f"unknown method: {method}")

    flags = method_flags(method)
    n_steps = int(params.duration / params.dt)
    positions = initial_positions(seed, scenario, params)
    target0, _ = target_state(0.0, scenario, params)
    initial_heading = target0 - positions
    initial_horizontal = np.linalg.norm(initial_heading[:, :2], axis=1)
    yaw_state = np.arctan2(initial_heading[:, 1], initial_heading[:, 0])
    pitch_state = np.arctan2(initial_heading[:, 2], initial_horizontal)
    prev_u = np.zeros_like(positions)
    prev_slot_assignment = np.arange(params.n_uuv, dtype=int)
    measurement_rng = np.random.default_rng(100_000 + seed)
    history: list[tuple[float, np.ndarray]] = []
    rows: list[dict[str, float]] = []
    traj_rows: list[dict[str, float]] = []

    total_path = 0.0
    energy = 0.0
    safety_corrections = 0
    obstacle_corrections = 0
    obstacle_near_events = 0
    obstacle_collision_events = 0
    speed_violations = 0
    pre_projection_speed_clips = 0
    physical_limit_steps = 0
    accel_limit_corrections = 0
    turn_limit_corrections = 0
    pitch_rate_limit_corrections = 0
    pitch_angle_limit_corrections = 0
    vertical_speed_limit_corrections = 0
    max_command_accel = 0.0
    max_yaw_rate = 0.0
    max_pitch_rate = 0.0
    max_vertical_speed = 0.0
    min_turn_radius_observed = math.inf
    total_switch_count = 0
    assignment_cost_sum = 0.0
    slot_stat_steps = 0
    start = time.perf_counter()

    for step in range(n_steps + 1):
        t = step * params.dt
        target_pos, target_vel = target_state(t, scenario, params)
        actual_observation_delay = observation_delay_at(t, scenario, params)
        obs_t = max(0.0, t - actual_observation_delay)
        observed_target_pos, _ = target_state(obs_t, scenario, params)
        if params.measurement_noise_std > 0.0:
            observed_target_pos = observed_target_pos + measurement_rng.normal(0.0, params.measurement_noise_std, size=3)
        history.append((obs_t, observed_target_pos.copy()))
        center, center_vel, pred_uncertainty, pred_residual, pred_maneuver = predicted_center(history, params, flags["prediction"])
        reference_horizon = params.prediction_horizon if flags["prediction"] else 0.0
        reference_t = min(params.duration, obs_t + reference_horizon)
        prediction_reference_pos, _ = target_state(reference_t, scenario, params)
        center_current_error = float(np.linalg.norm(center - target_pos))
        observation_current_error = float(np.linalg.norm(observed_target_pos - target_pos))
        prediction_reference_error = float(np.linalg.norm(center - prediction_reference_pos))
        slot_stats = {
            "assignment_cost": 0.0,
            "switch_count": 0.0,
            "mean_slot_distance": 0.0,
            "max_slot_distance": 0.0,
        }

        if flags["fixed"]:
            u_nom = fixed_point_control(positions, center, center_vel, prev_u, scenario, t, params)
        elif flags["planar"]:
            u_nom = planar_ring_control(positions, center, center_vel, prev_u, scenario, t, params)
        elif flags["svt"]:
            u_nom, prev_slot_assignment, slot_stats = svt_nominal_control(
                positions,
                center,
                center_vel,
                prev_u,
                prev_slot_assignment,
                scenario,
                t,
                params,
                flags["dynamic_slots"],
            )
            total_switch_count += int(slot_stats["switch_count"])
            assignment_cost_sum += float(slot_stats["assignment_cost"])
            slot_stat_steps += 1
        else:
            u_nom = apf_control(positions, center, prev_u, scenario, t, params)

        currents = np.vstack([current_field(t, p, scenario, params) for p in positions])
        if scenario in ("current", "combined_stress"):
            extra_safety_margin = params.current_safety_margin
        elif scenario in ("maneuver", "delay"):
            extra_safety_margin = params.disturbance_safety_margin
        else:
            extra_safety_margin = 0.0
        adaptive_safety_margin = params.safety_uncertainty_gain * pred_uncertainty if flags["adaptive_margin"] else 0.0
        extra_safety_margin += adaptive_safety_margin
        effective_safe_distance = params.safety_distance + adaptive_safety_margin
        u_safe, n_corr, n_speed = apply_pairwise_safety(
            positions,
            u_nom,
            params,
            flags["safety"],
            currents,
            extra_safety_margin,
            effective_safe_distance,
        )
        safety_corrections += n_corr
        u_safe, obs_corr, obs_near, obs_collisions = apply_static_obstacle_safety(
            positions,
            u_safe,
            scenario,
            params,
            currents,
            adaptive_safety_margin,
        )
        obstacle_corrections += obs_corr
        obstacle_near_events += obs_near
        obstacle_collision_events += obs_collisions
        pre_projection_speed_clips += n_speed
        u_exec, next_yaw_state, next_pitch_state, physical_stats = enforce_uuv_physical_limits(
            prev_u,
            u_safe,
            yaw_state,
            pitch_state,
            params,
        )
        physical_limit_steps += int(physical_stats["physical_limit_step_count"])
        accel_limit_corrections += int(physical_stats["accel_limit_step_count"])
        turn_limit_corrections += int(physical_stats["turn_limit_step_count"])
        pitch_rate_limit_corrections += int(physical_stats["pitch_rate_limit_step_count"])
        pitch_angle_limit_corrections += int(physical_stats["pitch_angle_limit_step_count"])
        vertical_speed_limit_corrections += int(physical_stats["vertical_speed_limit_step_count"])
        max_command_accel = max(max_command_accel, float(physical_stats["max_command_accel"]))
        max_yaw_rate = max(max_yaw_rate, float(physical_stats["max_yaw_rate"]))
        max_pitch_rate = max(max_pitch_rate, float(physical_stats["max_pitch_rate"]))
        max_vertical_speed = max(max_vertical_speed, float(physical_stats["max_vertical_speed"]))
        if math.isfinite(float(physical_stats["min_turn_radius_observed"])):
            min_turn_radius_observed = min(min_turn_radius_observed, float(physical_stats["min_turn_radius_observed"]))
        velocities_ground = u_exec + currents
        actual_speed_violations = int(np.sum(np.linalg.norm(u_exec, axis=1) > params.max_uuv_speed + 1e-9))
        speed_violations += actual_speed_violations

        effective_tube_width = params.tube_width
        if flags["adaptive_margin"]:
            effective_tube_width += params.tube_uncertainty_gain * pred_uncertainty
        metrics = compute_svt_metrics(positions, center, params, effective_tube_width)
        min_pair, near_count, collisions = pairwise_metrics(positions, params, effective_safe_distance)
        effective_obstacle_safety_distance = params.obstacle_safety_distance + adaptive_safety_margin
        min_obstacle_clearance, obstacle_near_count, obstacle_collision_count = obstacle_metrics(
            positions,
            scenario,
            params,
            effective_obstacle_safety_distance,
        )
        protection_clearance = float(np.linalg.norm(target_pos) - params.protection_radius)
        rows.append(
            {
                "t": t,
                "scenario": scenario,
                "method": method,
                "seed": seed,
                **metrics,
                "min_pair_distance": min_pair,
                "pair_safety_margin": min_pair - effective_safe_distance,
                "near_pair_count": near_count,
                "collision_count": collisions,
                "min_obstacle_clearance": min_obstacle_clearance,
                "effective_obstacle_safety_distance": effective_obstacle_safety_distance,
                "obstacle_safety_margin": min_obstacle_clearance - effective_obstacle_safety_distance,
                "obstacle_near_count": obstacle_near_count,
                "obstacle_collision_count": obstacle_collision_count,
                "speed_violation_step_count": actual_speed_violations,
                "pre_projection_speed_clip_count": n_speed,
                **physical_stats,
                "protection_clearance": protection_clearance,
                "center_current_error": center_current_error,
                "observation_current_error": observation_current_error,
                "prediction_reference_error": prediction_reference_error,
                "prediction_uncertainty": pred_uncertainty,
                "prediction_residual": pred_residual,
                "prediction_maneuver": pred_maneuver,
                "effective_tube_width": effective_tube_width,
                "effective_safe_distance": effective_safe_distance,
                "extra_safety_margin": extra_safety_margin,
                "observation_delay": actual_observation_delay,
                "assignment_cost": slot_stats["assignment_cost"],
                "switch_count": slot_stats["switch_count"],
                "mean_slot_distance": slot_stats["mean_slot_distance"],
                "max_slot_distance": slot_stats["max_slot_distance"],
                "target_x": target_pos[0],
                "target_y": target_pos[1],
                "target_z": target_pos[2],
                "center_x": center[0],
                "center_y": center[1],
                "center_z": center[2],
            }
        )

        for i, p in enumerate(positions):
            traj_rows.append(
                {
                    "t": t,
                    "scenario": scenario,
                    "method": method,
                    "seed": seed,
                    "agent": i,
                    "x": p[0],
                    "y": p[1],
                    "z": p[2],
                    "command_u": u_exec[i, 0],
                    "command_v": u_exec[i, 1],
                    "command_w": u_exec[i, 2],
                    "command_speed": float(np.linalg.norm(u_exec[i])),
                    "ground_speed": float(np.linalg.norm(velocities_ground[i])),
                    "yaw": next_yaw_state[i],
                    "pitch": next_pitch_state[i],
                    "target_x": target_pos[0],
                    "target_y": target_pos[1],
                    "target_z": target_pos[2],
                    "slot": int(prev_slot_assignment[i]) if flags["svt"] else -1,
                }
            )

        if step == n_steps:
            break

        positions = positions + params.dt * velocities_ground
        total_path += float(np.sum(np.linalg.norm(velocities_ground, axis=1)) * params.dt)
        energy += float(np.sum(np.linalg.norm(u_exec, axis=1) ** 2) * params.dt)
        prev_u = u_exec
        yaw_state = next_yaw_state
        pitch_state = next_pitch_state

    elapsed = time.perf_counter() - start
    series = pd.DataFrame(rows)
    traj = pd.DataFrame(traj_rows)
    summary = summarize_single(series, params)
    summary["total_path"] = total_path
    summary["control_energy"] = energy
    summary["safety_corrections"] = safety_corrections
    summary["obstacle_corrections"] = obstacle_corrections
    summary["obstacle_near_events"] = obstacle_near_events
    summary["obstacle_collision_events"] = obstacle_collision_events
    summary["speed_violations"] = speed_violations
    summary["pre_projection_speed_clips"] = pre_projection_speed_clips
    summary["physical_limit_steps"] = physical_limit_steps
    summary["accel_limit_corrections"] = accel_limit_corrections
    summary["turn_limit_corrections"] = turn_limit_corrections
    summary["pitch_rate_limit_corrections"] = pitch_rate_limit_corrections
    summary["pitch_angle_limit_corrections"] = pitch_angle_limit_corrections
    summary["vertical_speed_limit_corrections"] = vertical_speed_limit_corrections
    summary["max_command_accel"] = max_command_accel
    summary["max_yaw_rate"] = max_yaw_rate
    summary["max_pitch_rate"] = max_pitch_rate
    summary["max_vertical_speed"] = max_vertical_speed
    summary["min_turn_radius_observed"] = min_turn_radius_observed if math.isfinite(min_turn_radius_observed) else math.nan
    summary["total_switch_count"] = total_switch_count
    summary["mean_assignment_cost"] = assignment_cost_sum / max(slot_stat_steps, 1)
    summary["avg_step_compute_ms"] = elapsed * 1000.0 / max(n_steps, 1)
    summary_df = pd.DataFrame([summary])
    return series, traj, summary_df


def summarize_single(series: pd.DataFrame, params: SimulationParams) -> dict[str, float]:
    tail = series[series["t"] >= series["t"].max() - 20.0]
    stable = (
        (series["radius_error_mean"] < params.radius_tol)
        & (series["max_gap_deg"] < params.max_gap_tol_deg)
        & (series["vertical_error"] < params.vertical_tol)
    ).to_numpy()
    formation_time = math.nan
    window = params.stable_window_steps
    for idx in range(0, len(stable) - window + 1):
        if stable[idx : idx + window].all():
            formation_time = float(series.iloc[idx]["t"])
            break

    return {
        "scenario": str(series.iloc[0]["scenario"]),
        "method": str(series.iloc[0]["method"]),
        "seed": int(series.iloc[0]["seed"]),
        "formation_time": formation_time,
        "tail_radius_error": float(tail["radius_error_mean"].mean()),
        "tail_max_gap_deg": float(tail["max_gap_deg"].mean()),
        "tail_gap_std_deg": float(tail["gap_std_deg"].mean()),
        "tail_vertical_error": float(tail["vertical_error"].mean()),
        "tail_center_current_error": float(tail["center_current_error"].mean()),
        "tail_observation_current_error": float(tail["observation_current_error"].mean()),
        "tail_prediction_reference_error": float(tail["prediction_reference_error"].mean()),
        "tail_prediction_uncertainty": float(tail["prediction_uncertainty"].mean()),
        "tail_prediction_residual": float(tail["prediction_residual"].mean()),
        "tail_prediction_maneuver": float(tail["prediction_maneuver"].mean()),
        "tail_effective_tube_width": float(tail["effective_tube_width"].mean()),
        "tail_effective_safe_distance": float(tail["effective_safe_distance"].mean()),
        "tail_extra_safety_margin": float(tail["extra_safety_margin"].mean()),
        "tail_assignment_cost": float(tail["assignment_cost"].mean()),
        "tail_switch_count": float(tail["switch_count"].mean()),
        "tail_mean_slot_distance": float(tail["mean_slot_distance"].mean()),
        "tail_max_slot_distance": float(tail["max_slot_distance"].mean()),
        "tail_observation_delay": float(tail["observation_delay"].mean()),
        "tube_violation_steps": int((series["tube_violations"] > 0).sum()),
        "min_pair_distance": float(series["min_pair_distance"].min()),
        "min_pair_safety_margin": float(series["pair_safety_margin"].min()),
        "near_pair_steps": int((series["near_pair_count"] > 0).sum()),
        "collision_steps": int((series["collision_count"] > 0).sum()),
        "min_obstacle_clearance": float(series["min_obstacle_clearance"].min()),
        "min_obstacle_safety_margin": float(series["obstacle_safety_margin"].min()),
        "tail_effective_obstacle_safety_distance": float(tail["effective_obstacle_safety_distance"].mean()),
        "obstacle_near_steps": int((series["obstacle_near_count"] > 0).sum()),
        "obstacle_collision_steps": int((series["obstacle_collision_count"] > 0).sum()),
        "min_protection_clearance": float(series["protection_clearance"].min()),
        "pass": bool(
            not math.isnan(formation_time)
            and (series["min_pair_distance"] >= series["effective_safe_distance"] - 1e-6).all()
            and (series["min_obstacle_clearance"] >= series["effective_obstacle_safety_distance"] - 1e-6).all()
            and tail["max_gap_deg"].mean() < params.max_gap_tol_deg
        ),
    }


def summarize_runs(summaries: Iterable[pd.DataFrame]) -> pd.DataFrame:
    all_summaries = pd.concat(list(summaries), ignore_index=True)
    numeric = [
        "formation_time",
        "tail_radius_error",
        "tail_max_gap_deg",
        "tail_gap_std_deg",
        "tail_vertical_error",
        "tail_center_current_error",
        "tail_observation_current_error",
        "tail_prediction_reference_error",
        "tail_prediction_uncertainty",
        "tail_prediction_residual",
        "tail_prediction_maneuver",
        "tail_effective_tube_width",
        "tail_effective_safe_distance",
        "tail_extra_safety_margin",
        "tail_assignment_cost",
        "tail_switch_count",
        "tail_mean_slot_distance",
        "tail_max_slot_distance",
        "tail_observation_delay",
        "tube_violation_steps",
        "min_pair_distance",
        "min_pair_safety_margin",
        "near_pair_steps",
        "collision_steps",
        "min_obstacle_clearance",
        "min_obstacle_safety_margin",
        "tail_effective_obstacle_safety_distance",
        "obstacle_near_steps",
        "obstacle_collision_steps",
        "total_path",
        "control_energy",
        "safety_corrections",
        "obstacle_corrections",
        "obstacle_near_events",
        "obstacle_collision_events",
        "speed_violations",
        "pre_projection_speed_clips",
        "physical_limit_steps",
        "accel_limit_corrections",
        "turn_limit_corrections",
        "pitch_rate_limit_corrections",
        "pitch_angle_limit_corrections",
        "vertical_speed_limit_corrections",
        "max_command_accel",
        "max_yaw_rate",
        "max_pitch_rate",
        "max_vertical_speed",
        "min_turn_radius_observed",
        "total_switch_count",
        "mean_assignment_cost",
        "avg_step_compute_ms",
        "min_protection_clearance",
    ]
    grouped = all_summaries.groupby(["scenario", "method"], dropna=False)
    rows = []
    for (scenario, method), grp in grouped:
        row = {
            "scenario": scenario,
            "method": method,
            "runs": len(grp),
            "pass_rate": float(grp["pass"].mean()),
        }
        for col in numeric:
            row[f"{col}_mean"] = float(grp[col].mean())
            row[f"{col}_std"] = float(grp[col].std(ddof=0))
        rows.append(row)
    return pd.DataFrame(rows).sort_values(["scenario", "method"]).reset_index(drop=True)


def with_prediction_horizon(params: SimulationParams, horizon: float) -> SimulationParams:
    return replace(params, prediction_horizon=horizon)
