from __future__ import annotations

import argparse
from dataclasses import replace
import math
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from svt_study.simulation import (  # noqa: E402
    DEFAULT_PARAMS,
    SCENARIOS,
    SimulationParams,
    canonical_scenario,
    current_field,
    layered_directions,
    run_single,
    static_obstacles,
    suspended_obstacles,
    summarize_runs,
    with_prediction_horizon,
)

matplotlib.rcParams.update(
    {
        "pdf.fonttype": 42,
        "svg.fonttype": "none",
        "font.size": 9,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "legend.frameon": False,
    }
)

MAIN_METHODS = ("apf_dvpf_delayed", "fixed_virtual_points", "heuristic_svt", "no_prediction_svt", "proposed")
ABLATION_METHODS = ("proposed", "no_prediction_svt", "heuristic_svt", "proposed_fixed_margin", "proposed_no_safety")
DEFAULT_SEEDS = tuple(range(20))
VISUAL_SCENARIO = "combined_stress"
DEFAULT_OUTPUT_DIR = ROOT / "results" / "current"
OBSTACLE_BODY = "#7E949B"
OBSTACLE_EDGE = "#49636B"
OBSTACLE_SAFE = "#B88963"
SEABED_CONTOUR = "#AEB8BC"
SUSPENDED_BODY = "#C58C63"
SUSPENDED_EDGE = "#8A5E42"
SVT_BOUNDARY = "#3A3A3A"
METHOD_LABELS = {
    "apf_dvpf_delayed": "APF/DVPF",
    "fixed_virtual_points": "Fixed points",
    "heuristic_svt": "Heuristic SVT",
    "no_prediction_svt": "No prediction",
    "proposed": "Proposed",
    "proposed_fixed_margin": "w/o adaptive margin",
    "proposed_no_safety": "w/o safety projection",
}


def _paper_static_obstacles(scenario: str, params: SimulationParams):
    return static_obstacles(scenario, params)[:1]


def _paper_suspended_obstacles(scenario: str, params: SimulationParams):
    obstacles = suspended_obstacles(scenario, params)
    if len(obstacles) >= 2:
        return obstacles[1:2]
    return obstacles[:1]

REPORT_COLUMNS = [
    "scenario",
    "method",
    "runs",
    "pass_rate",
    "formation_time_mean",
    "tail_radius_error_mean",
    "tail_max_gap_deg_mean",
    "tail_vertical_error_mean",
    "tail_center_current_error_mean",
    "tail_prediction_reference_error_mean",
    "tail_prediction_uncertainty_mean",
    "tail_effective_tube_width_mean",
    "tail_effective_safe_distance_mean",
    "tail_effective_obstacle_safety_distance_mean",
    "tail_extra_safety_margin_mean",
    "total_switch_count_mean",
    "mean_assignment_cost_mean",
    "tail_mean_slot_distance_mean",
    "min_pair_distance_mean",
    "min_pair_safety_margin_mean",
    "collision_steps_mean",
    "min_obstacle_clearance_mean",
    "min_obstacle_safety_margin_mean",
    "obstacle_collision_steps_mean",
    "speed_violations_mean",
    "max_command_accel_mean",
    "max_yaw_rate_mean",
    "max_pitch_rate_mean",
    "max_vertical_speed_mean",
    "min_turn_radius_observed_mean",
    "total_path_mean",
    "avg_step_compute_ms_mean",
]


def save_pub_figure(fig, fig_dir: Path, stem: str, dpi: int = 320) -> None:
    fig_dir.mkdir(parents=True, exist_ok=True)
    fig.savefig(fig_dir / f"{stem}.png", dpi=dpi, bbox_inches="tight")
    fig.savefig(fig_dir / f"{stem}.pdf", bbox_inches="tight")


def write_run_files(
    run_dir: Path,
    stem: str,
    series: pd.DataFrame,
    traj: pd.DataFrame,
    summary: pd.DataFrame,
    save_raw: bool,
) -> None:
    if save_raw:
        series.to_csv(run_dir / f"{stem}_timeseries.csv", index=False)
        traj.to_csv(run_dir / f"{stem}_trajectory.csv", index=False)
    summary.to_csv(run_dir / f"{stem}_summary.csv", index=False)


def run_matrix(
    out_dir: Path,
    seeds: tuple[int, ...],
    scenarios: tuple[str, ...],
    methods: tuple[str, ...],
    params: SimulationParams = DEFAULT_PARAMS,
    save_raw: bool = False,
) -> pd.DataFrame:
    run_dir = out_dir / "runs"
    run_dir.mkdir(parents=True, exist_ok=True)
    summaries = []
    for scenario in scenarios:
        for method in methods:
            for seed in seeds:
                series, traj, summary = run_single(scenario, method, seed, params)
                stem = f"{scenario}_{method}_seed{seed}"
                write_run_files(run_dir, stem, series, traj, summary, save_raw)
                summaries.append(summary)
                print(f"done {stem}")
    summary_all = pd.concat(summaries, ignore_index=True)
    summary_all.to_csv(out_dir / "all_run_summaries.csv", index=False)
    aggregate = summarize_runs(summaries)
    aggregate.to_csv(out_dir / "main_comparison_summary.csv", index=False)
    return summary_all


def aggregate_sweep(runs: pd.DataFrame, value_column: str) -> pd.DataFrame:
    metrics = {
        "pass_rate": ("pass", "mean"),
        "formation_time_mean": ("formation_time", "mean"),
        "tail_radius_error_mean": ("tail_radius_error", "mean"),
        "tail_max_gap_deg_mean": ("tail_max_gap_deg", "mean"),
        "tail_vertical_error_mean": ("tail_vertical_error", "mean"),
        "tail_center_current_error_mean": ("tail_center_current_error", "mean"),
        "tail_prediction_reference_error_mean": ("tail_prediction_reference_error", "mean"),
        "tail_prediction_uncertainty_mean": ("tail_prediction_uncertainty", "mean"),
        "tail_effective_tube_width_mean": ("tail_effective_tube_width", "mean"),
        "tail_effective_safe_distance_mean": ("tail_effective_safe_distance", "mean"),
        "tail_extra_safety_margin_mean": ("tail_extra_safety_margin", "mean"),
        "total_switch_count_mean": ("total_switch_count", "mean"),
        "mean_assignment_cost_mean": ("mean_assignment_cost", "mean"),
        "tail_mean_slot_distance_mean": ("tail_mean_slot_distance", "mean"),
        "min_pair_distance_mean": ("min_pair_distance", "mean"),
        "min_obstacle_clearance_mean": ("min_obstacle_clearance", "mean"),
        "control_energy_mean": ("control_energy", "mean"),
        "collision_steps_mean": ("collision_steps", "mean"),
        "speed_violations_mean": ("speed_violations", "mean"),
        "max_command_accel_mean": ("max_command_accel", "mean"),
        "max_yaw_rate_mean": ("max_yaw_rate", "mean"),
        "max_pitch_rate_mean": ("max_pitch_rate", "mean"),
        "max_vertical_speed_mean": ("max_vertical_speed", "mean"),
        "min_turn_radius_observed_mean": ("min_turn_radius_observed", "mean"),
        "total_path_mean": ("total_path", "mean"),
    }
    return runs.groupby(value_column).agg(**metrics).reset_index()


def run_horizon_sweep(out_dir: Path, seeds: tuple[int, ...], horizons: tuple[float, ...]) -> pd.DataFrame:
    rows = []
    run_dir = out_dir / "runs"
    run_dir.mkdir(exist_ok=True)
    for horizon in horizons:
        params = with_prediction_horizon(DEFAULT_PARAMS, horizon)
        for seed in seeds:
            method = "no_prediction_svt" if horizon == 0 else "proposed"
            series, traj, summary = run_single("maneuver", method, seed, params)
            row = summary.iloc[0].to_dict()
            row["prediction_horizon"] = horizon
            rows.append(row)
            if seed == seeds[0]:
                stem = f"horizon_{horizon:g}_seed{seed}"
                series.to_csv(run_dir / f"{stem}_timeseries.csv", index=False)
                traj.to_csv(run_dir / f"{stem}_trajectory.csv", index=False)
            print(f"done horizon={horizon:g} seed={seed}")
    sweep = pd.DataFrame(rows)
    sweep.to_csv(out_dir / "prediction_horizon_sensitivity_runs.csv", index=False)
    agg = aggregate_sweep(sweep, "prediction_horizon")
    agg.to_csv(out_dir / "prediction_horizon_sensitivity.csv", index=False)
    return agg


def run_param_sweep(
    out_dir: Path,
    seeds: tuple[int, ...],
    sweep_name: str,
    value_column: str,
    values: tuple[float, ...] | tuple[bool, ...],
    scenario: str,
    method: str,
    params_for_value,
) -> pd.DataFrame:
    rows = []
    for value in values:
        params = params_for_value(value)
        for seed in seeds:
            _, _, summary = run_single(scenario, method, seed, params)
            row = summary.iloc[0].to_dict()
            row[value_column] = value
            rows.append(row)
            print(f"done {sweep_name}={value} seed={seed}")
    runs = pd.DataFrame(rows)
    runs.to_csv(out_dir / f"{sweep_name}_runs.csv", index=False)
    agg = aggregate_sweep(runs, value_column)
    agg.to_csv(out_dir / f"{sweep_name}.csv", index=False)
    return agg


def run_current_compensation_scale_grid(out_dir: Path, seeds: tuple[int, ...]) -> pd.DataFrame:
    rows = []
    for scale in (1.0, 2.0, 3.0, 4.0):
        for compensation in (True, False):
            for seed in seeds:
                params = replace(DEFAULT_PARAMS, current_scale=scale, current_compensation=compensation)
                _, _, summary = run_single("current", "proposed", seed, params)
                row = summary.iloc[0].to_dict()
                row["current_scale"] = scale
                row["current_compensation"] = compensation
                rows.append(row)
                print(f"done current_compensation_scale_grid scale={scale} compensation={compensation} seed={seed}")
    runs = pd.DataFrame(rows)
    runs.to_csv(out_dir / "current_compensation_scale_grid_runs.csv", index=False)
    agg = (
        runs.groupby(["current_scale", "current_compensation"])
        .agg(
            pass_rate=("pass", "mean"),
            formation_time_mean=("formation_time", "mean"),
            tail_radius_error_mean=("tail_radius_error", "mean"),
            tail_max_gap_deg_mean=("tail_max_gap_deg", "mean"),
            tail_vertical_error_mean=("tail_vertical_error", "mean"),
            min_pair_distance_mean=("min_pair_distance", "mean"),
            collision_steps_mean=("collision_steps", "mean"),
            max_command_accel_mean=("max_command_accel", "mean"),
            max_yaw_rate_mean=("max_yaw_rate", "mean"),
            max_pitch_rate_mean=("max_pitch_rate", "mean"),
            max_vertical_speed_mean=("max_vertical_speed", "mean"),
            min_turn_radius_observed_mean=("min_turn_radius_observed", "mean"),
            total_path_mean=("total_path", "mean"),
        )
        .reset_index()
    )
    agg.to_csv(out_dir / "current_compensation_scale_grid.csv", index=False)
    return agg


def run_speed_current_heatmap(out_dir: Path, seeds: tuple[int, ...]) -> pd.DataFrame:
    rows = []
    speed_ratios = (0.4, 0.6, 0.7, 0.8, 0.9)
    current_intensities = (0.0, 0.1, 0.2, 0.3, 0.4)
    for speed_ratio in speed_ratios:
        for current_intensity in current_intensities:
            params = replace(
                DEFAULT_PARAMS,
                max_uuv_speed=DEFAULT_PARAMS.target_speed / speed_ratio,
                current_scale=current_intensity / 0.15 if current_intensity > 0.0 else 0.0,
            )
            for seed in seeds:
                _, _, summary = run_single("combined_stress", "proposed", seed, params)
                row = summary.iloc[0].to_dict()
                row["target_speed_ratio"] = speed_ratio
                row["current_intensity"] = current_intensity
                rows.append(row)
                print(f"done speed_current_heatmap ratio={speed_ratio} current={current_intensity} seed={seed}")
    runs = pd.DataFrame(rows)
    runs.to_csv(out_dir / "speed_current_heatmap_runs.csv", index=False)
    agg = (
        runs.groupby(["target_speed_ratio", "current_intensity"])
        .agg(
            pass_rate=("pass", "mean"),
            formation_time_mean=("formation_time", "mean"),
            tail_radius_error_mean=("tail_radius_error", "mean"),
            tail_max_gap_deg_mean=("tail_max_gap_deg", "mean"),
            min_pair_distance_mean=("min_pair_distance", "mean"),
            min_obstacle_clearance_mean=("min_obstacle_clearance", "mean"),
            control_energy_mean=("control_energy", "mean"),
        )
        .reset_index()
    )
    agg.to_csv(out_dir / "speed_current_heatmap.csv", index=False)
    return agg


def run_publication_sweeps(out_dir: Path, seeds: tuple[int, ...]) -> dict[str, pd.DataFrame]:
    sweeps_dir = out_dir / "sweeps"
    sweeps_dir.mkdir(parents=True, exist_ok=True)

    results = {
        "prediction_horizon_sensitivity": run_horizon_sweep(out_dir, seeds, (0.0, 1.0, 3.0, 5.0, 8.0)),
        "observation_delay_sensitivity": run_param_sweep(
            sweeps_dir,
            seeds,
            "observation_delay_sensitivity",
            "observation_delay",
            (0.0, 0.5, 1.0, 1.5, 2.0),
            "delay",
            "proposed",
            lambda value: replace(DEFAULT_PARAMS, observation_delay=float(value)),
        ),
        "speed_ratio_sensitivity": run_param_sweep(
            sweeps_dir,
            seeds,
            "speed_ratio_sensitivity",
            "speed_ratio",
            (1.2, 1.5, 1.8, 2.0),
            "maneuver",
            "proposed",
            lambda value: replace(DEFAULT_PARAMS, max_uuv_speed=DEFAULT_PARAMS.target_speed * float(value)),
        ),
        "current_scale_sensitivity": run_param_sweep(
            sweeps_dir,
            seeds,
            "current_scale_sensitivity",
            "current_scale",
            (0.0, 1.0, 2.0, 3.0),
            "current",
            "proposed",
            lambda value: replace(DEFAULT_PARAMS, current_scale=float(value)),
        ),
        "current_compensation_ablation": run_param_sweep(
            sweeps_dir,
            seeds,
            "current_compensation_ablation",
            "current_compensation",
            (True, False),
            "current",
            "proposed",
            lambda value: replace(DEFAULT_PARAMS, current_compensation=bool(value)),
        ),
        "measurement_noise_sensitivity": run_param_sweep(
            sweeps_dir,
            seeds,
            "measurement_noise_sensitivity",
            "measurement_noise_std",
            (0.0, 0.25, 0.5, 1.0),
            "maneuver",
            "proposed",
            lambda value: replace(DEFAULT_PARAMS, measurement_noise_std=float(value)),
        ),
        "current_compensation_scale_grid": run_current_compensation_scale_grid(sweeps_dir, seeds),
        "speed_current_heatmap": run_speed_current_heatmap(sweeps_dir, tuple(seeds[:10] if len(seeds) > 10 else seeds)),
    }
    sensitivity_summary = pd.concat(
        [df.assign(sweep=name) for name, df in results.items() if name != "speed_current_heatmap"],
        ignore_index=True,
        sort=False,
    )
    sensitivity_summary.to_csv(out_dir / "sensitivity_summary.csv", index=False)
    return results


def plot_representative(out_dir: Path) -> None:
    series, traj, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)

    fig = plt.figure(figsize=(14, 10))
    ax3d = fig.add_subplot(2, 2, 1, projection="3d")
    target = series[["target_x", "target_y", "target_z"]].drop_duplicates().to_numpy()
    final_center = series[["center_x", "center_y", "center_z"]].to_numpy()[-1]
    ax3d.plot(target[:, 0], target[:, 1], target[:, 2], "k--", label="target")
    _plot_static_obstacles_3d(ax3d, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _plot_svt_wireframe_3d(ax3d, final_center, DEFAULT_PARAMS)
    for agent, grp in traj.groupby("agent"):
        ax3d.plot(grp["x"], grp["y"], grp["z"])
    rep_x = np.r_[target[:, 0], traj["x"].to_numpy(), final_center[0] - DEFAULT_PARAMS.enclosing_radius, final_center[0] + DEFAULT_PARAMS.enclosing_radius]
    rep_y = np.r_[target[:, 1], traj["y"].to_numpy(), final_center[1] - DEFAULT_PARAMS.enclosing_radius, final_center[1] + DEFAULT_PARAMS.enclosing_radius]
    rep_z = np.r_[target[:, 2], traj["z"].to_numpy(), final_center[2] - DEFAULT_PARAMS.enclosing_radius, final_center[2] + DEFAULT_PARAMS.enclosing_radius]
    for obstacle in static_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS):
        rep_x = np.r_[rep_x, obstacle.center[0] - obstacle.base_radius, obstacle.center[0] + obstacle.base_radius]
        rep_y = np.r_[rep_y, obstacle.center[1] - obstacle.base_radius, obstacle.center[1] + obstacle.base_radius]
        rep_z = np.r_[rep_z, obstacle.base_z, obstacle.peak_z]
    for obstacle in suspended_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS):
        center_obs = np.array(obstacle.center, dtype=float)
        safe_r = obstacle.radius + DEFAULT_PARAMS.obstacle_safety_distance
        rep_x = np.r_[rep_x, center_obs[0] - safe_r, center_obs[0] + safe_r]
        rep_y = np.r_[rep_y, center_obs[1] - safe_r, center_obs[1] + safe_r]
        rep_z = np.r_[rep_z, center_obs[2] - safe_r, center_obs[2] + safe_r]
    xlim, ylim, zlim = _readable_scene_limits(rep_x, rep_y, rep_z)
    _set_readable_3d_box(ax3d, xlim, ylim, zlim)
    _plot_current_field_3d(ax3d, VISUAL_SCENARIO, DEFAULT_PARAMS, float(series["t"].median()), float(np.median(target[:, 2])))
    _set_readable_3d_box(ax3d, xlim, ylim, zlim)
    ax3d.set_title("3D trajectory")
    ax3d.set_xlabel("x / m")
    ax3d.set_ylabel("y / m")
    ax3d.set_zlabel("z / m")

    ax_top = fig.add_subplot(2, 2, 2)
    ax_top.plot(target[:, 0], target[:, 1], "k--", label="target")
    _plot_static_obstacles_top(ax_top, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _add_svt_top_circle(ax_top, final_center, DEFAULT_PARAMS, label="SVT boundary")
    for _, grp in traj.groupby("agent"):
        ax_top.plot(grp["x"], grp["y"])
    ax_top.set_aspect("equal", adjustable="box")
    _plot_current_field_2d(ax_top, VISUAL_SCENARIO, DEFAULT_PARAMS, float(series["t"].median()), "top", float(np.median(target[:, 2])))
    ax_top.set_title("Top view")
    ax_top.set_xlabel("x / m")
    ax_top.set_ylabel("y / m")

    ax_side = fig.add_subplot(2, 2, 3)
    ax_side.plot(target[:, 0], target[:, 2], "k--", label="target")
    _plot_static_obstacles_side(ax_side, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _add_svt_side_circle(ax_side, final_center, DEFAULT_PARAMS, label="SVT boundary")
    for _, grp in traj.groupby("agent"):
        ax_side.plot(grp["x"], grp["z"])
    ax_side.set_aspect("equal", adjustable="box")
    _plot_current_field_2d(ax_side, VISUAL_SCENARIO, DEFAULT_PARAMS, float(series["t"].median()), "side", float(np.median(target[:, 1])))
    ax_side.set_title("Side view")
    ax_side.set_xlabel("x / m")
    ax_side.set_ylabel("z / m")

    ax_metric = fig.add_subplot(2, 2, 4)
    ax_metric.plot(series["t"], series["radius_error_mean"], label="radius error")
    ax_metric.plot(series["t"], series["max_gap_deg"], label="max gap deg")
    ax_metric.plot(series["t"], series["min_pair_distance"], label="min pair distance")
    ax_metric.set_title("Key metrics")
    ax_metric.set_xlabel("t / s")
    ax_metric.legend()

    fig.tight_layout()
    fig.savefig(fig_dir / "representative_maneuver_proposed.png", dpi=220)
    plt.close(fig)


def _trajectory_palette(n: int) -> list[tuple[float, float, float]]:
    cmap = plt.get_cmap("tab10")
    return [cmap(i % 10)[:3] for i in range(n)]


def _readable_scene_limits(xs: np.ndarray, ys: np.ndarray, zs: np.ndarray, pad_xy: float = 8.0, pad_z: float = 4.0):
    xlim = (float(xs.min() - pad_xy), float(xs.max() + pad_xy))
    ylim = (float(ys.min() - pad_xy), float(ys.max() + pad_xy))
    terrain_floor = min((obstacle.base_z for obstacle in static_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS)), default=-32.0)
    zmin = min(float(zs.min() - pad_z), terrain_floor - 4.0)
    zmax = max(float(zs.max() + pad_z), 5.0)
    return xlim, ylim, (zmin, zmax)


def _set_readable_3d_box(ax, xlim, ylim, zlim) -> None:
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_zlim(*zlim)
    ranges = np.array([xlim[1] - xlim[0], ylim[1] - ylim[0], zlim[1] - zlim[0]], dtype=float)
    ax.set_box_aspect(tuple(np.maximum(ranges, 1.0)))


def _seabed_relief(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    base = (
        -59.0
        + 0.28 * np.sin(0.075 * x + 0.040 * y)
        + 0.22 * np.cos(0.050 * x - 0.070 * y)
        + 0.12 * np.sin(0.115 * x - 0.020 * y)
    )
    minor_hills = (
        2.2 * np.exp(-((x + 48.0) ** 2 + (y + 33.0) ** 2) / 520.0)
        + 1.7 * np.exp(-((x + 35.0) ** 2 + (y - 12.0) ** 2) / 430.0)
        + 1.4 * np.exp(-((x - 32.0) ** 2 + (y + 22.0) ** 2) / 500.0)
        + 1.1 * np.exp(-((x - 42.0) ** 2 + (y - 35.0) ** 2) / 620.0)
    )
    return base + minor_hills


def _rotated_obstacle_coordinates(x: np.ndarray, y: np.ndarray, obstacle):
    dx = x - obstacle.center[0]
    dy = y - obstacle.center[1]
    c = math.cos(obstacle.angle)
    s = math.sin(obstacle.angle)
    xr = c * dx + s * dy
    yr = -s * dx + c * dy
    return xr, yr


def _obstacle_surface_z(obstacle, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    xr, yr = _rotated_obstacle_coordinates(x, y, obstacle)
    sigma_major = obstacle.base_radius / math.sqrt(-2.0 * math.log(0.16))
    sigma_minor = sigma_major * obstacle.aspect
    q = (xr / sigma_major) ** 2 + (yr / sigma_minor) ** 2
    return obstacle.base_z + (obstacle.peak_z - obstacle.base_z) * np.exp(-0.5 * q)


def _visual_terrain_profile(obstacle, radial_ratio: np.ndarray, theta: np.ndarray) -> np.ndarray:
    rr = np.clip(radial_ratio, 0.0, 1.0)
    profile = np.power(np.maximum(1.0 - rr**2, 0.0), 1.55)
    asymmetry = 1.0 + 0.045 * (1.0 - rr) * np.sin(3.0 * theta + obstacle.angle)
    asymmetry += 0.025 * (1.0 - rr) * np.cos(5.0 * theta - 0.6)
    profile = np.clip(profile * asymmetry, 0.0, 1.0)
    return obstacle.base_z + (obstacle.peak_z - obstacle.base_z) * profile


def _terrain_surface(x: np.ndarray, y: np.ndarray, scenario: str, params: SimulationParams) -> np.ndarray:
    z = _seabed_relief(x, y)
    for obstacle in static_obstacles(scenario, params):
        z = np.maximum(z, _obstacle_surface_z(obstacle, x, y))
    return z


def _terrain_profile_xz(xs: np.ndarray, scenario: str, params: SimulationParams) -> np.ndarray:
    z = _seabed_relief(xs, np.zeros_like(xs))
    for obstacle in static_obstacles(scenario, params):
        y = np.full_like(xs, obstacle.center[1])
        z = np.maximum(z, _obstacle_surface_z(obstacle, xs, y))
    return z


def _ellipse_points(obstacle, major_radius: float, n: int = 180):
    theta = np.linspace(0.0, 2.0 * np.pi, n)
    x_local = major_radius * np.cos(theta)
    y_local = major_radius * obstacle.aspect * np.sin(theta)
    c = math.cos(obstacle.angle)
    s = math.sin(obstacle.angle)
    x = obstacle.center[0] + c * x_local - s * y_local
    y = obstacle.center[1] + s * x_local + c * y_local
    return x, y


def _plot_seabed_relief_3d(ax, scenario: str, params: SimulationParams) -> None:
    if not _paper_static_obstacles(scenario, params):
        return
    obstacles = _paper_static_obstacles(scenario, params)
    light = matplotlib.colors.LightSource(azdeg=315, altdeg=38)
    low_rgb = np.array(matplotlib.colors.to_rgb("#B9C3C6"))
    high_rgb = np.array(matplotlib.colors.to_rgb("#4F6970"))
    for obs_idx, obstacle in enumerate(obstacles):
        terrain_alpha = 0.42 if obs_idx == 0 else 0.18
        contour_scale = 1.0 if obs_idx == 0 else 0.48
        radial = np.linspace(0.0, 1.0, 42)
        theta = np.linspace(0.0, 2.0 * np.pi, 112)
        rr, tt = np.meshgrid(radial, theta, indexing="ij")
        x_local = obstacle.base_radius * rr * np.cos(tt)
        y_local = obstacle.base_radius * obstacle.aspect * rr * np.sin(tt)
        c = math.cos(obstacle.angle)
        s = math.sin(obstacle.angle)
        xx = obstacle.center[0] + c * x_local - s * y_local
        yy = obstacle.center[1] + s * x_local + c * y_local
        zz = _visual_terrain_profile(obstacle, rr, tt)
        height_norm = np.clip((zz - obstacle.base_z) / (obstacle.peak_z - obstacle.base_z), 0.0, 1.0)
        rgb = low_rgb + (high_rgb - low_rgb) * height_norm[..., None]
        shaded_rgb = light.shade_rgb(rgb, zz, vert_exag=0.8, blend_mode="soft")
        facecolors = np.dstack([shaded_rgb, np.full(height_norm.shape, terrain_alpha)])
        ax.plot_surface(
            xx,
            yy,
            zz,
            facecolors=facecolors,
            linewidth=0,
            shade=False,
            antialiased=True,
        )
        for ratio, alpha, lw in (
            (1.00, 0.22, 0.58),
            (0.78, 0.28, 0.60),
            (0.56, 0.36, 0.64),
            (0.36, 0.46, 0.68),
            (0.18, 0.58, 0.72),
        ):
            line_theta = np.linspace(0.0, 2.0 * np.pi, 144)
            x_local = obstacle.base_radius * ratio * np.cos(line_theta)
            y_local = obstacle.base_radius * obstacle.aspect * ratio * np.sin(line_theta)
            ridge_x = obstacle.center[0] + c * x_local - s * y_local
            ridge_y = obstacle.center[1] + s * x_local + c * y_local
            ridge_z = _visual_terrain_profile(obstacle, np.full_like(line_theta, ratio), line_theta) + 0.15
            ax.plot(ridge_x, ridge_y, ridge_z, color=OBSTACLE_EDGE, lw=lw * contour_scale, alpha=alpha * contour_scale)
        for theta in np.linspace(0.0, 2.0 * np.pi, 10, endpoint=False):
            radial_line = np.linspace(0.18, 1.0, 54)
            x_local = obstacle.base_radius * radial_line * np.cos(theta)
            y_local = obstacle.base_radius * obstacle.aspect * radial_line * np.sin(theta)
            x = obstacle.center[0] + c * x_local - s * y_local
            y = obstacle.center[1] + s * x_local + c * y_local
            z = _visual_terrain_profile(obstacle, radial_line, np.full_like(radial_line, theta)) + 0.15
            ax.plot(x, y, z, color=OBSTACLE_EDGE, lw=0.45 * contour_scale, alpha=0.24 * contour_scale)


def _plot_obstacle_safety_wire_3d(ax, obstacle, params: SimulationParams, secondary: bool = False) -> None:
    scale = 0.52 if secondary else 1.0
    for radius, color, ls, lw, alpha, z_offset in (
        (obstacle.base_radius, OBSTACLE_EDGE, "-", 0.70, 0.38, 0.22),
        (obstacle.base_radius + params.obstacle_safety_distance, OBSTACLE_SAFE, "--", 0.72, 0.32, 0.42),
    ):
        x, y = _ellipse_points(obstacle, radius)
        z = _terrain_surface(x, y, VISUAL_SCENARIO, params) + z_offset
        ax.plot(x, y, z, color=color, ls=ls, lw=lw * scale, alpha=alpha * scale)


def _plot_suspended_obstacles_3d(ax, scenario: str, params: SimulationParams) -> None:
    obstacles = _paper_suspended_obstacles(scenario, params)
    if not obstacles:
        return
    u = np.linspace(0.0, 2.0 * np.pi, 44)
    v = np.linspace(0.0, np.pi, 24)
    uu, vv = np.meshgrid(u, v)
    ax.plot([], [], [], color=SUSPENDED_BODY, marker="o", linestyle="None", markersize=8, alpha=0.55, label="suspended obstacle")
    for obstacle in obstacles:
        center = np.array(obstacle.center, dtype=float)
        r = obstacle.radius
        x = center[0] + r * np.cos(uu) * np.sin(vv)
        y = center[1] + r * np.sin(uu) * np.sin(vv)
        z = center[2] + r * np.cos(vv)
        ax.plot_surface(x, y, z, color=SUSPENDED_BODY, alpha=0.28, linewidth=0, shade=True, antialiased=True)


def _plot_static_obstacles_3d(ax, scenario: str, params: SimulationParams) -> None:
    obstacles = _paper_static_obstacles(scenario, params)
    suspended = _paper_suspended_obstacles(scenario, params)
    if not obstacles and not suspended:
        return
    if obstacles:
        _plot_seabed_relief_3d(ax, scenario, params)
        ax.plot([], [], [], color=SEABED_CONTOUR, lw=1.0, alpha=0.48, label="seabed relief")
    _plot_suspended_obstacles_3d(ax, scenario, params)


def _plot_static_obstacles_top(ax, scenario: str, params: SimulationParams) -> None:
    obstacles = _paper_static_obstacles(scenario, params)
    suspended = _paper_suspended_obstacles(scenario, params)
    if not obstacles and not suspended:
        return
    for idx, obstacle in enumerate(obstacles):
        angle = math.degrees(obstacle.angle)
        is_secondary = idx > 0
        body_alpha = 0.15 if not is_secondary else 0.075
        contour_alpha = 0.24 if not is_secondary else 0.11
        line_scale = 1.0 if not is_secondary else 0.65
        body = matplotlib.patches.Ellipse(
            obstacle.center,
            width=2.0 * obstacle.base_radius,
            height=2.0 * obstacle.base_radius * obstacle.aspect,
            angle=angle,
            facecolor=OBSTACLE_BODY,
            edgecolor=OBSTACLE_EDGE,
            lw=0.70 * line_scale,
            alpha=body_alpha,
            label="seabed relief" if idx == 0 else None,
            zorder=1,
        )
        contour = matplotlib.patches.Ellipse(
            obstacle.center,
            width=1.30 * obstacle.base_radius,
            height=1.30 * obstacle.base_radius * obstacle.aspect,
            angle=angle,
            facecolor="none",
            edgecolor=OBSTACLE_EDGE,
            lw=0.48 * line_scale,
            alpha=contour_alpha,
            zorder=2,
        )
        ax.add_patch(body)
        ax.add_patch(contour)
    for idx, obstacle in enumerate(suspended):
        center = np.array(obstacle.center, dtype=float)
        body = plt.Circle(
            center[:2],
            obstacle.radius,
            facecolor=SUSPENDED_BODY,
            edgecolor=SUSPENDED_EDGE,
            lw=0.62,
            alpha=0.28,
            label="suspended obstacle" if idx == 0 else None,
            zorder=3,
        )
        ax.add_patch(body)


def _plot_static_obstacles_side(ax, scenario: str, params: SimulationParams) -> None:
    obstacles = ()
    suspended = _paper_suspended_obstacles(scenario, params)
    if not obstacles and not suspended:
        return
    xlim = ax.get_xlim()
    if obstacles and xlim[0] < xlim[1]:
        xs = np.linspace(xlim[0], xlim[1], 420)
        zz = _terrain_profile_xz(xs, scenario, params)
        ax.plot(xs, zz, color=OBSTACLE_EDGE, lw=0.80, alpha=0.26, label="seabed relief", zorder=0)
    for idx, obstacle in enumerate(suspended):
        center = np.array(obstacle.center, dtype=float)
        body = plt.Circle(
            (center[0], center[2]),
            obstacle.radius,
            facecolor=SUSPENDED_BODY,
            edgecolor=SUSPENDED_EDGE,
            lw=0.62,
            alpha=0.28,
            label="suspended obstacle" if idx == 0 else None,
            zorder=2,
        )
        ax.add_patch(body)


def _plot_current_field_2d(
    ax,
    scenario: str,
    params: SimulationParams,
    t: float,
    mode: str,
    fixed_coord: float,
) -> None:
    if canonical_scenario(scenario) not in ("current", "combined_stress"):
        return
    if mode == "top":
        xlim = ax.get_xlim()
        ylim = ax.get_ylim()
        xs = np.linspace(xlim[0] + 0.14 * (xlim[1] - xlim[0]), xlim[1] - 0.14 * (xlim[1] - xlim[0]), 4)
        ys = np.linspace(ylim[0] + 0.17 * (ylim[1] - ylim[0]), ylim[1] - 0.17 * (ylim[1] - ylim[0]), 3)
        xx, yy = np.meshgrid(xs, ys)
        uu = np.zeros_like(xx)
        vv = np.zeros_like(yy)
        for index, _ in np.ndenumerate(xx):
            current = current_field(t, np.array([xx[index], yy[index], fixed_coord]), scenario, params)
            uu[index] = current[0] * 20.0
            vv[index] = current[1] * 20.0
        ax.quiver(xx, yy, uu, vv, angles="xy", scale_units="xy", scale=1.0, color="#1f9ed6", alpha=0.42, width=0.0030, label="ocean current")
    elif mode == "side":
        xlim = ax.get_xlim()
        zlim = ax.get_ylim()
        xs = np.linspace(xlim[0] + 0.16 * (xlim[1] - xlim[0]), xlim[1] - 0.16 * (xlim[1] - xlim[0]), 4)
        zs = np.linspace(zlim[0] + 0.22 * (zlim[1] - zlim[0]), zlim[1] - 0.22 * (zlim[1] - zlim[0]), 2)
        xx, zz = np.meshgrid(xs, zs)
        uu = np.zeros_like(xx)
        ww = np.zeros_like(zz)
        for index, _ in np.ndenumerate(xx):
            current = current_field(t, np.array([xx[index], fixed_coord, zz[index]]), scenario, params)
            uu[index] = current[0] * 20.0
            ww[index] = current[2] * 60.0
        ax.quiver(xx, zz, uu, ww, angles="xy", scale_units="xy", scale=1.0, color="#1f9ed6", alpha=0.32, width=0.0030, label="ocean current")


def _plot_current_field_3d(ax, scenario: str, params: SimulationParams, t: float, z_value: float) -> None:
    if canonical_scenario(scenario) not in ("current", "combined_stress"):
        return
    xlim = ax.get_xlim3d()
    ylim = ax.get_ylim3d()
    zlim = ax.get_zlim3d()
    xs = np.linspace(xlim[0] + 0.22 * (xlim[1] - xlim[0]), xlim[1] - 0.22 * (xlim[1] - xlim[0]), 3)
    ys = np.linspace(ylim[0] + 0.24 * (ylim[1] - ylim[0]), ylim[1] - 0.24 * (ylim[1] - ylim[0]), 2)
    z_layers = np.array([
        max(zlim[0] + 0.26 * (zlim[1] - zlim[0]), z_value - 6.0),
    ])
    xx2, yy2, zz2 = np.meshgrid(xs, ys, z_layers, indexing="xy")
    xx = xx2.ravel()
    yy = yy2.ravel()
    zz = zz2.ravel()
    uu = np.zeros_like(xx)
    vv = np.zeros_like(yy)
    ww = np.zeros_like(zz)
    for index, _ in np.ndenumerate(xx):
        current = current_field(t, np.array([xx[index], yy[index], zz[index]]), scenario, params)
        uu[index] = current[0] * 20.0
        vv[index] = current[1] * 20.0
        ww[index] = current[2] * 58.0
    ax.quiver(xx, yy, zz, uu, vv, ww, color="#1f9ed6", alpha=0.32, linewidth=0.65, arrow_length_ratio=0.22, label="ocean current")


def _direction_indices(n_points: int, every: int) -> np.ndarray:
    if n_points < 8:
        return np.array([], dtype=int)
    start = max(every // 2, 4)
    return np.arange(start, n_points - 4, every, dtype=int)


def _add_2d_direction_markers(ax, x: np.ndarray, y: np.ndarray, color, every: int = 80) -> None:
    if len(x) < 3:
        return
    idxs = _direction_indices(len(x), every)
    for idx in idxs:
        start = max(0, idx - 3)
        end = min(len(x) - 1, idx + 3)
        if np.hypot(x[end] - x[start], y[end] - y[start]) < 1e-9:
            continue
        ax.annotate(
            "",
            xy=(x[end], y[end]),
            xytext=(x[start], y[start]),
            arrowprops={
                "arrowstyle": "->",
                "color": color,
                "lw": 1.25,
                "mutation_scale": 9,
                "shrinkA": 0,
                "shrinkB": 0,
            },
            zorder=6,
        )


def _add_3d_direction_markers(ax, xyz: np.ndarray, color, every: int = 95) -> None:
    if len(xyz) < 3:
        return
    idxs = _direction_indices(len(xyz), every)
    for idx in idxs:
        start = max(0, idx - 3)
        end = min(len(xyz) - 1, idx + 3)
        delta = xyz[end] - xyz[start]
        if np.linalg.norm(delta) < 1e-9:
            continue
        ax.quiver(
            xyz[start, 0],
            xyz[start, 1],
            xyz[start, 2],
            delta[0],
            delta[1],
            delta[2],
            color=color,
            linewidth=1.1,
            arrow_length_ratio=0.22,
            normalize=False,
        )


def _add_svt_top_circle(ax, center: np.ndarray, params: SimulationParams, label: str | None = None, lw: float = 2.60):
    circle = plt.Circle(
        (center[0], center[1]),
        params.enclosing_radius,
        fill=False,
        color=SVT_BOUNDARY,
        ls="--",
        lw=lw,
        alpha=0.92,
        label=label,
        zorder=6,
    )
    ax.add_patch(circle)
    return circle


def _add_svt_side_circle(ax, center: np.ndarray, params: SimulationParams, label: str | None = None, lw: float = 2.60):
    circle = plt.Circle(
        (center[0], center[2]),
        params.enclosing_radius,
        fill=False,
        color=SVT_BOUNDARY,
        ls="--",
        lw=lw,
        alpha=0.92,
        label=label,
        zorder=6,
    )
    ax.add_patch(circle)
    return circle


def _plot_svt_wireframe_3d(ax, center: np.ndarray, params: SimulationParams) -> None:
    theta = np.linspace(0.0, 2.0 * np.pi, 180)
    radius = params.enclosing_radius
    z_layer = radius * params.vertical_fraction
    xy_layer_radius = math.sqrt(max(radius * radius - z_layer * z_layer, 0.0))
    rings = [
        (radius, center[2], "SVT boundary"),
        (xy_layer_radius, center[2] + z_layer, None),
        (xy_layer_radius, center[2] - z_layer, None),
    ]
    for ring_radius, z_value, label in rings:
        ax.plot(
            center[0] + ring_radius * np.cos(theta),
            center[1] + ring_radius * np.sin(theta),
            np.full_like(theta, z_value),
            color=SVT_BOUNDARY,
            ls="--",
            lw=2.05,
            alpha=0.94,
            label=label,
        )
    ax.plot(
        center[0] + radius * np.cos(theta),
        np.full_like(theta, center[1]),
        center[2] + radius * np.sin(theta),
        color=SVT_BOUNDARY,
        ls="--",
        lw=1.75,
        alpha=0.88,
    )
    ax.plot(
        np.full_like(theta, center[0]),
        center[1] + radius * np.cos(theta),
        center[2] + radius * np.sin(theta),
        color=SVT_BOUNDARY,
        ls="--",
        lw=1.75,
        alpha=0.88,
    )


def plot_clear_trajectory_views(out_dir: Path) -> None:
    series, traj, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    n_agents = int(traj["agent"].nunique())
    colors = _trajectory_palette(n_agents)
    target = series[["target_x", "target_y", "target_z"]].drop_duplicates().to_numpy()
    final_center = series[["center_x", "center_y", "center_z"]].to_numpy()[-1]

    fig = plt.figure(figsize=(8.6, 6.8))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(target[:, 0], target[:, 1], target[:, 2], "k--", lw=2.2, label="target")
    _plot_static_obstacles_3d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _plot_svt_wireframe_3d(ax, final_center, DEFAULT_PARAMS)
    _add_3d_direction_markers(ax, target, "black", every=90)
    ax.scatter(target[0, 0], target[0, 1], target[0, 2], c="black", marker="o", s=58, label="target start")
    ax.scatter(target[-1, 0], target[-1, 1], target[-1, 2], c="black", marker="*", s=110, label="target end")
    uuv_start_label = "UUV start"
    uuv_end_label = "UUV end"
    for agent, grp in traj.groupby("agent"):
        color = colors[int(agent)]
        xyz = grp[["x", "y", "z"]].to_numpy()
        ax.plot(xyz[:, 0], xyz[:, 1], xyz[:, 2], color=color, lw=1.9)
        _add_3d_direction_markers(ax, xyz, color)
        ax.scatter(
            xyz[0, 0],
            xyz[0, 1],
            xyz[0, 2],
            color=color,
            marker="o",
            s=42,
            edgecolor="white",
            linewidth=0.6,
            label=uuv_start_label,
        )
        ax.scatter(
            xyz[-1, 0],
            xyz[-1, 1],
            xyz[-1, 2],
            color=color,
            marker="^",
            s=58,
            edgecolor="black",
            linewidth=0.5,
            label=uuv_end_label,
        )
        uuv_start_label = None
        uuv_end_label = None
    scene_x = np.r_[target[:, 0], traj["x"].to_numpy(), final_center[0] - DEFAULT_PARAMS.enclosing_radius, final_center[0] + DEFAULT_PARAMS.enclosing_radius]
    scene_y = np.r_[target[:, 1], traj["y"].to_numpy(), final_center[1] - DEFAULT_PARAMS.enclosing_radius, final_center[1] + DEFAULT_PARAMS.enclosing_radius]
    scene_z = np.r_[target[:, 2], traj["z"].to_numpy(), final_center[2] - DEFAULT_PARAMS.enclosing_radius, final_center[2] + DEFAULT_PARAMS.enclosing_radius]
    for obstacle in static_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS):
        scene_x = np.r_[scene_x, obstacle.center[0] - obstacle.base_radius, obstacle.center[0] + obstacle.base_radius]
        scene_y = np.r_[scene_y, obstacle.center[1] - obstacle.base_radius, obstacle.center[1] + obstacle.base_radius]
        scene_z = np.r_[scene_z, obstacle.base_z, obstacle.peak_z]
    for obstacle in suspended_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS):
        center_obs = np.array(obstacle.center, dtype=float)
        safe_r = obstacle.radius + DEFAULT_PARAMS.obstacle_safety_distance
        scene_x = np.r_[scene_x, center_obs[0] - safe_r, center_obs[0] + safe_r]
        scene_y = np.r_[scene_y, center_obs[1] - safe_r, center_obs[1] + safe_r]
        scene_z = np.r_[scene_z, center_obs[2] - safe_r, center_obs[2] + safe_r]
    xlim, ylim, zlim = _readable_scene_limits(scene_x, scene_y, scene_z)
    _set_readable_3d_box(ax, xlim, ylim, zlim)
    _plot_current_field_3d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS, float(series["t"].median()), float(np.median(target[:, 2])))
    _set_readable_3d_box(ax, xlim, ylim, zlim)
    ax.set_title("3D enclosing with SVT, seabed terrain, suspended obstacles and current")
    ax.set_xlabel("x / m")
    ax.set_ylabel("y / m")
    ax.set_zlabel("z / m")
    ax.view_init(elev=24, azim=-58)
    ax.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(fig_dir / "clear_trajectory_3d.png", dpi=260, bbox_inches="tight")
    fig.savefig(fig_dir / "clear_trajectory_3d.pdf", bbox_inches="tight")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8.2, 6.4))
    ax.plot(target[:, 0], target[:, 1], "k--", lw=2.2, label="target")
    _plot_static_obstacles_top(ax, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _add_svt_top_circle(ax, final_center, DEFAULT_PARAMS, label="SVT boundary")
    _add_2d_direction_markers(ax, target[:, 0], target[:, 1], "black", every=90)
    ax.scatter(target[0, 0], target[0, 1], c="black", marker="o", s=54, label="start")
    ax.scatter(target[-1, 0], target[-1, 1], c="black", marker="*", s=120, label="end")
    uuv_start_label = "UUV start"
    uuv_end_label = "UUV end"
    for agent, grp in traj.groupby("agent"):
        color = colors[int(agent)]
        xy = grp[["x", "y"]].to_numpy()
        ax.plot(xy[:, 0], xy[:, 1], color=color, lw=2.0)
        _add_2d_direction_markers(ax, xy[:, 0], xy[:, 1], color)
        ax.scatter(
            xy[0, 0],
            xy[0, 1],
            color=color,
            marker="o",
            s=46,
            edgecolor="white",
            linewidth=0.6,
            label=uuv_start_label,
        )
        ax.scatter(
            xy[-1, 0],
            xy[-1, 1],
            color=color,
            marker="^",
            s=64,
            edgecolor="black",
            linewidth=0.5,
            label=uuv_end_label,
        )
        uuv_start_label = None
        uuv_end_label = None
    ax.set_aspect("equal", adjustable="box")
    _plot_current_field_2d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS, float(series["t"].median()), "top", float(np.median(target[:, 2])))
    ax.set_title("Top view with SVT, seabed terrain, suspended obstacles and current")
    ax.set_xlabel("x / m")
    ax.set_ylabel("y / m")
    ax.grid(True, alpha=0.25)
    ax.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(fig_dir / "clear_trajectory_top.png", dpi=260, bbox_inches="tight")
    fig.savefig(fig_dir / "clear_trajectory_top.pdf", bbox_inches="tight")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8.2, 5.4))
    ax.plot(target[:, 0], target[:, 2], "k--", lw=2.2, label="target")
    _plot_static_obstacles_side(ax, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _add_svt_side_circle(ax, final_center, DEFAULT_PARAMS, label="SVT boundary")
    _add_2d_direction_markers(ax, target[:, 0], target[:, 2], "black", every=90)
    ax.scatter(target[0, 0], target[0, 2], c="black", marker="o", s=54, label="start")
    ax.scatter(target[-1, 0], target[-1, 2], c="black", marker="*", s=120, label="end")
    uuv_start_label = "UUV start"
    uuv_end_label = "UUV end"
    for agent, grp in traj.groupby("agent"):
        color = colors[int(agent)]
        xz = grp[["x", "z"]].to_numpy()
        ax.plot(xz[:, 0], xz[:, 1], color=color, lw=2.0)
        _add_2d_direction_markers(ax, xz[:, 0], xz[:, 1], color)
        ax.scatter(
            xz[0, 0],
            xz[0, 1],
            color=color,
            marker="o",
            s=46,
            edgecolor="white",
            linewidth=0.6,
            label=uuv_start_label,
        )
        ax.scatter(
            xz[-1, 0],
            xz[-1, 1],
            color=color,
            marker="^",
            s=64,
            edgecolor="black",
            linewidth=0.5,
            label=uuv_end_label,
        )
        uuv_start_label = None
        uuv_end_label = None
    ax.set_aspect("equal", adjustable="box")
    _plot_current_field_2d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS, float(series["t"].median()), "side", float(np.median(target[:, 1])))
    ax.set_title("Side view with vertical SVT, seabed terrain and suspended obstacles")
    ax.set_xlabel("x / m")
    ax.set_ylabel("z / m")
    ax.grid(True, alpha=0.25)
    ax.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(fig_dir / "clear_trajectory_side.png", dpi=260, bbox_inches="tight")
    fig.savefig(fig_dir / "clear_trajectory_side.pdf", bbox_inches="tight")
    plt.close(fig)


def plot_agent_trajectory_panels(out_dir: Path) -> None:
    series, traj, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    n_agents = int(traj["agent"].nunique())
    colors = _trajectory_palette(n_agents)
    target = series[["target_x", "target_y", "target_z"]].drop_duplicates().to_numpy()

    fig, axes = plt.subplots(2, 3, figsize=(12.5, 7.2), sharex=True, sharey=True)
    for agent, ax in enumerate(axes.ravel()):
        grp = traj[traj["agent"] == agent]
        xy = grp[["x", "y"]].to_numpy()
        color = colors[agent]
        ax.plot(target[:, 0], target[:, 1], "k--", lw=1.8, alpha=0.75, label="target")
        _add_2d_direction_markers(ax, target[:, 0], target[:, 1], "black", every=120)
        ax.plot(xy[:, 0], xy[:, 1], color=color, lw=2.4, label="UUV path")
        _add_2d_direction_markers(ax, xy[:, 0], xy[:, 1], color, every=65)
        ax.scatter(xy[0, 0], xy[0, 1], color=color, marker="o", s=46, edgecolor="white", linewidth=0.6, label="UUV start")
        ax.scatter(xy[-1, 0], xy[-1, 1], color=color, marker="^", s=70, edgecolor="black", linewidth=0.5, label="UUV end")
        ax.scatter(target[0, 0], target[0, 1], c="black", marker="o", s=34)
        ax.scatter(target[-1, 0], target[-1, 1], c="black", marker="*", s=78)
        ax.set_title("Single colored trajectory", color=color, weight="bold")
        ax.grid(True, alpha=0.22)
        ax.set_aspect("equal", adjustable="box")
    for ax in axes[-1, :]:
        ax.set_xlabel("x / m")
    for ax in axes[:, 0]:
        ax.set_ylabel("y / m")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 1.02))
    fig.suptitle("Individual UUV trajectories with motion directions", y=1.04)
    fig.tight_layout()
    fig.savefig(fig_dir / "clear_trajectory_agent_panels.png", dpi=260, bbox_inches="tight")
    fig.savefig(fig_dir / "clear_trajectory_agent_panels.pdf", bbox_inches="tight")
    plt.close(fig)


def plot_svt_structure_zoom(out_dir: Path) -> None:
    series, traj, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    colors = _trajectory_palette(int(traj["agent"].nunique()))
    target = series[["target_x", "target_y", "target_z"]].to_numpy()
    center = series[["center_x", "center_y", "center_z"]].to_numpy()[-1]
    t_min = float(series["t"].max() - 35.0)

    fig = plt.figure(figsize=(7.6, 6.8))
    ax = fig.add_subplot(111, projection="3d")
    _plot_static_obstacles_3d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _plot_svt_wireframe_3d(ax, center, DEFAULT_PARAMS)
    _plot_current_field_3d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS, float(series["t"].median()), float(center[2]))
    tail = series["t"].to_numpy() >= t_min
    ax.plot(target[tail, 0], target[tail, 1], target[tail, 2], "k--", lw=2.0, label="target tail")
    ax.scatter(target[-1, 0], target[-1, 1], target[-1, 2], c="black", marker="*", s=115, depthshade=False)
    for agent, grp in traj.groupby("agent"):
        recent = grp[grp["t"] >= t_min][["x", "y", "z"]].to_numpy()
        color = colors[int(agent)]
        ax.plot(recent[:, 0], recent[:, 1], recent[:, 2], color=color, lw=2.0)
        ax.scatter(recent[-1, 0], recent[-1, 1], recent[-1, 2], color=color, marker="^", s=62, edgecolor="black", linewidth=0.45, depthshade=False)

    half = DEFAULT_PARAMS.enclosing_radius + 13.0
    ax.set_xlim(center[0] - half, center[0] + half)
    ax.set_ylim(center[1] - half, center[1] + half)
    ax.set_zlim(center[2] - half, center[2] + half)
    ax.set_box_aspect((1.0, 1.0, 1.0))
    ax.view_init(elev=23, azim=-52)
    ax.set_title("Zoomed standard spherical SVT")
    ax.set_xlabel("x / m")
    ax.set_ylabel("y / m")
    ax.set_zlabel("z / m")
    ax.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(fig_dir / "svt_structure_3d_zoom.png", dpi=260, bbox_inches="tight")
    fig.savefig(fig_dir / "svt_structure_3d_zoom.pdf", bbox_inches="tight")
    plt.close(fig)


def create_enclosing_process_animation(out_dir: Path) -> None:
    series, traj, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)

    times = series["t"].to_numpy()
    frame_ids = list(range(0, len(times), 5))
    if frame_ids[-1] != len(times) - 1:
        frame_ids.append(len(times) - 1)

    n_agents = int(traj["agent"].nunique())
    colors = _trajectory_palette(n_agents)
    agents = []
    for agent, grp in traj.groupby("agent"):
        agents.append(grp.sort_values("t")[["x", "y", "z"]].to_numpy())

    target_xyz = series[["target_x", "target_y", "target_z"]].to_numpy()
    center_xyz = series[["center_x", "center_y", "center_z"]].to_numpy()
    all_x = np.concatenate([target_xyz[:, 0], traj["x"].to_numpy()])
    all_y = np.concatenate([target_xyz[:, 1], traj["y"].to_numpy()])
    all_z = np.concatenate([target_xyz[:, 2], traj["z"].to_numpy()])
    for obstacle in static_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS):
        all_x = np.r_[all_x, obstacle.center[0] - obstacle.base_radius, obstacle.center[0] + obstacle.base_radius]
        all_y = np.r_[all_y, obstacle.center[1] - obstacle.base_radius, obstacle.center[1] + obstacle.base_radius]
        all_z = np.r_[all_z, obstacle.base_z, obstacle.peak_z]
    for obstacle in suspended_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS):
        center = np.array(obstacle.center, dtype=float)
        radius = obstacle.radius + DEFAULT_PARAMS.obstacle_safety_distance
        all_x = np.r_[all_x, center[0] - radius, center[0] + radius]
        all_y = np.r_[all_y, center[1] - radius, center[1] + radius]
        all_z = np.r_[all_z, center[2] - radius, center[2] + radius]
    xlim = (float(all_x.min() - 8.0), float(all_x.max() + 8.0))
    ylim = (float(all_y.min() - 8.0), float(all_y.max() + 8.0))
    zlim = (float(all_z.min() - 4.0), float(all_z.max() + 4.0))

    fig, (ax_top, ax_side) = plt.subplots(1, 2, figsize=(12.5, 5.4))
    for ax in (ax_top, ax_side):
        ax.grid(True, alpha=0.22)
    ax_top.set_xlim(*xlim)
    ax_top.set_ylim(*ylim)
    ax_top.set_aspect("equal", adjustable="box")
    ax_top.set_xlabel("x / m")
    ax_top.set_ylabel("y / m")
    ax_top.set_title("Top view")
    ax_side.set_xlim(*xlim)
    ax_side.set_ylim(*zlim)
    ax_side.set_xlabel("x / m")
    ax_side.set_ylabel("z / m")
    ax_side.set_title("Side view")
    ax_side.set_aspect("equal", adjustable="box")

    _plot_static_obstacles_top(ax_top, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _plot_static_obstacles_side(ax_side, VISUAL_SCENARIO, DEFAULT_PARAMS)
    ax_top.plot(target_xyz[:, 0], target_xyz[:, 1], color="0.78", ls="--", lw=1.2)
    ax_side.plot(target_xyz[:, 0], target_xyz[:, 2], color="0.78", ls="--", lw=1.2)
    _plot_current_field_2d(ax_top, VISUAL_SCENARIO, DEFAULT_PARAMS, float(times[len(times) // 2]), "top", float(np.median(target_xyz[:, 2])))
    _plot_current_field_2d(ax_side, VISUAL_SCENARIO, DEFAULT_PARAMS, float(times[len(times) // 2]), "side", float(np.median(target_xyz[:, 1])))
    target_top_line, = ax_top.plot([], [], "k--", lw=2.0, label="target")
    target_side_line, = ax_side.plot([], [], "k--", lw=2.0)
    target_top_point = ax_top.scatter([], [], c="black", marker="*", s=105, zorder=6)
    target_side_point = ax_side.scatter([], [], c="black", marker="*", s=105, zorder=6)
    center_top_point = ax_top.scatter([], [], c="0.35", marker="+", s=70, zorder=5, label="SVT center")
    center_side_point = ax_side.scatter([], [], c="0.35", marker="+", s=70, zorder=5)
    tube_circle = plt.Circle((0, 0), DEFAULT_PARAMS.enclosing_radius, fill=False, color=SVT_BOUNDARY, ls="--", lw=1.65)
    side_tube_circle = plt.Circle((0, 0), DEFAULT_PARAMS.enclosing_radius, fill=False, color=SVT_BOUNDARY, ls="--", lw=1.65)
    ax_top.add_patch(tube_circle)
    ax_side.add_patch(side_tube_circle)

    top_lines = []
    side_lines = []
    top_points = []
    side_points = []
    for agent in range(n_agents):
        color = colors[agent]
        top_line, = ax_top.plot([], [], color=color, lw=2.0, label="UUV paths" if agent == 0 else None)
        side_line, = ax_side.plot([], [], color=color, lw=2.0)
        top_point = ax_top.scatter([], [], color=color, s=54, marker="o", edgecolor="white", linewidth=0.6, zorder=7)
        side_point = ax_side.scatter([], [], color=color, s=54, marker="o", edgecolor="white", linewidth=0.6, zorder=7)
        top_lines.append(top_line)
        side_lines.append(side_line)
        top_points.append(top_point)
        side_points.append(side_point)

    ax_top.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=8, frameon=False)
    time_text = fig.text(0.50, 0.96, "", ha="center", va="center", fontsize=13, weight="bold")

    def update(frame_id: int):
        target_top_line.set_data(target_xyz[: frame_id + 1, 0], target_xyz[: frame_id + 1, 1])
        target_side_line.set_data(target_xyz[: frame_id + 1, 0], target_xyz[: frame_id + 1, 2])
        target_top_point.set_offsets([[target_xyz[frame_id, 0], target_xyz[frame_id, 1]]])
        target_side_point.set_offsets([[target_xyz[frame_id, 0], target_xyz[frame_id, 2]]])
        center_top_point.set_offsets([[center_xyz[frame_id, 0], center_xyz[frame_id, 1]]])
        center_side_point.set_offsets([[center_xyz[frame_id, 0], center_xyz[frame_id, 2]]])
        tube_circle.center = (center_xyz[frame_id, 0], center_xyz[frame_id, 1])
        side_tube_circle.center = (center_xyz[frame_id, 0], center_xyz[frame_id, 2])
        for agent, xyz in enumerate(agents):
            top_lines[agent].set_data(xyz[: frame_id + 1, 0], xyz[: frame_id + 1, 1])
            side_lines[agent].set_data(xyz[: frame_id + 1, 0], xyz[: frame_id + 1, 2])
            top_points[agent].set_offsets([[xyz[frame_id, 0], xyz[frame_id, 1]]])
            side_points[agent].set_offsets([[xyz[frame_id, 0], xyz[frame_id, 2]]])
        time_text.set_text(f"Enclosing process, t = {times[frame_id]:.1f} s")
        return []

    anim = FuncAnimation(fig, update, frames=frame_ids, interval=85, blit=False)
    gif_path = fig_dir / "enclosing_process.gif"
    anim.save(gif_path, writer=PillowWriter(fps=12))
    plt.close(fig)

    snapshot_ids = [0, int(0.25 * (len(times) - 1)), int(0.50 * (len(times) - 1)), int(0.75 * (len(times) - 1)), len(times) - 1]
    fig, axes = plt.subplots(1, len(snapshot_ids), figsize=(15.0, 3.4), sharex=True, sharey=True)
    for ax, frame_id in zip(axes, snapshot_ids):
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
        _plot_static_obstacles_top(ax, VISUAL_SCENARIO, DEFAULT_PARAMS)
        _plot_current_field_2d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS, float(times[frame_id]), "top", float(np.median(target_xyz[:, 2])))
        ax.plot(target_xyz[: frame_id + 1, 0], target_xyz[: frame_id + 1, 1], "k--", lw=1.5)
        ax.scatter(target_xyz[frame_id, 0], target_xyz[frame_id, 1], c="black", marker="*", s=80)
        circle = plt.Circle(
            (center_xyz[frame_id, 0], center_xyz[frame_id, 1]),
            DEFAULT_PARAMS.enclosing_radius,
            fill=False,
            color="0.55",
            ls="--",
            lw=1.1,
        )
        ax.add_patch(circle)
        for agent, xyz in enumerate(agents):
            color = colors[agent]
            ax.plot(xyz[: frame_id + 1, 0], xyz[: frame_id + 1, 1], color=color, lw=1.8)
            _add_2d_direction_markers(ax, xyz[: frame_id + 1, 0], xyz[: frame_id + 1, 1], color, every=70)
            ax.scatter(xyz[frame_id, 0], xyz[frame_id, 1], color=color, s=36, edgecolor="white", linewidth=0.5)
        ax.set_title(f"t = {times[frame_id]:.0f} s")
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, alpha=0.18)
        ax.set_xlabel("x / m")
    axes[0].set_ylabel("y / m")
    fig.suptitle("Snapshots of the enclosing process")
    fig.tight_layout()
    fig.savefig(fig_dir / "enclosing_process_snapshots.png", dpi=240, bbox_inches="tight")
    plt.close(fig)


def create_3d_enclosing_process_animation(out_dir: Path) -> None:
    series, traj, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)

    times = series["t"].to_numpy()
    frame_ids = list(range(0, len(times), 5))
    if frame_ids[-1] != len(times) - 1:
        frame_ids.append(len(times) - 1)

    n_agents = int(traj["agent"].nunique())
    colors = _trajectory_palette(n_agents)
    agents = [
        grp.sort_values("t")[["x", "y", "z"]].to_numpy()
        for _, grp in traj.groupby("agent")
    ]
    target_xyz = series[["target_x", "target_y", "target_z"]].to_numpy()
    center_xyz = series[["center_x", "center_y", "center_z"]].to_numpy()
    radius = DEFAULT_PARAMS.enclosing_radius

    all_x = np.concatenate([target_xyz[:, 0], traj["x"].to_numpy(), center_xyz[:, 0] - radius, center_xyz[:, 0] + radius])
    all_y = np.concatenate([target_xyz[:, 1], traj["y"].to_numpy(), center_xyz[:, 1] - radius, center_xyz[:, 1] + radius])
    all_z = np.concatenate([target_xyz[:, 2], traj["z"].to_numpy(), center_xyz[:, 2] - radius, center_xyz[:, 2] + radius])
    for obstacle in static_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS):
        all_x = np.r_[all_x, obstacle.center[0] - obstacle.base_radius, obstacle.center[0] + obstacle.base_radius]
        all_y = np.r_[all_y, obstacle.center[1] - obstacle.base_radius, obstacle.center[1] + obstacle.base_radius]
        all_z = np.r_[all_z, obstacle.base_z, obstacle.peak_z]
    for obstacle in suspended_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS):
        center = np.array(obstacle.center, dtype=float)
        safe_radius = obstacle.radius + DEFAULT_PARAMS.obstacle_safety_distance
        all_x = np.r_[all_x, center[0] - safe_radius, center[0] + safe_radius]
        all_y = np.r_[all_y, center[1] - safe_radius, center[1] + safe_radius]
        all_z = np.r_[all_z, center[2] - safe_radius, center[2] + safe_radius]
    xlim, ylim, zlim = _readable_scene_limits(all_x, all_y, all_z, pad_xy=8.0, pad_z=4.0)

    fig = plt.figure(figsize=(8.8, 6.8))
    ax = fig.add_subplot(111, projection="3d")
    _set_readable_3d_box(ax, xlim, ylim, zlim)
    ax.set_xlabel("x / m")
    ax.set_ylabel("y / m")
    ax.set_zlabel("z / m")
    ax.view_init(elev=24, azim=-58)
    ax.set_title("3D enclosing process")
    _plot_static_obstacles_3d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _set_readable_3d_box(ax, xlim, ylim, zlim)
    _plot_current_field_3d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS, float(times[len(times) // 2]), float(np.median(target_xyz[:, 2])))
    ax.plot(target_xyz[:, 0], target_xyz[:, 1], target_xyz[:, 2], color="0.78", ls="--", lw=1.0)

    target_line, = ax.plot([], [], [], "k--", lw=2.0, label="target")
    target_point = ax.scatter([], [], [], c="black", marker="*", s=105, depthshade=False, zorder=8)
    center_point = ax.scatter([], [], [], c="0.35", marker="+", s=78, depthshade=False, zorder=7, label="SVT center")

    theta = np.linspace(0.0, 2.0 * np.pi, 160)
    z_layer = radius * DEFAULT_PARAMS.vertical_fraction
    xy_layer_radius = math.sqrt(max(radius * radius - z_layer * z_layer, 0.0))
    svt_lines = []
    for idx in range(5):
        line, = ax.plot(
            [],
            [],
            [],
            color=SVT_BOUNDARY,
            ls="--",
            lw=1.18 if idx else 1.40,
            alpha=0.86,
            label="SVT boundary" if idx == 0 else None,
        )
        svt_lines.append(line)

    agent_lines = []
    agent_points = []
    for agent in range(n_agents):
        color = colors[agent]
        line, = ax.plot([], [], [], color=color, lw=1.9, label="UUV paths" if agent == 0 else None)
        point = ax.scatter([], [], [], color=color, s=48, marker="o", edgecolor="white", linewidth=0.55, depthshade=False, zorder=9)
        agent_lines.append(line)
        agent_points.append(point)

    time_text = fig.text(0.50, 0.94, "", ha="center", va="center", fontsize=12, weight="bold")
    ax.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=8, frameon=False)

    def set_line_3d(line, xyz: np.ndarray) -> None:
        line.set_data(xyz[:, 0], xyz[:, 1])
        line.set_3d_properties(xyz[:, 2])

    def svt_wire(center: np.ndarray) -> list[np.ndarray]:
        return [
            np.column_stack([center[0] + radius * np.cos(theta), center[1] + radius * np.sin(theta), np.full_like(theta, center[2])]),
            np.column_stack([center[0] + xy_layer_radius * np.cos(theta), center[1] + xy_layer_radius * np.sin(theta), np.full_like(theta, center[2] + z_layer)]),
            np.column_stack([center[0] + xy_layer_radius * np.cos(theta), center[1] + xy_layer_radius * np.sin(theta), np.full_like(theta, center[2] - z_layer)]),
            np.column_stack([center[0] + radius * np.cos(theta), np.full_like(theta, center[1]), center[2] + radius * np.sin(theta)]),
            np.column_stack([np.full_like(theta, center[0]), center[1] + radius * np.cos(theta), center[2] + radius * np.sin(theta)]),
        ]

    def update(frame_id: int):
        set_line_3d(target_line, target_xyz[: frame_id + 1])
        target_point._offsets3d = ([target_xyz[frame_id, 0]], [target_xyz[frame_id, 1]], [target_xyz[frame_id, 2]])
        center_point._offsets3d = ([center_xyz[frame_id, 0]], [center_xyz[frame_id, 1]], [center_xyz[frame_id, 2]])
        for line, xyz in zip(svt_lines, svt_wire(center_xyz[frame_id])):
            set_line_3d(line, xyz)
        for agent, xyz in enumerate(agents):
            set_line_3d(agent_lines[agent], xyz[: frame_id + 1])
            agent_points[agent]._offsets3d = ([xyz[frame_id, 0]], [xyz[frame_id, 1]], [xyz[frame_id, 2]])
        time_text.set_text(f"t = {times[frame_id]:.1f} s")
        return []

    anim = FuncAnimation(fig, update, frames=frame_ids, interval=85, blit=False)
    anim.save(fig_dir / "enclosing_process_3d.gif", writer=PillowWriter(fps=12))
    plt.close(fig)


def plot_horizon_sensitivity(out_dir: Path, horizon_summary: pd.DataFrame) -> None:
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    plot_data = horizon_summary[horizon_summary["prediction_horizon"] > 0]
    ax[0].plot(plot_data["prediction_horizon"], plot_data["formation_time_mean"], marker="o")
    ax[0].set_xlabel("Prediction horizon / s")
    ax[0].set_ylabel("Formation time / s")
    ax[0].set_title("Formation time sensitivity")
    ax[1].plot(horizon_summary["prediction_horizon"], horizon_summary["tail_max_gap_deg_mean"], marker="o")
    ax[1].set_xlabel("Prediction horizon / s")
    ax[1].set_ylabel("Tail max gap / deg")
    ax[1].set_title("Coverage sensitivity")
    fig.tight_layout()
    fig.savefig(fig_dir / "prediction_horizon_sensitivity.png", dpi=220)
    plt.close(fig)


def plot_planar_ring_ablation(out_dir: Path) -> None:
    proposed, proposed_traj, _ = run_single("maneuver", "proposed", 0, DEFAULT_PARAMS)
    planar, planar_traj, _ = run_single("maneuver", "prediction_planar_ring", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)

    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    ax[0, 0].plot(proposed["t"], proposed["vertical_error"], label="SVT")
    ax[0, 0].plot(planar["t"], planar["vertical_error"], label="Planar ring")
    ax[0, 0].set_title("Vertical distribution error")
    ax[0, 0].set_xlabel("t / s")
    ax[0, 0].set_ylabel("error / m")
    ax[0, 0].legend()

    ax[0, 1].plot(proposed["t"], proposed["max_gap_deg"], label="SVT")
    ax[0, 1].plot(planar["t"], planar["max_gap_deg"], label="Planar ring")
    ax[0, 1].set_title("Maximum angular gap")
    ax[0, 1].set_xlabel("t / s")
    ax[0, 1].set_ylabel("gap / deg")
    ax[0, 1].legend()

    ax[1, 0].plot(proposed["t"], proposed["radius_error_mean"], label="SVT")
    ax[1, 0].plot(planar["t"], planar["radius_error_mean"], label="Planar ring")
    ax[1, 0].set_title("Mean radius error")
    ax[1, 0].set_xlabel("t / s")
    ax[1, 0].set_ylabel("error / m")
    ax[1, 0].legend()

    target = proposed[["target_x", "target_z"]].drop_duplicates().to_numpy()
    ax[1, 1].plot(target[:, 0], target[:, 1], "k--", label="target")
    for _, grp in proposed_traj.groupby("agent"):
        ax[1, 1].plot(grp["x"], grp["z"], color="#1f77b4", alpha=0.65)
    for _, grp in planar_traj.groupby("agent"):
        ax[1, 1].plot(grp["x"], grp["z"], color="#d62728", alpha=0.65)
    ax[1, 1].set_title("Side view: SVT blue, planar red")
    ax[1, 1].set_xlabel("x / m")
    ax[1, 1].set_ylabel("z / m")

    fig.tight_layout()
    fig.savefig(fig_dir / "svt_vs_planar_ring_ablation.png", dpi=220)
    plt.close(fig)


def plot_ablation_boxplots(out_dir: Path) -> None:
    ablation_runs = pd.read_csv(out_dir / "ablation" / "all_run_summaries.csv")
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    metrics = [
        ("tail_max_gap_deg", "Tail maximum gap / deg", "maneuver"),
        ("tail_vertical_error", "Tail vertical error / m", "maneuver"),
        ("collision_steps", "Collision steps", "safety"),
        ("min_pair_distance", "Minimum pair distance / m", "safety"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(13, 8))
    for ax, (metric, ylabel, scenario) in zip(axes.ravel(), metrics):
        subset = ablation_runs[ablation_runs["scenario"] == scenario]
        methods = list(ABLATION_METHODS)
        data = [subset[subset["method"] == method][metric].dropna().to_numpy() for method in methods]
        ax.boxplot(data, tick_labels=methods, showmeans=True)
        ax.set_title(f"{scenario}: {ylabel}")
        ax.set_ylabel(ylabel)
        ax.tick_params(axis="x", labelrotation=20)
    fig.tight_layout()
    fig.savefig(fig_dir / "ablation_metric_boxplots.png", dpi=220)
    plt.close(fig)


def plot_sweep_panels(out_dir: Path, sweep_results: dict[str, pd.DataFrame]) -> None:
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    panel_specs = [
        ("observation_delay_sensitivity", "observation_delay", "Observation delay / s", "tail_center_current_error_mean"),
        ("speed_ratio_sensitivity", "speed_ratio", "UUV/target speed ratio", "formation_time_mean"),
        ("current_scale_sensitivity", "current_scale", "Current scale", "pass_rate"),
        ("measurement_noise_sensitivity", "measurement_noise_std", "Measurement noise std / m", "tail_prediction_reference_error_mean"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    for ax, (name, x_col, x_label, y_col) in zip(axes.ravel(), panel_specs):
        df = sweep_results[name]
        ax.plot(df[x_col], df[y_col], marker="o")
        ax.set_title(name.replace("_", " "))
        ax.set_xlabel(x_label)
        ax.set_ylabel(y_col)
    fig.tight_layout()
    fig.savefig(fig_dir / "publication_sensitivity_panels.png", dpi=220)
    plt.close(fig)


def plot_current_compensation_scale_grid(out_dir: Path, sweep_results: dict[str, pd.DataFrame]) -> None:
    df = sweep_results["current_compensation_scale_grid"]
    fig_dir = out_dir / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(1, 2, figsize=(12, 4))
    for compensation, grp in df.groupby("current_compensation"):
        label = "with compensation" if compensation else "without compensation"
        ax[0].plot(grp["current_scale"], grp["tail_max_gap_deg_mean"], marker="o", label=label)
        ax[1].plot(grp["current_scale"], grp["pass_rate"], marker="o", label=label)
    ax[0].set_xlabel("Current scale")
    ax[0].set_ylabel("Tail max gap / deg")
    ax[0].set_title("Current robustness: coverage")
    ax[0].legend()
    ax[1].set_xlabel("Current scale")
    ax[1].set_ylabel("Pass rate")
    ax[1].set_title("Current robustness: pass rate")
    ax[1].legend()
    fig.tight_layout()
    fig.savefig(fig_dir / "current_compensation_scale_grid.png", dpi=220)
    plt.close(fig)


def plot_algorithm_framework(out_dir: Path) -> None:
    fig_dir = out_dir / "figures"
    fig, ax = plt.subplots(figsize=(10.8, 3.2))
    ax.axis("off")
    labels = [
        "Delayed\nobservation",
        "Short-term\nprediction",
        "Uncertainty\nestimation",
        "Adaptive\nSVT slots",
        "Hungarian\nassignment",
        "SVT nominal\ncontrol",
        "Safety\nprojection",
        "Constrained\nUUV command",
    ]
    xs = np.linspace(0.06, 0.94, len(labels))
    for idx, (x, label) in enumerate(zip(xs, labels)):
        ax.text(
            x,
            0.55,
            label,
            ha="center",
            va="center",
            fontsize=9,
            bbox=dict(boxstyle="round,pad=0.35", fc="#F4F6F7", ec="#5B6770", lw=0.9),
        )
        if idx < len(labels) - 1:
            ax.annotate(
                "",
                xy=(xs[idx + 1] - 0.045, 0.55),
                xytext=(x + 0.045, 0.55),
                arrowprops=dict(arrowstyle="->", lw=1.0, color="#4F5B62"),
            )
    ax.text(0.50, 0.18, "Same delayed target-information condition for all baselines", ha="center", fontsize=9, color="#4F5B62")
    save_pub_figure(fig, fig_dir, "fig1_algorithm_framework")
    plt.close(fig)


def plot_clean_svt_structure(out_dir: Path) -> None:
    fig_dir = out_dir / "figures"
    params = DEFAULT_PARAMS
    center = np.array([0.0, 0.0, -25.0])
    dirs = layered_directions(params.n_uuv, params.vertical_fraction)
    slots = center + params.enclosing_radius * dirs
    uuv = slots + np.array(
        [
            [-6.0, -2.0, 1.0],
            [3.0, -5.0, -1.0],
            [4.0, 3.0, 1.3],
            [-4.5, 2.0, -0.8],
            [2.0, 5.0, 0.6],
            [5.0, -1.0, -1.2],
        ],
        dtype=float,
    )
    fig = plt.figure(figsize=(7.2, 6.3))
    ax = fig.add_subplot(111, projection="3d")
    _plot_svt_wireframe_3d(ax, center, params)
    for radius, color, label, lw in (
        (params.enclosing_radius - params.tube_width, "#9CA3AA", r"$R_{min}$", 0.9),
        (params.enclosing_radius, "#4D4D4D", r"$R_d$", 1.5),
        (params.enclosing_radius + params.tube_width, "#9CA3AA", r"$R_{max}$", 0.9),
    ):
        theta = np.linspace(0.0, 2.0 * np.pi, 220)
        ax.plot(center[0] + radius * np.cos(theta), center[1] + radius * np.sin(theta), np.full_like(theta, center[2]), color=color, lw=lw, ls="--" if radius != params.enclosing_radius else "-", label=label)
    ax.scatter(center[0], center[1], center[2], c="black", marker="*", s=95, label="predicted target center")
    ax.scatter(slots[:, 0], slots[:, 1], slots[:, 2], c="#2F6F9F", s=55, marker="o", depthshade=False, label="SVT slots")
    ax.scatter(uuv[:, 0], uuv[:, 1], uuv[:, 2], c="#D07C30", s=48, marker="^", depthshade=False, label="UUV positions")
    for p, q in zip(uuv, slots):
        ax.plot([p[0], q[0]], [p[1], q[1]], [p[2], q[2]], color="#8C8C8C", lw=0.8, alpha=0.7)
    ax.quiver(center[0], center[1], center[2], 16.0, 6.0, 1.5, color="black", arrow_length_ratio=0.12, lw=1.1)
    ax.text(center[0] + 17.0, center[1] + 6.5, center[2] + 1.5, "target direction", fontsize=8)
    ax.text(center[0] - 23.0, center[1] - 12.0, center[2] + 17.0, r"adaptive tube $\delta_R(t)$", fontsize=8)
    ax.text(center[0] + 6.0, center[1] - 21.0, center[2] - 14.0, r"adaptive safety $d_{safe}(t)$", fontsize=8)
    _set_readable_3d_box(ax, (-32, 32), (-32, 32), (-52, 4))
    ax.set_xlabel("x / m")
    ax.set_ylabel("y / m")
    ax.set_zlabel("z / m")
    ax.view_init(elev=23, azim=-45)
    ax.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), fontsize=8)
    save_pub_figure(fig, fig_dir, "fig2_clean_adaptive_svt_structure")
    plt.close(fig)


def plot_combined_trajectory_views(out_dir: Path) -> None:
    series, traj, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    colors = _trajectory_palette(int(traj["agent"].nunique()))
    target = series[["target_x", "target_y", "target_z"]].to_numpy()
    final_center = series[["center_x", "center_y", "center_z"]].to_numpy()[-1]
    fig = plt.figure(figsize=(14.0, 4.8))
    ax3d = fig.add_subplot(1, 3, 1, projection="3d")
    _plot_static_obstacles_3d(ax3d, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _plot_svt_wireframe_3d(ax3d, final_center, DEFAULT_PARAMS)
    ax3d.plot(target[:, 0], target[:, 1], target[:, 2], "k--", lw=2.1, label="target trajectory")
    _add_3d_direction_markers(ax3d, target, "black", every=115)
    for agent, grp in traj.groupby("agent"):
        xyz = grp[["x", "y", "z"]].to_numpy()
        ax3d.plot(xyz[:, 0], xyz[:, 1], xyz[:, 2], color=colors[int(agent)], lw=1.8, label="UUV trajectories" if int(agent) == 0 else None)
    scene_x = np.r_[target[:, 0], traj["x"].to_numpy()]
    scene_y = np.r_[target[:, 1], traj["y"].to_numpy()]
    scene_z = np.r_[target[:, 2], traj["z"].to_numpy()]
    for obstacle in static_obstacles(VISUAL_SCENARIO, DEFAULT_PARAMS):
        scene_x = np.r_[scene_x, obstacle.center[0] - obstacle.base_radius, obstacle.center[0] + obstacle.base_radius]
        scene_y = np.r_[scene_y, obstacle.center[1] - obstacle.base_radius, obstacle.center[1] + obstacle.base_radius]
        scene_z = np.r_[scene_z, obstacle.base_z, obstacle.peak_z]
    xlim, ylim, zlim = _readable_scene_limits(scene_x, scene_y, scene_z, pad_xy=6.0, pad_z=4.0)
    _set_readable_3d_box(ax3d, xlim, ylim, zlim)
    _plot_current_field_3d(ax3d, VISUAL_SCENARIO, DEFAULT_PARAMS, float(series["t"].median()), float(np.median(target[:, 2])))
    ax3d.set_title("(a) 3D view")
    ax3d.set_xlabel("x / m")
    ax3d.set_ylabel("y / m")
    ax3d.set_zlabel("z / m")

    ax_top = fig.add_subplot(1, 3, 2)
    _plot_static_obstacles_top(ax_top, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _add_svt_top_circle(ax_top, final_center, DEFAULT_PARAMS, label="SVT boundary")
    ax_top.plot(target[:, 0], target[:, 1], "k--", lw=2.0, label="target trajectory")
    _add_2d_direction_markers(ax_top, target[:, 0], target[:, 1], "black", every=115)
    for agent, grp in traj.groupby("agent"):
        ax_top.plot(grp["x"], grp["y"], color=colors[int(agent)], lw=1.8, label="UUV trajectories" if int(agent) == 0 else None)
    _plot_current_field_2d(ax_top, VISUAL_SCENARIO, DEFAULT_PARAMS, float(series["t"].median()), "top", float(np.median(target[:, 2])))
    ax_top.set_title("(b) Top view")
    ax_top.set_xlabel("x / m")
    ax_top.set_ylabel("y / m")
    ax_top.set_aspect("equal", adjustable="box")

    ax_side = fig.add_subplot(1, 3, 3)
    _plot_static_obstacles_side(ax_side, VISUAL_SCENARIO, DEFAULT_PARAMS)
    _add_svt_side_circle(ax_side, final_center, DEFAULT_PARAMS, label="SVT boundary")
    ax_side.plot(target[:, 0], target[:, 2], "k--", lw=2.0, label="target trajectory")
    for agent, grp in traj.groupby("agent"):
        ax_side.plot(grp["x"], grp["z"], color=colors[int(agent)], lw=1.8)
    ax_side.set_title("(c) Side view")
    ax_side.set_xlabel("x / m")
    ax_side.set_ylabel("z / m")
    ax_side.set_aspect("equal", adjustable="box")
    handles, labels = ax_top.get_legend_handles_labels()
    order = ["target trajectory", "UUV trajectories", "SVT boundary", "seabed relief", "suspended obstacle", "ocean current"]
    lookup = dict(zip(labels, handles))
    selected_labels = [label for label in order if label in lookup]
    selected_handles = [lookup[label] for label in selected_labels]
    fig.legend(selected_handles, selected_labels, loc="lower center", ncol=6, fontsize=8)
    fig.suptitle("Representative trajectories under combined underwater constraints", y=0.99, fontsize=11)
    fig.tight_layout(rect=(0, 0.07, 1, 0.96))
    save_pub_figure(fig, fig_dir, "fig3_combined_trajectory_views")
    plt.close(fig)


def plot_process_snapshots_publication(out_dir: Path) -> None:
    series, traj, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    colors = _trajectory_palette(int(traj["agent"].nunique()))
    times = series["t"].to_numpy()
    target = series[["target_x", "target_y", "target_z"]].to_numpy()
    center = series[["center_x", "center_y", "center_z"]].to_numpy()
    frame_ids = [0, int(0.30 * (len(times) - 1)), int(0.55 * (len(times) - 1)), int(0.78 * (len(times) - 1)), len(times) - 1]
    agents = [grp.sort_values("t")[["x", "y", "z"]].to_numpy() for _, grp in traj.groupby("agent")]
    fig, axes = plt.subplots(2, 3, figsize=(11.5, 7.0), sharex=True, sharey=True)
    axes_flat = axes.ravel()
    xlim = (min(target[:, 0].min(), traj["x"].min()) - 8.0, max(target[:, 0].max(), traj["x"].max()) + 8.0)
    ylim = (min(target[:, 1].min(), traj["y"].min()) - 8.0, max(target[:, 1].max(), traj["y"].max()) + 8.0)
    for ax, frame_id in zip(axes_flat, frame_ids):
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
        _plot_static_obstacles_top(ax, VISUAL_SCENARIO, DEFAULT_PARAMS)
        if frame_id in (frame_ids[0], frame_ids[-1]):
            _plot_current_field_2d(ax, VISUAL_SCENARIO, DEFAULT_PARAMS, float(times[frame_id]), "top", float(np.median(target[:, 2])))
        ax.plot(target[: frame_id + 1, 0], target[: frame_id + 1, 1], "k--", lw=1.8)
        ax.scatter(target[frame_id, 0], target[frame_id, 1], c="black", marker="*", s=75, zorder=6)
        ax.add_patch(plt.Circle((center[frame_id, 0], center[frame_id, 1]), DEFAULT_PARAMS.enclosing_radius, fill=False, color=SVT_BOUNDARY, ls="--", lw=1.55))
        for agent, xyz in enumerate(agents):
            ax.plot(xyz[: frame_id + 1, 0], xyz[: frame_id + 1, 1], color=colors[agent], lw=1.7)
            ax.scatter(xyz[frame_id, 0], xyz[frame_id, 1], color=colors[agent], s=32, edgecolor="white", linewidth=0.4)
        ax.set_title(f"t = {times[frame_id]:.0f} s")
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, alpha=0.15)
    axes_flat[-1].axis("off")
    for ax in axes[1, :2]:
        ax.set_xlabel("x / m")
    for ax in axes[:, 0]:
        ax.set_ylabel("y / m")
    fig.suptitle("Snapshots of the enclosing process", y=0.98, fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.93), h_pad=2.4, w_pad=1.0)
    save_pub_figure(fig, fig_dir, "fig4_enclosing_process_snapshots")
    plt.close(fig)


def _smooth(y: pd.Series, window: int = 11) -> pd.Series:
    return y.rolling(window=window, min_periods=1, center=True).mean()


def plot_formation_error_curves(out_dir: Path) -> None:
    fig_dir = out_dir / "figures"
    methods = ("apf_dvpf_delayed", "no_prediction_svt", "heuristic_svt", "proposed")
    runs = {method: run_single(VISUAL_SCENARIO, method, 0, DEFAULT_PARAMS)[0] for method in methods}
    metrics = [
        ("radius_error_mean", "Mean radial error / m", DEFAULT_PARAMS.radius_tol, "radius threshold"),
        ("max_gap_deg", "Maximum angular gap / deg", DEFAULT_PARAMS.max_gap_tol_deg, "gap threshold"),
        ("vertical_error", "Vertical distribution error / m", DEFAULT_PARAMS.vertical_tol, "vertical threshold"),
        ("tube_violations", "SVT tube violations", 0.0, "target: 0"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(10.8, 7.0), sharex=True)
    for ax, (col, ylabel, threshold, threshold_label) in zip(axes.ravel(), metrics):
        for method, series in runs.items():
            ax.plot(series["t"], _smooth(series[col]), lw=1.8, label=METHOD_LABELS.get(method, method))
        ax.axhline(threshold, color="#2F2F2F", ls="--", lw=1.0, alpha=0.72)
        ax.text(
            0.985,
            threshold,
            threshold_label,
            transform=ax.get_yaxis_transform(),
            ha="right",
            va="bottom",
            fontsize=7,
            color="#2F2F2F",
        )
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.18)
    for ax in axes[-1, :]:
        ax.set_xlabel("time / s")
    axes[0, 0].legend(ncol=2, fontsize=8)
    fig.suptitle("Formation error convergence under the combined scenario", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    save_pub_figure(fig, fig_dir, "fig5_formation_error_curves")
    plt.close(fig)


def plot_safety_curves(out_dir: Path) -> None:
    fig_dir = out_dir / "figures"
    methods = ("proposed", "proposed_fixed_margin", "proposed_no_safety")
    runs = {method: run_single(VISUAL_SCENARIO, method, 0, DEFAULT_PARAMS)[0] for method in methods}
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.0), sharex=True)
    for method, series in runs.items():
        label = METHOD_LABELS.get(method, method)
        axes[0].plot(series["t"], _smooth(series["min_pair_distance"]), lw=1.8, label=label)
        axes[1].plot(series["t"], _smooth(series["min_obstacle_clearance"]), lw=1.8, label=label)
    axes[0].plot(runs["proposed"]["t"], runs["proposed"]["effective_safe_distance"], color="black", ls="--", lw=1.1, label=r"$d_{safe}(t)$")
    axes[1].axhline(DEFAULT_PARAMS.obstacle_safety_distance, color="black", ls="--", lw=1.1, label="obstacle safety threshold")
    axes[0].set_ylabel("minimum UUV distance / m")
    axes[1].set_ylabel("minimum obstacle clearance / m")
    for ax in axes:
        ax.set_xlabel("time / s")
        ax.grid(True, alpha=0.18)
        ax.legend(fontsize=8)
    fig.suptitle("Safety margins over time", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    save_pub_figure(fig, fig_dir, "fig6_safety_curves")
    plt.close(fig)


def plot_mechanism_curves(out_dir: Path) -> None:
    proposed, _, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    heuristic, _, _ = run_single(VISUAL_SCENARIO, "heuristic_svt", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    fig, axes = plt.subplots(3, 1, figsize=(10.0, 7.6), sharex=True)

    axes[0].plot(
        proposed["t"],
        _smooth(proposed["mean_slot_distance"]),
        lw=1.9,
        label="Proposed Hungarian assignment",
    )
    axes[0].plot(
        heuristic["t"],
        _smooth(heuristic["mean_slot_distance"]),
        lw=1.7,
        label="Heuristic azimuth sorting",
    )
    axes[0].set_ylabel("mean slot distance / m")
    axes[0].grid(True, alpha=0.18)
    axes[0].legend(fontsize=8)

    axes[1].plot(
        proposed["t"],
        _smooth(proposed["assignment_cost"]),
        lw=1.9,
        label="Proposed assignment cost",
    )
    axes[1].plot(
        heuristic["t"],
        _smooth(heuristic["assignment_cost"]),
        lw=1.7,
        label="Heuristic slot cost",
    )
    axes[1].set_ylabel("slot cost")
    axes[1].grid(True, alpha=0.18)
    axes[1].legend(fontsize=8)

    axes[2].plot(proposed["t"], proposed["prediction_uncertainty"], lw=1.8, label=r"$\epsilon_{pred}$")
    axes[2].plot(
        proposed["t"],
        proposed["effective_tube_width"] - DEFAULT_PARAMS.tube_width,
        lw=1.8,
        label=r"$\delta_R(t)-\delta_{R0}$",
    )
    axes[2].plot(
        proposed["t"],
        proposed["effective_safe_distance"] - DEFAULT_PARAMS.safety_distance,
        lw=1.8,
        label=r"$d_{safe}(t)-d_0$",
    )
    axes[2].set_ylabel("adaptive margin / m")
    axes[2].set_xlabel("time / s")
    axes[2].grid(True, alpha=0.18)
    axes[2].legend(fontsize=8)
    fig.suptitle("Dynamic SVT slot allocation and adaptive margin mechanism", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save_pub_figure(fig, fig_dir, "fig7_mechanism_curves")
    plt.close(fig)


def plot_physical_constraint_curves(out_dir: Path) -> None:
    series, traj, _ = run_single(VISUAL_SCENARIO, "proposed", 0, DEFAULT_PARAMS)
    fig_dir = out_dir / "figures"
    speed_stats = traj.groupby("t")["command_speed"].agg(["mean", "max"]).reset_index()
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 6.8), sharex=True)
    axes[0, 0].plot(speed_stats["t"], speed_stats["max"], label="max", lw=1.8)
    axes[0, 0].plot(speed_stats["t"], speed_stats["mean"], label="mean", lw=1.4)
    axes[0, 0].axhline(DEFAULT_PARAMS.max_uuv_speed, color="black", ls="--", lw=1.1, label=r"$v_{max}$")
    axes[0, 0].set_ylabel("speed / m s$^{-1}$")
    axes[0, 1].plot(series["t"], series["max_command_accel"], lw=1.8)
    axes[0, 1].axhline(DEFAULT_PARAMS.max_uuv_accel, color="black", ls="--", lw=1.1)
    axes[0, 1].set_ylabel("acceleration / m s$^{-2}$")
    axes[1, 0].plot(series["t"], series["max_yaw_rate"], lw=1.8)
    axes[1, 0].axhline(DEFAULT_PARAMS.max_turn_rate, color="black", ls="--", lw=1.1)
    axes[1, 0].set_ylabel("yaw rate / rad s$^{-1}$")
    axes[1, 1].plot(series["t"], series["max_vertical_speed"], lw=1.8, label="vertical speed")
    axes[1, 1].axhline(DEFAULT_PARAMS.max_vertical_speed, color="black", ls="--", lw=1.1)
    axes[1, 1].set_ylabel("vertical speed / m s$^{-1}$")
    for ax in axes.ravel():
        ax.set_xlabel("time / s")
        ax.grid(True, alpha=0.18)
    axes[0, 0].legend(fontsize=8)
    fig.suptitle("Physical constraints during the enclosing process", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save_pub_figure(fig, fig_dir, "fig8_physical_constraint_curves")
    plt.close(fig)


def plot_main_comparison_boxplots(out_dir: Path) -> None:
    runs = pd.read_csv(out_dir / "all_run_summaries.csv")
    subset = runs[runs["scenario"] == VISUAL_SCENARIO]
    fig_dir = out_dir / "figures"
    metrics = [
        ("formation_time", "formation time / s"),
        ("tail_radius_error", "radial error / m"),
        ("tail_max_gap_deg", "max gap / deg"),
        ("min_pair_distance", "min UUV distance / m"),
        ("min_obstacle_clearance", "obstacle clearance / m"),
        ("control_energy", "control effort"),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(12.5, 7.2))
    labels = [METHOD_LABELS[m] for m in MAIN_METHODS]
    for ax, (metric, ylabel) in zip(axes.ravel(), metrics):
        data = [subset[subset["method"] == method][metric].dropna().to_numpy() for method in MAIN_METHODS]
        ax.boxplot(data, tick_labels=labels, showmeans=True)
        if metric == "formation_time":
            for idx, values in enumerate(data, start=1):
                if len(values) == 0:
                    ax.text(
                        idx,
                        0.96,
                        "no\nsuccess",
                        transform=ax.get_xaxis_transform(),
                        ha="center",
                        va="top",
                        fontsize=7,
                        color="#4A4A4A",
                    )
        ax.set_ylabel(ylabel)
        ax.tick_params(axis="x", labelrotation=25)
        ax.grid(True, axis="y", alpha=0.18)
    fig.suptitle("Main comparison under the combined scenario", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save_pub_figure(fig, fig_dir, "fig9_main_comparison_boxplots")
    plt.close(fig)


def plot_ablation_robustness(out_dir: Path, sweep_results: dict[str, pd.DataFrame]) -> None:
    ablation_runs = pd.read_csv(out_dir / "ablation" / "all_run_summaries.csv")
    ablation = ablation_runs[ablation_runs["scenario"] == VISUAL_SCENARIO]
    fig_dir = out_dir / "figures"
    fig, axes = plt.subplots(2, 2, figsize=(11.8, 8.0))
    labels = [METHOD_LABELS[m] for m in ABLATION_METHODS]
    pass_rates = [ablation[ablation["method"] == method]["pass"].mean() for method in ABLATION_METHODS]
    axes[0, 0].bar(labels, pass_rates, color="#7EA6C8")
    axes[0, 0].set_ylim(0, 1.05)
    axes[0, 0].set_ylabel("success rate")
    axes[0, 0].tick_params(axis="x", labelrotation=25)
    data = [ablation[ablation["method"] == method]["tail_radius_error"].dropna().to_numpy() for method in ABLATION_METHODS]
    axes[0, 1].boxplot(data, tick_labels=labels, showmeans=True)
    axes[0, 1].set_ylabel("tail radial error / m")
    axes[0, 1].tick_params(axis="x", labelrotation=25)
    delay = sweep_results["observation_delay_sensitivity"]
    axes[1, 0].plot(delay["observation_delay"], delay["pass_rate"], marker="o", label="success rate")
    axes[1, 0].set_xlabel("observation delay / s")
    axes[1, 0].set_ylabel("success rate")
    axes[1, 0].set_ylim(-0.05, 1.05)
    heat = sweep_results["speed_current_heatmap"]
    pivot = heat.pivot(index="current_intensity", columns="target_speed_ratio", values="pass_rate").sort_index(ascending=True)
    image = axes[1, 1].imshow(pivot.to_numpy(), origin="lower", aspect="auto", vmin=0, vmax=1, cmap="viridis")
    axes[1, 1].set_xticks(range(len(pivot.columns)))
    axes[1, 1].set_xticklabels([f"{x:g}" for x in pivot.columns])
    axes[1, 1].set_yticks(range(len(pivot.index)))
    axes[1, 1].set_yticklabels([f"{x:g}" for x in pivot.index])
    axes[1, 1].set_xlabel(r"$v_T / v_{U,max}$")
    axes[1, 1].set_ylabel("current intensity / m s$^{-1}$")
    cbar = fig.colorbar(image, ax=axes[1, 1], fraction=0.046, pad=0.04)
    cbar.set_label("success rate")
    for ax in axes.ravel():
        ax.grid(True, axis="y", alpha=0.16)
    fig.suptitle("Ablation and robustness analysis", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    save_pub_figure(fig, fig_dir, "fig10_ablation_robustness")
    plt.close(fig)


def plot_publication_figures(out_dir: Path, sweep_results: dict[str, pd.DataFrame]) -> None:
    plot_algorithm_framework(out_dir)
    plot_clean_svt_structure(out_dir)
    plot_combined_trajectory_views(out_dir)
    plot_process_snapshots_publication(out_dir)
    plot_formation_error_curves(out_dir)
    plot_safety_curves(out_dir)
    plot_mechanism_curves(out_dir)
    plot_physical_constraint_curves(out_dir)
    plot_main_comparison_boxplots(out_dir)
    plot_ablation_robustness(out_dir, sweep_results)


def build_report(out_dir: Path, sweep_results: dict[str, pd.DataFrame]) -> None:
    main = pd.read_csv(out_dir / "main_comparison_summary.csv")
    ablation_path = out_dir / "ablation" / "main_comparison_summary.csv"
    ablation = pd.read_csv(ablation_path) if ablation_path.exists() else None
    horizon = pd.read_csv(out_dir / "prediction_horizon_sensitivity.csv")
    lines = [
        "# SVT Short-Prediction Study Report",
        "",
        "This auto-generated report summarizes the current publication-oriented simulation suite.",
        "",
        "## Physical constraint defaults",
        "",
        f"- Maximum water-relative speed: {DEFAULT_PARAMS.max_uuv_speed:g} m/s",
        f"- Target reference speed: {DEFAULT_PARAMS.target_speed:g} m/s",
        f"- Nominal UUV/target speed ratio: {DEFAULT_PARAMS.max_uuv_speed / DEFAULT_PARAMS.target_speed:g}",
        f"- Maximum command acceleration: {DEFAULT_PARAMS.max_uuv_accel:g} m/s^2",
        f"- Maximum yaw rate: {DEFAULT_PARAMS.max_turn_rate:g} rad/s",
        f"- Minimum turning radius: {DEFAULT_PARAMS.min_turn_radius:g} m",
        f"- Maximum pitch rate: {DEFAULT_PARAMS.max_pitch_rate:g} rad/s",
        f"- Maximum pitch angle: {np.rad2deg(DEFAULT_PARAMS.max_pitch_angle):g} deg",
        f"- Maximum vertical speed: {DEFAULT_PARAMS.max_vertical_speed:g} m/s",
        f"- Safety distance / near-miss buffer: {DEFAULT_PARAMS.safety_distance:g} m / {DEFAULT_PARAMS.near_miss_distance:g} m",
        f"- Maneuver/current extra safety margin: {DEFAULT_PARAMS.disturbance_safety_margin:g} m / {DEFAULT_PARAMS.current_safety_margin:g} m",
        "",
        "## Main comparison",
        "",
        main[REPORT_COLUMNS].to_markdown(index=False),
        "",
    ]
    if ablation is not None:
        lines.extend(
            [
                "## Ablation comparison",
                "",
                ablation[REPORT_COLUMNS].to_markdown(index=False),
                "",
            ]
        )
    lines.extend(
        [
            "## Prediction horizon sensitivity",
            "",
            horizon.to_markdown(index=False),
            "",
        ]
    )
    for name, df in sweep_results.items():
        if name == "prediction_horizon_sensitivity":
            continue
        lines.extend([f"## {name.replace('_', ' ').title()}", "", df.to_markdown(index=False), ""])
    lines.extend(
        [
            "## Figure files",
            "",
            "- `figures/fig1_algorithm_framework.png/.pdf`",
            "- `figures/fig2_clean_adaptive_svt_structure.png/.pdf`",
            "- `figures/fig3_combined_trajectory_views.png/.pdf`",
            "- `figures/fig4_enclosing_process_snapshots.png/.pdf`",
            "- `figures/fig5_formation_error_curves.png/.pdf`",
            "- `figures/fig6_safety_curves.png/.pdf`",
            "- `figures/fig7_mechanism_curves.png/.pdf`",
            "- `figures/fig8_physical_constraint_curves.png/.pdf`",
            "- `figures/fig9_main_comparison_boxplots.png/.pdf`",
            "- `figures/fig10_ablation_robustness.png/.pdf`",
            "- `figures/enclosing_process.gif`",
            "- `figures/enclosing_process_3d.gif`",
        ]
    )
    (out_dir / "report.md").write_text("\n".join(lines), encoding="utf-8")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=str(DEFAULT_OUTPUT_DIR))
    parser.add_argument("--seeds", nargs="*", type=int, default=list(DEFAULT_SEEDS))
    parser.add_argument("--quick", action="store_true", help="Run two seeds and two scenarios for a smoke test.")
    parser.add_argument("--pilot", action="store_true", help="Run five seeds over the full scenario set before the final 20-seed suite.")
    parser.add_argument("--save-raw", action="store_true", help="Save full time-series and trajectory CSVs for every run.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "runs").mkdir(exist_ok=True)

    if args.quick:
        seeds = tuple(args.seeds[:2] if args.seeds else (0, 1))
        scenarios = ("basic", "combined_stress")
    elif args.pilot:
        seeds = tuple(args.seeds[:5] if args.seeds else range(5))
        scenarios = SCENARIOS
    else:
        seeds = tuple(args.seeds)
        scenarios = SCENARIOS

    run_matrix(out_dir, seeds, scenarios, MAIN_METHODS, DEFAULT_PARAMS, args.save_raw)
    run_matrix(out_dir / "ablation", seeds, (VISUAL_SCENARIO,), ABLATION_METHODS, DEFAULT_PARAMS, args.save_raw)
    pd.read_csv(out_dir / "ablation" / "main_comparison_summary.csv").to_csv(out_dir / "ablation_summary.csv", index=False)
    sweep_results = run_publication_sweeps(out_dir, seeds)
    plot_publication_figures(out_dir, sweep_results)
    create_enclosing_process_animation(out_dir)
    create_3d_enclosing_process_animation(out_dir)
    build_report(out_dir, sweep_results)
    print(f"wrote results to {out_dir}")


if __name__ == "__main__":
    main()
