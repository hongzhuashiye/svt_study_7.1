# Tables and Experiment-Result Notes

Source results:

- `results/oe_full_20_adaptive/main_comparison_summary.csv`
- `results/oe_full_20_adaptive/ablation_summary.csv`
- `results/oe_full_20_adaptive/sensitivity_summary.csv`
- `results/oe_full_20_adaptive/prediction_horizon_sensitivity.csv`

Unless otherwise stated, values in Tables 3 and 4 are `mean ± std` over 20 random seeds under the `combined_stress` scenario.

## Table 1. Simulation Parameters

| Category | Parameter | Value |
|---|---:|---:|
| Fleet | Number of UUVs | 6 |
| Simulation | Sampling period | 0.2 s |
| Simulation | Duration | 120 s |
| Target | Reference target speed | 0.75 m/s |
| UUV | Maximum water-relative speed | 1.125 m/s |
| UUV | Target:UUV speed ratio | 1:1.5 |
| UUV | Maximum acceleration | 0.36 m/s^2 |
| UUV | Maximum yaw rate | 0.18 rad/s |
| UUV | Minimum turning radius | 7.5 m |
| UUV | Maximum pitch rate | 0.13 rad/s |
| UUV | Maximum pitch angle | 20 deg |
| UUV | Maximum vertical speed | 0.30 m/s |
| SVT | Desired enclosing radius | 22 m |
| SVT | Base tube width | 5 m |
| SVT | Vertical layer fraction | 0.35 |
| Prediction | Prediction horizon | 1.0 s |
| Prediction | Sliding-window length | 8 samples |
| Prediction | Observation delay | 1.0 s |
| Prediction | Delay range in delay/combined scenarios | 0.6-1.4 s |
| Prediction | Maximum uncertainty radius | 3 m |
| Safety | UUV-UUV safety distance | 6 m |
| Safety | Near-miss activation distance | 16 m |
| Safety | Obstacle safety distance | 2 m |
| Environment | Current scale | 1.0 |
| Slot assignment | Slot switching cost | 5 m |
| Success criterion | Stable hold window | 10 s |
| Success criterion | Radius-error threshold | 5 m |
| Success criterion | Maximum-gap threshold | 130 deg |
| Success criterion | Vertical-error threshold | 5 m |

## Table 2. Scenario Settings

| Scenario | Target/environment setting | Purpose in the experiment |
|---|---|---|
| `basic` | Constant target motion, no current or obstacles | Verify that the basic 3-D enclosing structure can be formed. |
| `maneuver` | Bounded target velocity and depth changes | Test short-term prediction under target maneuvering. |
| `current` | Spatially and depth-varying ocean current | Test robustness under marine environmental disturbance. |
| `obstacle_terrain` | Seabed terrain and suspended spherical obstacles | Test static obstacle clearance while forming the SVT structure. |
| `delay` | Fixed and bounded time-varying observation delay | Test the effect of delayed target information. |
| `combined_stress` | Maneuvering target, ocean current, obstacles, delay and UUV physical constraints | Main stress test for the proposed method and all baselines. |

## Table 3. Main Comparison Under `combined_stress`

| Method | Success | Formation time / s | Radius error / m | Max gap / deg | Vertical error / m | Min UUV distance / m | Min obstacle clearance / m | Control energy |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| APF/DVPF delayed | 0% | N/A | 21.16 ± 2.57 | 305.50 ± 12.65 | 3.31 ± 0.89 | 8.28 ± 3.24 | 9.81 ± 1.16 | 257.84 ± 37.71 |
| Fixed virtual points | 25% | 71.31 ± 18.46 | 8.56 ± 2.48 | 132.51 ± 40.10 | 0.60 ± 0.52 | 10.64 ± 2.15 | 6.55 ± 1.74 | 809.47 ± 28.26 |
| Heuristic SVT | 40% | 48.95 ± 17.69 | 7.17 ± 1.34 | 110.41 ± 16.28 | 1.02 ± 0.50 | 11.24 ± 2.28 | 6.22 ± 1.40 | 792.07 ± 23.26 |
| No prediction SVT | 70% | 62.65 ± 25.63 | 5.52 ± 2.10 | 110.74 ± 17.85 | 1.10 ± 0.87 | 13.05 ± 1.65 | 7.10 ± 1.42 | 710.05 ± 69.16 |
| Proposed | 100% | 45.24 ± 11.59 | 1.84 ± 1.50 | 90.17 ± 12.87 | 0.61 ± 0.24 | 13.22 ± 2.31 | 6.56 ± 1.06 | 713.96 ± 33.05 |

Suggested reading:

- Compared with `no_prediction_svt`, the proposed method reduces formation time by 27.8%, radius error by 66.8%, and maximum angular gap by 18.6%.
- Compared with `heuristic_svt`, the proposed method reduces radius error by 74.4%, maximum angular gap by 18.3%, total path length by 5.7%, and control energy by 9.9%.
- Compared with `fixed_virtual_points`, the proposed method reduces radius error by 78.5%, maximum angular gap by 31.9%, and formation time by 36.6%.
- `APF/DVPF delayed` does not form a valid enclosing structure in this stress scenario, so its low energy should not be interpreted as better efficiency.

## Table 4. Ablation Study Under `combined_stress`

| Variant | Change | Success | Formation time / s | Radius error / m | Max gap / deg | Min UUV distance / m | Collision steps | Mean slot distance / m |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Proposed | Full method | 100% | 45.24 ± 11.59 | 1.84 ± 1.50 | 90.17 ± 12.87 | 13.22 ± 2.31 | 0.00 ± 0.00 | 10.98 ± 2.73 |
| No prediction SVT | Remove short-term prediction | 70% | 62.65 ± 25.63 | 5.52 ± 2.10 | 110.74 ± 17.85 | 13.05 ± 1.65 | 0.00 ± 0.00 | 14.65 ± 3.31 |
| Heuristic SVT | Replace Hungarian slots with angle sorting | 40% | 48.95 ± 17.69 | 7.17 ± 1.34 | 110.41 ± 16.28 | 11.24 ± 2.28 | 0.00 ± 0.00 | 26.16 ± 1.75 |
| Proposed fixed margin | Fix tube/safety margins | 100% | 44.43 ± 11.58 | 1.55 ± 0.91 | 89.23 ± 10.17 | 13.74 ± 1.80 | 0.00 ± 0.00 | 11.16 ± 2.18 |
| Proposed no safety | Remove pairwise safety projection | 85% | 45.68 ± 15.76 | 1.40 ± 0.97 | 95.47 ± 11.60 | 10.14 ± 4.56 | 5.55 ± 13.23 | 11.15 ± 2.07 |

Suggested reading:

- Removing prediction decreases success rate from 100% to 70% and increases formation time from 45.24 s to 62.65 s.
- Replacing Hungarian slot allocation with heuristic angle sorting decreases success rate from 100% to 40% and increases mean slot distance from 10.98 m to 26.16 m.
- Removing the safety projection introduces collision steps and reduces the minimum UUV distance, even though some formation-error metrics remain competitive.
- The fixed-margin variant does not underperform the proposed method in this setup. Therefore, adaptive margin should be described as an uncertainty-response mechanism rather than as the primary source of the performance gain.

## Experiment Conclusions for the Manuscript

1. The proposed method is the most reliable method in the combined stress scenario. It reaches 100% success rate across 20 seeds, while `no_prediction_svt`, `heuristic_svt`, `fixed_virtual_points`, and `APF/DVPF delayed` reach 70%, 40%, 25%, and 0%, respectively.

2. Short-term prediction reduces enclosing lag under target maneuvers and observation delay. Compared with `no_prediction_svt`, the proposed method reduces formation time by 27.8%, tail radius error by 66.8%, and maximum angular gap by 18.6%.

3. Hungarian SVT slot allocation improves the 3-D enclosing structure. Compared with `heuristic_svt`, the proposed method greatly reduces mean slot distance and assignment cost, and it also improves radius error, angular gap, path length, and control energy.

4. The safety projection mainly contributes to process safety rather than formation accuracy. Removing it lowers the mean minimum UUV distance from 13.22 m to 10.14 m and produces collision steps, while the full method keeps collision steps at zero.

5. The current evidence for adaptive margin should be stated conservatively. It provides a dynamic tube/safety response to prediction uncertainty, but the fixed-margin ablation does not show a clear performance loss in the current stress scenario.

6. The physical constraints remain satisfied in the formal experiments: speed-violation counts are zero, and the reported acceleration, yaw-rate, pitch-rate and vertical-speed values are bounded by the configured limits.

## Draft Text for Results Section

In the combined stress scenario, the target performs bounded three-dimensional maneuvers while the UUVs are affected by spatially varying ocean current, observation delay, seabed terrain, suspended obstacles and constrained vehicle kinematics. Table 3 shows that the proposed method achieves the highest success rate among all compared methods. The potential-field-style baseline fails to form a valid enclosing structure under delayed observations, while fixed virtual points and heuristic SVT slots exhibit larger radius errors and angular gaps. In contrast, the proposed method maintains a compact SVT structure with a tail radius error of 1.84 m and a maximum angular gap of 90.17 deg.

The ablation results in Table 4 clarify the contribution of each module. Removing short-term prediction increases formation time and radius error, indicating that prediction reduces the lag induced by target maneuvering and delayed observations. Replacing Hungarian slot assignment with a heuristic angular ordering significantly increases the mean slot distance, which confirms that dynamic assignment is useful for maintaining the 3-D SVT structure. Removing the safety projection leads to nonzero collision steps and a lower minimum inter-UUV distance, showing that the safety layer is necessary for process safety.

The adaptive margin mechanism should be interpreted carefully. Although it links the tube width and safety distance to prediction uncertainty, the fixed-margin ablation does not degrade the success rate in the present parameter setting. Therefore, the manuscript should present adaptive margin as an uncertainty-aware safety-envelope mechanism, not as the dominant source of the observed performance improvement. The dominant empirical gains are mainly associated with short-term prediction, Hungarian SVT slot assignment and pairwise safety projection.

