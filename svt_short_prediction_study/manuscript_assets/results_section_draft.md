# Draft: Simulation Experiments and Results

## Intended Claim

在受限运动学、目标机动、观测延迟、海流和静态障碍物共同存在的三维水下场景中，短时预测和动态 SVT 槽位分配能够改善围捕形成质量，轻量安全投影能够降低 UUV 间碰撞风险。

Boundary: the evidence is from constrained-kinematic simulation, not 6-DOF hydrodynamic validation or field trials.

## Section Outline

1. Experimental setup and metrics.
2. Main comparison under six scenarios, with `combined_stress` as the main stress test.
3. Ablation study for prediction, Hungarian slot assignment, adaptive margin and safety projection.
4. Sensitivity and robustness analysis.
5. Physical feasibility and limitations.

## 4. Simulation Experiments

### 4.1 Experimental Setup

The proposed method was evaluated in a constrained three-dimensional multi-UUV simulation environment. Six UUVs were required to enclose one moving target with a desired SVT radius of 22 m. The target reference speed was 0.75 m/s, and the maximum water-relative speed of each UUV was set to 1.125 m/s, corresponding to a target:UUV speed ratio of 1:1.5. The UUV commands were constrained by maximum speed, acceleration, yaw rate, minimum turning radius, pitch rate, pitch angle and vertical speed. The simulation period was 0.2 s and each run lasted 120 s.

Six scenarios were considered: basic enclosing, maneuvering target, spatially varying current, obstacle terrain, observation delay and a combined stress scenario. The combined stress scenario included target maneuvering, spatially/depth-varying ocean current, seabed terrain, suspended obstacles, bounded time-varying observation delay and UUV physical constraints. All methods were evaluated using the same delayed target-information condition; no baseline was allowed to access the future or true current target position beyond its specified observation model.

The enclosing performance was measured by success rate, formation time, mean radius error, maximum angular gap and vertical distribution error. Safety and engineering feasibility were evaluated using minimum inter-UUV distance, collision steps, minimum obstacle clearance, control energy and physical-constraint violation counts. Each statistical result was obtained from 20 random seeds.

### 4.2 Main Comparison

Table 3 compares the proposed method with four baselines in the combined stress scenario. The APF/DVPF delayed baseline failed to form a valid enclosing structure in all 20 seeds, indicating that potential-field-style hunting control is not sufficient under delayed observations and three-dimensional environmental constraints. Fixed virtual points and heuristic SVT improved the enclosing behavior but still produced lower success rates and larger structural errors. In contrast, the proposed method achieved a 100% success rate with a formation time of 45.24 s, a tail radius error of 1.84 m and a maximum angular gap of 90.17 deg.

The comparison with `no_prediction_svt` shows the effect of short-term prediction. Removing prediction reduced the success rate from 100% to 70%, increased the formation time from 45.24 s to 62.65 s and increased the tail radius error from 1.84 m to 5.52 m. These results indicate that updating the SVT center with a short-term prediction reduces the lag caused by target maneuvering and delayed observations.

The comparison with `heuristic_svt` shows the role of dynamic slot assignment. Replacing Hungarian assignment with angular sorting increased the radius error from 1.84 m to 7.17 m and the mean slot distance from 10.98 m to 26.16 m. The proposed assignment strategy also reduced control energy by 9.9% and total path length by 5.7% relative to the heuristic SVT baseline. This suggests that dynamic assignment helps maintain the intended three-dimensional SVT structure without excessive path correction.

### 4.3 Ablation Study

Table 4 reports the ablation results in the combined stress scenario. Removing the prediction module produced the most direct degradation in formation time and radius error, confirming that the short-term prediction is necessary when the enclosing center is affected by target maneuvering and observation delay. Replacing Hungarian slot allocation with heuristic slot sorting reduced the success rate to 40% and produced the largest mean slot distance, which supports the use of a minimum-cost assignment for maintaining the SVT slots.

The safety-projection ablation produced a different failure mode. Without the pairwise safety projection, the method still achieved competitive formation-error values, but the mean minimum inter-UUV distance decreased from 13.22 m to 10.14 m and nonzero collision steps appeared. This result indicates that the safety projection mainly improves process safety rather than the final formation geometry.

The adaptive-margin ablation should be interpreted conservatively. The fixed-margin variant did not underperform the proposed method in success rate, formation time or radius error under the present parameter setting. Therefore, the adaptive margin is treated as an uncertainty-aware tube and safety-envelope mechanism, rather than as the dominant source of performance improvement. The main empirical gains in the current experiments are more directly supported by the short-term prediction, Hungarian SVT slot assignment and safety projection.

### 4.4 Sensitivity and Robustness Analysis

The prediction-horizon sensitivity experiment showed that moderate prediction horizons preserve high success rates, while overly long horizons increase prediction error and formation time. This is consistent with the design goal of short-term prediction: the predictor should compensate for delay and short-horizon maneuvering, but it should not be treated as a long-term trajectory forecast. Delay, speed-ratio, current-strength and measurement-noise sweeps were also generated to support the robustness discussion and supplementary analysis.

The speed-current heatmap provides an additional boundary check. It shows that the enclosing performance depends on the relative speed margin and current intensity. The nominal configuration used in the main experiments, target:UUV = 1:1.5, lies in a feasible operating range for the proposed constrained-kinematic controller. This analysis should be used to frame the method as a practical simulation-level controller rather than an unlimited pursuit strategy.

### 4.5 Physical Feasibility

The proposed method was evaluated with explicit motion constraints. Across the formal experiments, the reported speed-violation counts were zero, and the maximum acceleration, yaw rate, pitch rate and vertical speed remained bounded by the configured limits. This supports the use of the simulation as a constrained-kinematic study. However, the model does not include full 6-DOF hydrodynamics, actuator dynamics, acoustic communication losses or real-water validation. These factors should be discussed as limitations and future work rather than implied as already solved.

## Claim-Evidence Map

| Claim | Evidence | Status |
|---|---|---|
| Short-term prediction reduces enclosing lag. | Proposed vs `no_prediction_svt`: formation time 45.24 s vs 62.65 s; radius error 1.84 m vs 5.52 m. | Supported |
| Dynamic SVT slot assignment improves 3-D structure. | Proposed vs `heuristic_svt`: mean slot distance 10.98 m vs 26.16 m; radius error 1.84 m vs 7.17 m. | Supported |
| Safety projection reduces collision risk. | Proposed vs `proposed_no_safety`: collision steps 0.00 vs 5.55; min UUV distance 13.22 m vs 10.14 m. | Supported |
| Adaptive margin is a major performance source. | `proposed_fixed_margin` does not underperform proposed. | Not supported as a major performance claim; keep as uncertainty-response mechanism. |
| The method is physically executable at the simulated kinematic level. | Zero speed violations and bounded acceleration/yaw/pitch/vertical speed in formal results. | Supported within constrained-kinematic scope |

## Chinese Notes

- 这版结果段不要把 adaptive margin 写成核心性能提升来源。它可以保留为机制，但主贡献证据应该落在 prediction、Hungarian slot assignment 和 safety projection。
- APF/DVPF 的能耗低不是优势，因为它没有成功形成围捕结构。写作时要避免让审稿人误读成“APF 更省能”。
- `combined_stress` 是正文主场景；其他场景可以用于说明 proposed 在不同扰动下都能跑通，但不要把正文表格做得过大。
- 物理约束部分要明确是 constrained-kinematic feasibility，不要暗示已经完成 6-DOF 水动力或实海试验证。

