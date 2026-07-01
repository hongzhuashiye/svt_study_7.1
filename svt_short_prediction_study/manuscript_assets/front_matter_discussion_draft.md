# Front Matter, Introduction, Discussion and Conclusion Draft

Source evidence:

- `results/oe_full_20_adaptive/main_comparison_summary.csv`
- `results/oe_full_20_adaptive/ablation_summary.csv`
- `results/oe_full_20_adaptive/prediction_horizon_sensitivity.csv`
- `manuscript_assets/tables_and_results.md`
- `manuscript_assets/methods_section_draft.md`

The prose below is calibrated to the current constrained-kinematic simulation
results. Do not strengthen it into a 6-DOF, field-trial, CBF-QP, MPC or
communication-failure claim.

## Candidate Titles

1. Short-Term Prediction and Spherical Virtual Tube Based Three-Dimensional Enclosing Control for Multi-UUV Systems
2. Three-Dimensional Moving Target Enclosing for Multi-UUV Systems Using Short-Term Prediction and Dynamic Spherical Virtual Tube Assignment
3. Constrained-Kinematic Multi-UUV Enclosing Control With Prediction-Driven Spherical Virtual Tube Assignment

Recommended title: **Three-Dimensional Moving Target Enclosing for Multi-UUV Systems Using Short-Term Prediction and Dynamic Spherical Virtual Tube Assignment**.

Reason: it names the task, the multi-UUV system, and the two strongest supported
technical ideas without overemphasizing adaptive margin.

## Abstract Draft

Three-dimensional enclosing of a moving underwater target is a relevant task
for cooperative UUV operations, but it remains difficult when target
observations are delayed, the target maneuvers in depth, and the vehicles must
respect safety and motion constraints. Existing potential-field and fixed
virtual-point strategies can generate pursuit behavior, but they tend to
suffer from enclosing lag, weak three-dimensional coverage or unsafe
inter-vehicle spacing under stress conditions. This paper proposes a
short-term prediction and spherical virtual tube (SVT) based enclosing method
for multi-UUV systems. A sliding-window least-squares predictor estimates a
short-horizon target center from delayed observations, while a two-layer SVT
defines the desired three-dimensional enclosing shell. UUVs are dynamically
assigned to SVT slots through a Hungarian assignment with switching penalty,
and a lightweight velocity-projection layer enforces inter-UUV safety,
obstacle clearance and constrained-kinematic feasibility. In a combined stress
scenario with target maneuvering, spatially varying current, seabed and
suspended obstacles, observation delay and motion constraints, the proposed
method achieves a 100% success rate over 20 random seeds, compared with 70% for
SVT without prediction, 40% for heuristic SVT assignment, 25% for fixed virtual
points and 0% for a delayed potential-field baseline. The proposed method also
reduces the tail radius error from 5.52 m to 1.84 m relative to the
no-prediction SVT variant and reduces the mean slot distance from 26.16 m to
10.98 m relative to heuristic slot assignment. These results indicate that
short-term prediction and dynamic SVT slot assignment improve three-dimensional
enclosing reliability under constrained-kinematic ocean-simulation conditions.

## Introduction Draft

Cooperative UUV systems are increasingly considered for underwater monitoring,
inspection and defensive surveillance tasks in which a moving object must be
tracked or contained by multiple autonomous vehicles. Compared with
surface-level interception, underwater enclosing is more difficult because the
vehicles move in three dimensions, are affected by ocean current, and must
maintain safe distances while operating with delayed target information. This
paper focuses on the constrained-kinematic problem of enclosing a single moving
underwater target with multiple UUVs in a three-dimensional environment.

Previous studies have investigated multi-AUV or multi-USV pursuit,
interception and hunting through predictive planning, potential-field control,
distributed optimization and three-dimensional enclosing strategies
[@meng_harbour_2021; @sun_cooperative_2023; @zhao_dynamic_2024;
@zhao_distributed_2024; @shi_distributed_2026]. These studies show that
prediction, collision avoidance and environmental robustness are important for
marine cooperative pursuit tasks. However, three issues remain coupled in the
setting considered here. First, delayed target observations cause the enclosing
center to lag behind a maneuvering target. Second, fixed virtual points or
planar ring-like structures do not explicitly guarantee a clear
three-dimensional enclosing geometry. Third, safety correction must be included
without turning a first paper into a heavy MPC, CBF-QP or full 6-DOF
hydrodynamic study.

The key idea of this work is to separate the enclosing problem into a
short-horizon target-center update, a flexible three-dimensional enclosing
structure and a lightweight feasibility layer. The target center is updated by
a sliding-window least-squares predictor using the same delayed observations
available to all compared methods. Around this predicted center, a spherical
virtual tube defines the desired enclosing shell, and two-layer spherical slots
guide the UUVs away from planar degeneration. The slot allocation is solved by
a Hungarian assignment with switching penalty, which allows the UUVs to occupy
the SVT structure dynamically instead of tracking permanently fixed points.

The method is evaluated in six simulation scenarios, including basic
enclosing, maneuvering target, spatially/depth-varying current, seabed terrain
and suspended obstacles, observation delay and a combined stress case. The
experiments compare the proposed method against delayed potential-field
control, fixed virtual points, heuristic SVT slot assignment and SVT without
prediction. Ablation studies further isolate the effects of prediction,
dynamic slot assignment, adaptive margin and pairwise safety projection. The
results show that the strongest empirical gains come from short-term
prediction, Hungarian SVT slot assignment and safety projection. The adaptive
margin is therefore presented conservatively as an uncertainty-aware tube and
safety activation mechanism rather than as the main source of performance
improvement.

The contributions of this paper are threefold. First, a short-term prediction
based SVT center update is introduced to reduce enclosing lag under delayed
target observations. Second, a two-layer SVT with Hungarian slot assignment is
developed to maintain a three-dimensional enclosing structure and reduce
slot-distance errors. Third, a lightweight safety and physical-feasibility
layer is integrated with the SVT controller to maintain inter-UUV distance,
obstacle clearance and constrained-kinematic motion limits in ocean-simulation
scenarios.

## Discussion Draft

The simulation results support three main findings. First, short-term
prediction is useful when the target observation is delayed and the target
maneuvers in three dimensions. In the combined stress scenario, disabling
prediction lowers the success rate from 100% to 70%, increases the formation
time from 45.24 s to 62.65 s and increases the radius error from 1.84 m to
5.52 m. This indicates that the prediction module mainly reduces enclosing lag
rather than acting as a long-term target-trajectory forecaster.

Second, dynamic SVT slot assignment improves the three-dimensional enclosing
structure. The heuristic SVT variant retains prediction and the same SVT
geometry but assigns slots by azimuth sorting. Its success rate drops to 40%,
and its mean slot distance increases to 26.16 m compared with 10.98 m for the
proposed Hungarian assignment. This suggests that the assignment mechanism is
not only a bookkeeping detail; it affects whether the UUVs occupy the intended
upper and lower SVT layers in a balanced way.

Third, the safety projection mainly contributes to process safety rather than
final formation accuracy. Removing the pairwise safety layer still leaves some
formation-error metrics competitive, but it reduces the minimum inter-UUV
distance from 13.22 m to 10.14 m and produces nonzero collision steps. This
distinction is important for writing the paper: the safety layer should be
evaluated with safety metrics, not only with radius error or maximum angular
gap.

The adaptive margin mechanism requires cautious interpretation. The full
method links prediction uncertainty to the effective tube width and safety
distance, and the mechanism curves can be used to show this response. However,
the fixed-margin ablation reaches the same success rate and comparable
formation performance in the present combined stress scenario. Therefore, the
paper should not claim that adaptive margin is the dominant source of the
performance gain. A more defensible statement is that the adaptive margin
provides an uncertainty-aware safety and evaluation margin, while the main
empirical improvements are supported by prediction, dynamic SVT assignment and
safety projection.

The current study also has clear boundaries. The model is constrained
kinematic and does not include full 6-DOF hydrodynamics, actuator dynamics,
acoustic communication loss, perception uncertainty beyond the tested
measurement noise levels, or real-water validation. The target strategy is a
bounded maneuver model rather than an intelligent adversarial evader. These
boundaries are appropriate for a first OE-oriented simulation paper, but they
should be stated explicitly to avoid overclaiming. Future work can extend the
method toward higher-fidelity UUV dynamics, communication-constrained
coordination, stronger target maneuvers and hardware-in-the-loop or field
validation.

## Conclusion Draft

This paper presents a constrained-kinematic multi-UUV enclosing method that
combines short-term target prediction, spherical virtual tube formation and
lightweight safety projection. The proposed method uses delayed target
observations to update a short-horizon enclosing center, assigns UUVs to
two-layer SVT slots through a Hungarian assignment, and enforces inter-UUV and
obstacle safety together with speed, acceleration, yaw, turning, pitch and
vertical-speed limits.

Across the formal 20-seed combined stress experiments, the proposed method
achieves the highest success rate and the lowest radius error among the tested
methods. The ablation results show that prediction reduces enclosing lag,
Hungarian slot assignment improves the three-dimensional SVT structure, and
safety projection reduces close-distance risk. These results support the use
of prediction-driven SVT assignment as a moderate-complexity approach for
three-dimensional multi-UUV enclosing under constrained ocean-simulation
conditions.

The present work remains a simulation-level study. It does not claim full
6-DOF hydrodynamic validation or real-water deployment. Extending the method to
vehicle-specific dynamics, acoustic communication constraints and experimental
validation is an important next step.

## Claim-Evidence Map

| Claim | Evidence | Status |
|---|---|---|
| Prediction reduces enclosing lag. | Proposed vs no_prediction_svt in combined_stress: success 100% vs 70%, formation time 45.24 s vs 62.65 s, radius error 1.84 m vs 5.52 m. | Supported |
| Dynamic SVT slot assignment improves 3-D structure. | Proposed vs heuristic_svt: success 100% vs 40%, mean slot distance 10.98 m vs 26.16 m, radius error 1.84 m vs 7.17 m. | Supported |
| Safety projection reduces close-distance risk. | Proposed vs proposed_no_safety: minimum UUV distance 13.22 m vs 10.14 m, collision steps 0.00 vs 5.55. | Supported |
| Adaptive margin is useful as an uncertainty-response mechanism. | Fig. 7 mechanism curves and logged effective_tube_width/effective_safe_distance fields. | Supported as a mechanism |
| Adaptive margin is the dominant source of performance gain. | Fixed-margin ablation is competitive with proposed. | Not supported |
| The method is physically executable under the simulated constraints. | Formal results report zero speed violations and bounded acceleration/yaw/pitch/vertical speed. | Supported within constrained-kinematic scope |

## Items Requiring Author Verification Before Submission

1. Verify citation keys such as `@meng_harbour_2021` and
   `@shi_distributed_2026` against Zotero before final submission.
2. Confirm whether the target journal requires British or American spelling.
3. Keep the default prediction horizon consistent with the current formal
   results: the current code and tables use `T_p = 1.0 s`, not the earlier
   idea of `T_p = 3 s`.
4. Decide whether to include all 10 figures in the main text or move some to
   supplementary material.
