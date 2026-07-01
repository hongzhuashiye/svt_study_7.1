# Three-Dimensional Moving Target Enclosing for Multi-UUV Systems Using Short-Term Prediction and Dynamic Spherical Virtual Tube Assignment

## Abstract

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

Keywords: multi-UUV; target enclosing; spherical virtual tube; short-term
prediction; Hungarian assignment; constrained kinematics; ocean current

## 1. Introduction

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

## 2. Related Work

Multi-AUV search, tracking and interception have been widely studied because a
single AUV is limited by energy, sensing range and communication capability.
Cao et al. combined Glasius bio-inspired neural-network search with
bio-inspired cascaded tracking control for multi-AUV target search and
tracking in unknown underwater environments [@cao_multi-auv_2018]. Meng et al.
further studied harbour protection and proposed a prediction planning
interception (PPI) method in which sonar-based target motion is used to predict
an intercept point before APF path planning is performed
[@meng_harbour_2021]. These works support the value of prediction and
multi-AUV cooperation for underwater target tasks. However, the PPI setting is
mainly two-dimensional, and Meng et al. explicitly identify
three-dimensional intercept-point prediction as a future difficulty. The
present work therefore focuses on 3D enclosing rather than 2D intercept-point
planning.

Potential-field and pursuit-evasion methods provide lightweight mechanisms for
underwater cooperative hunting and obstacle avoidance. Sun et al. studied
pursuit-evasion with static irregular and dynamic obstacles, combining
self-organizing encirclement, least-squares target prediction, APF-based
obstacle avoidance and dynamic-obstacle reasoning [@sun_cooperative_2023].
Zhao et al. proposed a dynamic velocity potential field (DVPF) method for
multi-AUV cooperative hunting, introducing velocity information into
attractive and repulsive terms to reduce unnecessary detours and path
oscillation [@zhao_dynamic_2024]. These methods are computationally attractive
and relevant as baselines, but they remain more reactive than structural: they
do not directly define and evaluate a 3D enclosing shell with explicit upper
and lower spatial coverage. In this paper, APF/DVPF-like control is therefore
used as a delayed-information baseline rather than as the main method.

Short-term prediction and constrained optimization have recently been used to
improve cooperative hunting under limited information. Zhao et al. proposed
distributed short-term predictive control (DSPC), where each AUV solves a
local multi-constraint optimization problem over a prediction horizon using
target attraction, AUV interaction, collision-avoidance and control-effort
terms [@zhao_distributed_2024]. This line of work shows that short-horizon
prediction is more suitable than long-term forecasting under limited
underwater sensing and communication. The present method adopts the same
practical insight, but keeps the first-paper method lighter: the target center
is updated by sliding-window least-squares prediction, and safety is enforced
by a velocity-projection layer rather than a full predictive optimization or
MPC formulation.

Three-dimensional target enclosing under ocean currents is the closest line to
the present paper. Shi et al. proposed a distributed controller for
unicycle-type AUVs to achieve spherical target encirclement in 3D under
ocean-current disturbances, using local relative information and auxiliary
variables [@shi_distributed_2026]. This work provides strong motivation for
spherical enclosing rather than planar rings, and it shows that ocean currents
must be considered in 3D AUV encirclement. Its future-work discussion also
points to unknown target trajectories, vehicle dynamics, actuator constraints
and experimental validation as open directions. The present work addresses
part of this gap from a simulation-control perspective by combining short-term
target prediction, a spherical virtual tube with dynamic slot assignment, and
explicit constrained-kinematic and safety checks.

Overall, existing OE studies support prediction, cooperative hunting, obstacle
avoidance and spherical encirclement as relevant building blocks. The gap
addressed here is their combination in a moderate-complexity 3D moving-target
enclosing controller: delayed target observations are compensated by
short-term prediction, the enclosing geometry is represented by a two-layer SVT
rather than fixed planar points, and safety/physical feasibility are evaluated
under current, obstacles and motion constraints. The method is deliberately
bounded as a constrained-kinematic simulation study, leaving full
hydrodynamic modeling, communication dropouts and real-water validation for
future work.

## 3. Problem Formulation and Method

The detailed formulas are maintained in `method_formulas.tex`, and the prose
version is maintained in `methods_section_draft.md`. The final manuscript
section should include the following subsections.

### 3.1 Constrained-Kinematic Model

Use the navigation-frame position-level model
\(\dot{\boldsymbol{p}}_i^n=\boldsymbol{u}_i^n+\boldsymbol{v}_c^n(\boldsymbol{p}_i^n,t)\).
State clearly that this is a constrained-kinematic simulation model, not a
full 6-DOF hydrodynamic model. Include the speed, acceleration, yaw-rate,
turning-radius, pitch-rate, pitch-angle and vertical-speed limits.

### 3.2 Short-Term Prediction From Delayed Target Observations

All methods receive the same delayed target observation. The proposed method
uses a sliding-window least-squares velocity estimate and predicts the
short-horizon enclosing center. The current formal results use
`prediction_horizon = 1.0 s`.

### 3.3 Spherical Virtual Tube and Two-Layer Slots

Define the SVT as the shell
\(|\|\boldsymbol{p}-\boldsymbol{c}(t_k)\|-R_d|\le\delta_R(t_k)\).
For six UUVs, the implementation uses three upper-layer and three lower-layer
slot directions. This section should emphasize that SVT is a 3D enclosing
structure, not a planar ring.

### 3.4 Hungarian Dynamic Slot Assignment

At each control step, assign UUVs to SVT slots by Hungarian assignment with a
slot-switching penalty. Use `heuristic_svt` as the direct ablation of this
component.

### 3.5 Nominal SVT Control and Safety Projection

Describe the radial, angular, slot-alignment, vertical and current-compensation
terms. Then describe the pairwise safety projection and obstacle-safety
correction as lightweight velocity corrections. Do not describe this layer as
CBF-QP or MPC.

## 4. Simulation Experiments

### 4.1 Experimental Setup

The proposed method was evaluated in a constrained three-dimensional multi-UUV
simulation environment. Six UUVs were required to enclose one moving target
with a desired SVT radius of 22 m. The target reference speed was 0.75 m/s, and
the maximum water-relative speed of each UUV was set to 1.125 m/s,
corresponding to a target:UUV speed ratio of 1:1.5. The UUV commands were
constrained by maximum speed, acceleration, yaw rate, minimum turning radius,
pitch rate, pitch angle and vertical speed. The simulation period was 0.2 s
and each run lasted 120 s.

Six scenarios were considered: basic enclosing, maneuvering target, spatially
varying current, obstacle terrain, observation delay and a combined stress
scenario. The combined stress scenario included target maneuvering,
spatially/depth-varying ocean current, seabed terrain, suspended obstacles,
bounded time-varying observation delay and UUV physical constraints. All
methods were evaluated using the same delayed target-information condition; no
baseline was allowed to access the future or true current target position
beyond its specified observation model.

The enclosing performance was measured by success rate, formation time, mean
radius error, maximum angular gap and vertical distribution error. Safety and
engineering feasibility were evaluated using minimum inter-UUV distance,
collision steps, minimum obstacle clearance, control energy and
physical-constraint violation counts. Each statistical result was obtained from
20 random seeds.

### 4.2 Main Comparison

In the combined stress scenario, the proposed method achieved a 100% success
rate with a formation time of 45.24 s, a tail radius error of 1.84 m and a
maximum angular gap of 90.17 deg. The no-prediction SVT, heuristic SVT, fixed
virtual points and delayed APF/DVPF baselines achieved success rates of 70%,
40%, 25% and 0%, respectively.

### 4.3 Ablation Study

Removing prediction increased formation time and radius error. Replacing
Hungarian slot assignment with heuristic angular sorting increased slot
distance and reduced success rate. Removing pairwise safety projection reduced
minimum inter-UUV distance and produced nonzero collision steps. The
fixed-margin ablation remained competitive, so adaptive margin should be
interpreted as an uncertainty-response mechanism rather than as the dominant
performance source.

### 4.4 Sensitivity and Robustness

Prediction-horizon sensitivity shows that moderate short horizons are
preferable. The current formal default is 1.0 s. Longer horizons maintain
success in the tested maneuver setting but increase formation time. Current,
speed-ratio and measurement-noise sweeps provide the robustness boundary and
should be reported as supporting evidence rather than overstated as universal
guarantees.

### 4.5 Physical Feasibility

The proposed method is evaluated with explicit motion constraints. The formal
results report zero speed violations and bounded acceleration, yaw rate, pitch
rate and vertical speed. This supports constrained-kinematic feasibility, but
not full hydrodynamic validation.

## 5. Discussion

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
should be stated explicitly to avoid overclaiming.

## 6. Conclusion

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
safety projection reduces close-distance risk. These results support the use of
prediction-driven SVT assignment as a moderate-complexity approach for
three-dimensional multi-UUV enclosing under constrained ocean-simulation
conditions.

The present work remains a simulation-level study. It does not claim full
6-DOF hydrodynamic validation or real-water deployment. Extending the method to
vehicle-specific dynamics, acoustic communication constraints and experimental
validation is an important next step.

## Figure and Table Placement Plan

- Fig. 1: algorithm framework.
- Fig. 2: clean SVT structure.
- Fig. 3: combined-stress trajectory views.
- Fig. 4: enclosing process snapshots.
- Fig. 5: formation-error curves.
- Fig. 6: safety curves.
- Fig. 7: mechanism curves.
- Fig. 8: physical-constraint curves.
- Fig. 9: main comparison boxplots.
- Fig. 10: ablation and robustness.
- Table 1: simulation parameters.
- Table 2: scenario settings.
- Table 3: main comparison.
- Table 4: ablation study.

## References

Use `references_oe_core.bib` as the current core reference file. More
references should be added before submission, but the six entries already cover
the directly read OE papers used to motivate the method and baselines.

