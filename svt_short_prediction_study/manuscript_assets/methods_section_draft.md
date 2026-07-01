# Methods Draft

Working title:

**Short-Term Prediction and Spherical Virtual Tube Based 3D Moving Target Enclosing Control for Multi-UUV Systems**

This draft is written to match the current implementation in
`src/svt_study/simulation.py`. It intentionally describes a constrained
kinematic simulation study, not a full 6-DOF hydrodynamic validation.

## Method Claim Boundary

The proposed method contains three publishable but moderate-complexity
components:

1. A sliding-window least-squares short-term predictor for delayed target
   observations.
2. A spherical virtual tube (SVT) with two-layer 3-D slots and Hungarian
   assignment.
3. A lightweight safety projection with UUV-UUV, obstacle and physical
   feasibility constraints.

The adaptive margin should be stated as an uncertainty-aware engineering
mechanism. The current results support that it changes the effective tube
width and safety activation distance, but they do not support claiming it as
the dominant source of performance improvement.

## 3.1 Problem Formulation and Constrained Kinematics

Consider a group of \(n_a\) UUVs enclosing a moving underwater target in the
navigation frame \(\{n\}\). The position of the \(i\)-th UUV is denoted by
\(\boldsymbol{p}_i^n=[x_i,y_i,z_i]^\top\in\mathbb{R}^3\), and the target
position is denoted by \(\boldsymbol{p}_T^n\). The task is to drive the UUVs
to a three-dimensional enclosing formation around the moving target while
respecting inter-vehicle safety, environmental obstacles and basic motion
limits.

The vehicle-level model is kept at the position-kinematic level:

\[
\dot{\boldsymbol{p}}_i^n
= \boldsymbol{u}_i^n+\boldsymbol{v}_c^n(\boldsymbol{p}_i^n,t),
\quad i=1,\ldots,n_a ,
\]

where \(\boldsymbol{u}_i^n\) is the commanded water-relative velocity and
\(\boldsymbol{v}_c^n(\boldsymbol{p}_i^n,t)\) is the ocean-current velocity in
the navigation frame. The command is subject to speed, acceleration,
yaw-rate, turning-radius, pitch-rate, pitch-angle and vertical-speed limits:

\[
\|\boldsymbol{u}_i^n\|\le u_{\max},\quad
\frac{\|\boldsymbol{u}_i^n(t_k)-\boldsymbol{u}_i^n(t_{k-1})\|}{\Delta t}
\le a_{\max},
\]

\[
|\dot{\psi}_i|\le \dot{\psi}_{\max},\quad
R_{\mathrm{turn},i}\ge R_{\min},\quad
|\theta_i|\le \theta_{\max},\quad
|\dot{\theta}_i|\le \dot{\theta}_{\max},\quad
|u_{i,z}^n|\le w_{\max}.
\]

These constraints are imposed after the nominal controller and safety
projection, preventing instantaneous changes that are inconsistent with UUV
motion. The study therefore evaluates constrained-kinematic feasibility rather
than full 6-DOF dynamics.

## 3.2 Delayed Target Observation and Short-Term Prediction

All methods use the same delayed target-information condition. At time
\(t_k\), the controller receives a delayed target observation:

\[
\boldsymbol{y}_T(t_k)
=\boldsymbol{p}_T^n(t_k-\tau_k)+\boldsymbol{\epsilon}_k ,
\]

where \(\tau_k\) is either fixed or bounded time-varying depending on the
scenario. In the current simulations, the combined-stress and delay scenarios
use \(\tau_k\in[0.6,1.4]\) s around a nominal 1.0 s delay.

The target velocity is estimated from a sliding window of recent observations
\(\{(t_j,\boldsymbol{y}_T(t_j))\}_{j=k-L+1}^{k}\). A first-order least-squares
fit is used independently in the three position coordinates:

\[
\boldsymbol{y}_T(t_j)\approx
\bar{\boldsymbol{p}}_T+
\hat{\boldsymbol{v}}_T(t_j-\bar{t}),
\quad
\bar{t}=\frac{1}{L}\sum_j t_j .
\]

The estimated velocity \(\hat{\boldsymbol{v}}_T\) and the latest delayed
target observation are then used to define the short-term enclosing center:

\[
\boldsymbol{c}(t_k)
=\boldsymbol{y}_T(t_k)+T_p\hat{\boldsymbol{v}}_T(t_k),
\]

where \(T_p\) is the prediction horizon. When prediction is disabled, the
center is simply the delayed observed target position.

The predictor also computes a scalar uncertainty from the observation delay,
least-squares residual and local maneuver intensity:

\[
\epsilon_p(t_k)
=\mathrm{sat}_{[0,\epsilon_{\max}]}
\left(
k_\tau v_T^{\max}\tau_k+k_\rho\rho_k+k_m m_k T_p
\right),
\]

where \(\rho_k\) is the fitting residual and \(m_k\) is the variation of recent
finite-difference velocities. This uncertainty is not used as a probabilistic
covariance; it is a bounded engineering margin for tube and safety activation.

## 3.3 Spherical Virtual Tube and Two-Layer Slots

The desired enclosing structure is defined as a spherical virtual tube around
the predicted center:

\[
\mathcal{T}(t_k)=
\left\{
\boldsymbol{p}\in\mathbb{R}^3:
\left|\|\boldsymbol{p}-\boldsymbol{c}(t_k)\|-R_d\right|
\le \delta_R(t_k)
\right\},
\]

where \(R_d\) is the desired enclosing radius and \(\delta_R(t_k)\) is the
effective tube half-width. In the proposed method,

\[
\delta_R(t_k)=\delta_{R,0}+\beta_R\epsilon_p(t_k).
\]

For six UUVs, the implementation uses a two-layer spherical slot structure
with three upper-layer and three lower-layer slots. More generally, a unit slot
direction is written as

\[
\boldsymbol{s}_k=
\begin{bmatrix}
\sqrt{1-h^2}\cos\alpha_k\\
\sqrt{1-h^2}\sin\alpha_k\\
\sigma_k h
\end{bmatrix},
\quad \sigma_k\in\{+1,-1\},
\]

where \(h\) controls the vertical separation between the two layers. The
desired slot position is

\[
\boldsymbol{q}_k(t_k)=\boldsymbol{c}(t_k)+R_d\boldsymbol{s}_k.
\]

The SVT is therefore not a planar ring. It evaluates both radial enclosure and
vertical distribution, reducing the tendency of the group to collapse into a
two-dimensional formation.

## 3.4 Dynamic SVT Slot Assignment

At each control step, the proposed method assigns UUVs to spherical slots by a
Hungarian minimum-cost assignment:

\[
\pi^\star
=\arg\min_{\pi}
\sum_{i=1}^{n_a}
\left(
\|\boldsymbol{p}_i^n-\boldsymbol{q}_{\pi(i)}\|^2
+\lambda_{\mathrm{sw}}\mathbf{1}_{\pi(i)\ne\pi_{i,k-1}}
\right),
\]

where \(\pi(i)\) is the slot assigned to UUV \(i\), \(\pi_{i,k-1}\) is its
previous slot, and \(\lambda_{\mathrm{sw}}\) penalizes unnecessary slot
switching. The implementation records assignment cost, switch count, mean slot
distance and maximum slot distance. The `heuristic_svt` baseline replaces this
Hungarian assignment with azimuth-angle sorting, which makes it a direct
ablation of dynamic slot allocation.

## 3.5 Nominal SVT Enclosing Control

For the assigned slot, define

\[
\boldsymbol{r}_i=\boldsymbol{p}_i^n-\boldsymbol{c},\quad
r_i=\|\boldsymbol{r}_i\|,\quad
\boldsymbol{e}_{r,i}=\frac{\boldsymbol{r}_i}{\|\boldsymbol{r}_i\|}.
\]

The nominal command combines center feedforward, radial regulation, angular
gap balancing, weak slot phase alignment, vertical-layer regulation and ocean
current compensation:

\[
\boldsymbol{u}_{i,\mathrm{nom}}^n
=
\hat{\boldsymbol{v}}_T
-k_r(r_i-R_d)\boldsymbol{e}_{r,i}
+k_g\frac{\Delta\alpha_i^+-\Delta\alpha_i^-}{2\pi/n_a}\boldsymbol{e}_{t,i}
+k_s\mathrm{wrap}(\alpha_{\pi(i)}-\alpha_i)\boldsymbol{e}_{t,i}
-k_z(z_i^r-z_{\pi(i)}^d)\boldsymbol{e}_z
-\boldsymbol{v}_c^n(\boldsymbol{p}_i^n,t).
\]

Here \(\Delta\alpha_i^+\) and \(\Delta\alpha_i^-\) are the forward and backward
angular gaps around the predicted center, \(\boldsymbol{e}_{t,i}\) is the
tangential direction in the horizontal plane, and \(z_{\pi(i)}^d=R_d s_{\pi(i),z}\).
The actual implementation additionally smooths the command using the previous
command before speed clipping.

The radial controller still tracks \(R_d\). The flexible tube is used as an
effective enclosing-quality and safety margin, rather than as a separate
optimal-control barrier.

## 3.6 Safety Projection and Environmental Constraints

The pairwise safety distance is enlarged when prediction uncertainty increases:

\[
d_{\mathrm{safe}}(t_k)=d_0+\beta_d\epsilon_p(t_k).
\]

Given the nominal commands, a lightweight iterative velocity projection is
applied to reduce closing motion and add separating corrections when the
one-step predicted pair distance approaches the near-miss region:

\[
\left\|
\boldsymbol{p}_i^n+\Delta t(\boldsymbol{u}_i^n+\boldsymbol{v}_{c,i}^n)
-\boldsymbol{p}_j^n-\Delta t(\boldsymbol{u}_j^n+\boldsymbol{v}_{c,j}^n)
\right\|
\ge d_{\mathrm{safe}}(t_k).
\]

This projection is intentionally lightweight. It should be described as a
minimum-correction or velocity-projection layer, not as CBF-QP or MPC.

Static environmental constraints are represented by seabed terrain obstacles
and suspended spherical obstacles. The same margin idea is used to activate
obstacle corrections earlier under larger prediction uncertainty. After
pairwise and obstacle corrections, the physical-limit layer enforces the UUV
speed, acceleration, turning, pitch and vertical-speed bounds.

## 3.7 Baselines and Ablations

The main comparison methods are:

| Method | Role |
|---|---|
| `apf_dvpf_delayed` | Potential-field-style baseline using delayed target observations. |
| `fixed_virtual_points` | Prediction with fixed layered virtual points. |
| `heuristic_svt` | Prediction + SVT, but slot assignment is angle-sorted rather than Hungarian. |
| `no_prediction_svt` | SVT and safety projection without short-term prediction. |
| `proposed` | Prediction + Hungarian SVT slots + adaptive margins + safety projection. |

The ablation set is:

| Method | Removed or changed component |
|---|---|
| `no_prediction_svt` | Removes short-term prediction. |
| `heuristic_svt` | Replaces Hungarian assignment with heuristic slot sorting. |
| `proposed_fixed_margin` | Keeps prediction and Hungarian slots but fixes tube width and safety distance. |
| `proposed_no_safety` | Removes pairwise safety projection. |

All baselines are evaluated with the same delayed target observations. No
baseline uses the true future target position.

## 3.8 Simulation Scenarios and Success Criterion

The six formal scenarios are `basic`, `maneuver`, `current`,
`obstacle_terrain`, `delay` and `combined_stress`. The combined-stress scenario
contains target maneuvering, spatially/depth-varying ocean current, seabed and
suspended obstacles, bounded time-varying target-observation delay and the UUV
physical constraints.

An enclosing run is marked successful only if a formation is maintained for a
continuous 10 s window while satisfying radial error, maximum angular gap,
vertical distribution, UUV-UUV safety, obstacle clearance and physical
constraint requirements. The reported metrics include success rate, formation
time, radius error, maximum angular gap, vertical error, inter-UUV minimum
distance, obstacle clearance, prediction uncertainty, slot switching, path
length, control-energy proxy and computation time.

## Notes for Manuscript Wording

- Use "constrained-kinematic simulation" consistently.
- Use "short-term prediction" or "sliding-window least-squares prediction",
  not "Kalman filtering", unless the estimator is changed.
- Use "lightweight velocity projection" for safety, not "CBF-QP" or "MPC".
- The strongest supported contributions are prediction, dynamic SVT slot
  assignment and safety projection.
- Adaptive margin can be framed as improving uncertainty awareness and safety
  activation. Do not claim that it clearly improves all performance metrics,
  because `proposed_fixed_margin` remains competitive in the current 20-seed
  ablation.

