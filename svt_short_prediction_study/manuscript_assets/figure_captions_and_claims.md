# Figure Captions and Figure-Claim Map

Source figure directory:

`results/oe_full_20_adaptive/figures`

The main-text figures should be used to answer different questions. Avoid
letting one figure carry mechanism, trajectory, safety and statistical claims
at the same time.

## Main Figure Set

### Fig. 1. Algorithm framework of the proposed prediction-driven SVT enclosing method.

Suggested caption:

**Fig. 1. Algorithm framework.** Delayed target observations are processed by a
sliding-window least-squares predictor to update the short-term enclosing
center. A spherical virtual tube (SVT) generates two-layer three-dimensional
slots, which are assigned to UUVs through Hungarian assignment with a switching
penalty. The nominal SVT command is then corrected by pairwise safety,
obstacle-avoidance and constrained-kinematic feasibility layers before being
applied to the UUVs.

Claim supported: method organization and fair information flow.

Risk: do not imply centralized MPC or CBF-QP.

### Fig. 2. Clean SVT mechanism.

Suggested caption:

**Fig. 2. Spherical virtual tube and two-layer slot structure.** The SVT is
defined around the predicted target center with desired radius \(R_d\), tube
range \([R_{\min},R_{\max}]\), upper and lower spherical slots, and an
uncertainty-dependent effective tube width. The figure isolates the mechanism
from obstacles and long trajectories to show that the intended enclosing
structure is three-dimensional rather than a planar ring.

Claim supported: definition of SVT geometry and flexible tube margin.

Risk: this is a mechanism figure, not experimental evidence.

### Fig. 3. Combined stress trajectory views.

Suggested caption:

**Fig. 3. Representative enclosing trajectories in the combined stress
scenario.** The proposed method is shown in 3D, top and side views under target
maneuvering, spatially/depth-varying current, simplified seabed terrain,
suspended obstacles, observation delay and UUV motion constraints. The SVT
boundary indicates the final enclosing structure, while the target and UUV
paths show the approach and formation process.

Claim supported: qualitative feasibility in the most comprehensive scenario.

Risk: keep environmental elements visually secondary. Do not use this figure
as the only proof of safety; use Fig. 6 and Table 4 for safety evidence.

### Fig. 4. Enclosing process snapshots.

Suggested caption:

**Fig. 4. Temporal snapshots of the enclosing process.** Six snapshots show the
transition from initial pursuit to three-dimensional SVT enclosing. The target
trajectory, UUV positions and SVT boundary illustrate how the enclosing shell
is gradually formed around the moving predicted center.

Claim supported: process-level interpretation of formation evolution.

Risk: choose timestamps that show progression without overcrowding.

### Fig. 5. Formation-error curves.

Suggested caption:

**Fig. 5. Formation-error histories for representative methods.** Radius
error, maximum angular gap, vertical distribution error and tube-violation
count are compared over time, with the corresponding success thresholds
marked as dashed reference lines. The proposed method converges to lower
radial and angular errors than the no-prediction and heuristic-SVT variants in
the combined stress case.

Claim supported: prediction and SVT assignment improve formation quality.

Risk: do not over-interpret a single seed. Use this figure as a representative
history and rely on Fig. 9 and Tables 3-4 for statistical evidence.

### Fig. 6. Safety curves.

Suggested caption:

**Fig. 6. Safety metrics during enclosing.** Minimum inter-UUV distance is
plotted together with the effective safety distance, and obstacle clearance is
shown together with its threshold. The safety-projection layer keeps the full
method above the required safety margins, whereas the no-safety ablation
exposes close-distance risk.

Claim supported: pairwise safety projection and obstacle safety are necessary
for process safety.

Risk: do not claim "collision-free in all possible conditions"; the claim is
limited to tested simulation scenarios.

### Fig. 7. Mechanism curves.

Suggested caption:

**Fig. 7. Mechanism diagnostics of prediction uncertainty and SVT assignment.**
The first two panels compare the proposed Hungarian SVT slot allocation with
the heuristic azimuth-sorting assignment in terms of mean slot distance and
slot cost. The third panel reports prediction uncertainty together with the
uncertainty-dependent tube-width and safety-distance increments. These
diagnostics show how dynamic slot allocation improves SVT occupancy and how
the predictor feeds the flexible tube and safety margins.

Claim supported: Hungarian assignment reduces slot mismatch relative to the
heuristic allocation; adaptive margin mechanism exists and is logged.

Risk: do not use this figure to claim adaptive margin dominates performance,
because the fixed-margin ablation remains competitive.

### Fig. 8. Physical constraint histories.

Suggested caption:

**Fig. 8. Constrained-kinematic feasibility.** Command speed, acceleration,
yaw rate, pitch rate and vertical speed remain bounded by the configured UUV
limits in the representative combined stress run. This supports the
constrained-kinematic feasibility of the simulated commands.

Claim supported: the controller respects the configured motion limits in the
simulation.

Risk: this is not a full 6-DOF hydrodynamic validation.

### Fig. 9. Main comparison boxplots.

Suggested caption:

**Fig. 9. Statistical comparison over 20 seeds.** Boxplots summarize the main
formation, safety and cost metrics for APF/DVPF delayed, fixed virtual points,
heuristic SVT, no-prediction SVT and the proposed method in the combined
stress scenario. The proposed method gives the most reliable enclosing
performance across random initial conditions.

Claim supported: main statistical comparison and random-seed variability.

Risk: boxplots should be used with Table 3, because pass rate and formation
failure are easier to read in the table.

### Fig. 10. Ablation and robustness summary.

Suggested caption:

**Fig. 10. Ablation and robustness analysis.** Ablation results isolate the
effects of short-term prediction, dynamic SVT assignment, fixed margin and
safety projection. Sensitivity plots summarize the effect of prediction
horizon, observation delay, current intensity and relative speed margin on
enclosing performance.

Claim supported: module-level causality and tested robustness boundaries.

Risk: keep adaptive-margin wording conservative; the fixed-margin ablation
does not clearly underperform in the current 20-seed results.

## Supplementary Figures and Animations

### Fig. S1. Full environment view.

Suggested caption:

**Fig. S1. Complete environment visualization.** The full environment version
retains additional seabed and suspended obstacle elements that were simplified
in the main trajectory figure for readability.

### Supplementary Animation 1. Enclosing process in 2D/three-view layout.

Suggested caption:

**Supplementary Animation 1.** Time-resolved enclosing process showing target
motion, UUV trajectories and SVT formation.

### Supplementary Animation 2. Three-dimensional enclosing process.

Suggested caption:

**Supplementary Animation 2.** Three-dimensional view of the UUV group forming
and maintaining the SVT structure around the moving target.

## Recommended Main-Text Figure Priority

If the main text must be shortened, keep these first:

1. Fig. 2, because it defines the SVT mechanism.
2. Fig. 3, because it gives the visual combined-stress result.
3. Fig. 5, because it supports formation-performance claims.
4. Fig. 6, because it supports safety claims.
5. Fig. 7, because it supports mechanism diagnostics.
6. Fig. 9, because it gives statistical comparison over 20 seeds.

Move Fig. 1, Fig. 4, Fig. 8 and Fig. 10 to supplementary material if the final
paper has a strict figure limit.
