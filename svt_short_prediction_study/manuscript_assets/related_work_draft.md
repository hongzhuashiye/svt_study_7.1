# Related Work Draft

Local source basis:

- `oe_deep_reading/00_oe_synthesis.md`
- `oe_deep_reading/2018_cao_search_tracking/paper.md`
- `oe_deep_reading/2021_meng_harbour_interception/paper.md`
- `oe_deep_reading/2023_sun_pursuit_evasion_obstacles/paper.md`
- `oe_deep_reading/2024_zhao_dvpf_hunting/paper.md`
- `oe_deep_reading/2024_zhao_predictive_hunting/paper.md`
- `oe_deep_reading/2026_shi_3d_enclosing_currents/paper.md`

Citation keys from the local reader artifacts:

- `cao_multi-auv_2018`
- `meng_harbour_2021`
- `sun_cooperative_2023`
- `zhao_dynamic_2024`
- `zhao_distributed_2024`
- `shi_distributed_2026`

Verify these keys and reference formats in Zotero before submission.

## Related Work

Multi-AUV search, tracking and interception have been widely studied
because a single AUV is limited by energy, sensing range and
communication capability. Cao et al. combined Glasius bio-inspired
neural-network search with bio-inspired cascaded tracking control for
multi-AUV target search and tracking in unknown underwater
environments [@cao_multi-auv_2018]. Meng et al. further studied
harbour protection and proposed a prediction planning interception
(PPI) method in which sonar-based target motion is used to predict an
intercept point before APF path planning is performed
[@meng_harbour_2021]. These works support the value of prediction and
multi-AUV cooperation for underwater target tasks. However, the PPI
setting is mainly two-dimensional, and Meng et al. explicitly identify
three-dimensional intercept-point prediction as a future difficulty.
The present work therefore focuses on 3D enclosing rather than 2D
intercept-point planning.

Potential-field and pursuit-evasion methods provide lightweight
mechanisms for underwater cooperative hunting and obstacle avoidance.
Sun et al. studied pursuit-evasion with static irregular and dynamic
obstacles, combining self-organizing encirclement, least-squares
target prediction, APF-based obstacle avoidance and dynamic-obstacle
reasoning [@sun_cooperative_2023]. Zhao et al. proposed a dynamic
velocity potential field (DVPF) method for multi-AUV cooperative
hunting, introducing velocity information into attractive and repulsive
terms to reduce unnecessary detours and path oscillation
[@zhao_dynamic_2024]. These methods are computationally attractive and
relevant as baselines, but they remain more reactive than structural:
they do not directly define and evaluate a 3D enclosing shell with
explicit upper and lower spatial coverage. In this paper, APF/DVPF-like
control is therefore used as a delayed-information baseline rather than
as the main method.

Short-term prediction and constrained optimization have recently been
used to improve cooperative hunting under limited information. Zhao et
al. proposed distributed short-term predictive control (DSPC), where
each AUV solves a local multi-constraint optimization problem over a
prediction horizon using target attraction, AUV interaction,
collision-avoidance and control-effort terms [@zhao_distributed_2024].
This line of work shows that short-horizon prediction is more suitable
than long-term forecasting under limited underwater sensing and
communication. The present method adopts the same practical insight,
but keeps the first-paper method lighter: the target center is updated
by sliding-window least-squares prediction, and safety is enforced by a
velocity-projection layer rather than a full predictive optimization or
MPC formulation.

Three-dimensional target enclosing under ocean currents is the closest
line to the present paper. Shi et al. proposed a distributed controller
for unicycle-type AUVs to achieve spherical target encirclement in 3D
under ocean-current disturbances, using local relative information and
auxiliary variables [@shi_distributed_2026]. This work provides strong
motivation for spherical enclosing rather than planar rings, and it
shows that ocean currents must be considered in 3D AUV encirclement.
Its future-work discussion also points to unknown target trajectories,
vehicle dynamics, actuator constraints and experimental validation as
open directions. The present work addresses part of this gap from a
simulation-control perspective by combining short-term target
prediction, a spherical virtual tube with dynamic slot assignment, and
explicit constrained-kinematic and safety checks.

Overall, existing OE studies support prediction, cooperative hunting,
obstacle avoidance and spherical encirclement as relevant building
blocks. The gap addressed here is their combination in a moderate
complexity 3D moving-target enclosing controller: delayed target
observations are compensated by short-term prediction, the enclosing
geometry is represented by a two-layer SVT rather than fixed planar
points, and safety/physical feasibility are evaluated under current,
obstacles and motion constraints. The method is deliberately bounded as
a constrained-kinematic simulation study, leaving full hydrodynamic
modeling, communication dropouts and real-water validation for future
work.

## How To Use This Section

Recommended placement:

1. Use the first paragraph in the Introduction if the journal does not
   require a separate Related Work section.
2. Use all four topic paragraphs as Section 2 if the manuscript has a
   separate Related Work section.
3. Keep the final "overall" paragraph near the end of Related Work to
   make the gap and distinction explicit.

## Citation Verification Checklist

Before final submission:

1. Export BibTeX from Zotero for the six citation keys above.
2. Check DOI, author order, journal, volume, article number and year.
3. Add at least 10 to 15 additional references if Ocean Engineering
   requires broader coverage beyond the six directly read papers.
4. Keep the closest baselines visible: Meng 2021, Zhao 2024 DVPF,
   Zhao 2024 DSPC and Shi 2026.

