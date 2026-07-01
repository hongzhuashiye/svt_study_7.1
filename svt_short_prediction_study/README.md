# SVT Short-Prediction Multi-UUV Enclosing Study

This project contains the simulation code for the proposed small-paper topic:

> Short-Term Prediction and Spherical Virtual Tube Based 3D Moving Target
> Enclosing Control for Multi-UUV Systems

The implementation is scoped as a constrained-kinematic simulation study, not a
full 6-DOF hydrodynamic or real-water validation.

## Current Scope

- 3-D UUV constrained kinematics with speed, acceleration, yaw-rate,
  turning-radius, pitch-rate, pitch-angle and vertical-speed limits.
- Sliding-window least-squares short-term target prediction from delayed target
  observations, with a lightweight uncertainty radius derived from delay,
  fitting residual and target maneuver intensity.
- Spherical Virtual Tube (SVT) enclosing control and 3-D quality metrics,
  including Hungarian assignment of UUVs to 3-D spherical slots with switching
  cost.
- Pairwise UUV safety-distance projection, with earlier correction when the
  prediction uncertainty increases.
- Static seabed terrain obstacles, suspended spherical obstacles and
  spatially/depth-varying ocean current.
- Main baselines, ablations and sensitivity sweeps for publication figures.

## Project Layout

```text
svt_short_prediction_study/
  run_experiments.py          # experiment runner and plotting code
  src/svt_study/
    simulation.py             # simulation model, controllers and metrics
  manuscript_assets/          # manuscript tables, drafts, captions and audits
  manuscript_latex/           # Elsevier-style LaTeX manuscript package
  results/current/            # latest kept figures and animations
  results/oe_full_20_adaptive/ # current formal 20-seed evidence directory
  README.md
```

## Commands

Run a quick smoke test into a temporary output directory:

```powershell
python .\run_experiments.py --quick --out .\results\smoke_test
```

Run a 5-seed pilot over the full scenario set:

```powershell
python .\run_experiments.py --pilot --out .\results\pilot
```

Run the full publication-oriented suite with the default 20 seeds:

```powershell
python .\run_experiments.py
```

The default output directory is:

```text
results/current/
```

To save full per-step trajectories and time-series CSV files for every run:

```powershell
python .\run_experiments.py --save-raw
```

Raw outputs can become large, so use `--save-raw` only when the full time-series
data are needed.

## Default Physical Parameters

- UUV count: `6`
- simulation duration: `120 s`
- target speed: `0.75 m/s`
- maximum UUV water-relative speed: `1.125 m/s`
- target:UUV speed ratio: `1:1.5`
- enclosing radius: `22 m`
- base SVT tube width: `5 m`
- prediction horizon: `1.0 s`
- observation delay: `1.0 s`
- bounded time-varying delay range in delay/combined scenarios: `0.6-1.4 s`
- safety distance: `6 m`
- slot switching cost: `5 m`
- maximum prediction uncertainty radius: `3 m`
- maximum command acceleration: `0.36 m/s^2`
- maximum yaw rate: `0.18 rad/s`
- minimum turning radius: `7.5 m`
- maximum pitch rate: `0.13 rad/s`
- maximum pitch angle: `20 deg`
- maximum vertical speed: `0.30 m/s`

## Main Methods

| Method | Purpose |
|---|---|
| `apf_dvpf_delayed` | potential-field-style baseline using delayed observations |
| `fixed_virtual_points` | prediction with fixed layered virtual points |
| `heuristic_svt` | prediction + SVT with angle-sorted heuristic slots |
| `no_prediction_svt` | SVT enclosing around delayed target estimate |
| `proposed` | short-term prediction + Hungarian SVT slots + adaptive margins |

## Ablations

| Method | Purpose |
|---|---|
| `no_prediction_svt` | removes short-term prediction |
| `heuristic_svt` | removes Hungarian slot allocation |
| `proposed_fixed_margin` | keeps prediction but fixes SVT tube width and safety distance |
| `proposed_no_safety` | safety-constraint ablation |

All methods use the same delayed target-information condition. In particular,
the APF/DVPF baseline no longer receives the privileged true target position.

## Scenarios

| Scenario | Purpose |
|---|---|
| `basic` | basic 3-D enclosing |
| `maneuver` | bounded maneuvering target |
| `current` | spatially/depth-varying current |
| `obstacle_terrain` | seabed terrain and suspended spherical obstacles |
| `delay` | fixed and bounded time-varying target-observation delay |
| `combined_stress` | maneuvering target, current, obstacles, delay and physical constraints |

## Current Algorithm Additions

The current implementation adds three lightweight modules without changing the
paper's main scope:

- **Dynamic SVT slot assignment**: six 3-D spherical slots are generated on the
  SVT shell. UUVs are assigned to slots with a Hungarian minimum-cost
  assignment and a small switching penalty, then the nominal SVT controller uses
  the assigned slot as a weak phase and vertical-layer guide.
- **Prediction uncertainty margin**: the sliding-window predictor estimates a
  scalar uncertainty from observation delay, least-squares residual and local
  maneuver intensity. This uncertainty enlarges the effective tube width and
  activates safety correction earlier.
- **Unified baseline information**: baseline methods and the proposed method
  are evaluated with the same delayed/predicted target center convention.

## Publication Outputs

The publication-oriented runner writes summary tables, raw per-run summaries,
figures and a Markdown report under `results/current/`.

- `all_run_summaries.csv`
- `main_comparison_summary.csv`
- `ablation_summary.csv`
- `sensitivity_summary.csv`
- `report.md`

The main figure set is exported as PNG and PDF:

- `figures/fig1_algorithm_framework`
- `figures/fig2_clean_adaptive_svt_structure`
- `figures/fig3_combined_trajectory_views`
- `figures/fig4_enclosing_process_snapshots`
- `figures/fig5_formation_error_curves`
- `figures/fig6_safety_curves`
- `figures/fig7_mechanism_curves`
- `figures/fig8_physical_constraint_curves`
- `figures/fig9_main_comparison_boxplots`
- `figures/fig10_ablation_robustness`
- `figures/enclosing_process.gif`
- `figures/enclosing_process_3d.gif`

GIF files are supplementary animations; the static PNG/PDF figures are the
primary manuscript evidence.

## Manuscript Assets

The current manuscript-support files are under `manuscript_assets/`.

- `tables_and_results.md`: Tables 1-4 and the numerical result reading.
- `latex_tables.tex`: LaTeX versions of the main manuscript tables.
- `methods_section_draft.md`: Methods prose matched to the implementation.
- `method_formulas.tex`: LaTeX formulas for the constrained-kinematic model,
  short-term prediction, SVT and safety projection.
- `results_section_draft.md`: Simulation-experiment and result narrative.
- `front_matter_discussion_draft.md`: title options, abstract, introduction,
  discussion, conclusion and claim-evidence map.
- `related_work_draft.md`: Related Work structure with Zotero citation-key
  placeholders from the local OE paper readings.
- `reference_verification.md`: Crossref DOI metadata check for the six core
  Ocean Engineering references used in the current draft.
- `manuscript_full_draft.md`: assembled first-pass manuscript draft that links
  the current prose, result claims, tables and figures.
- `references_oe_core.bib`: BibTeX entries for the six directly read Ocean
  Engineering papers used in the current Related Work and Introduction.
- `figure_captions_and_claims.md`: figure captions and figure-claim map.
- `paper_readiness_audit.md`: current evidence audit and remaining submission
  risks.

## LaTeX Manuscript Package

`manuscript_latex/` contains a first Elsevier/Ocean Engineering oriented
manuscript package:

- `main.tex`: full manuscript draft using `elsarticle`.
- `tables.tex`: manuscript tables for parameters, scenarios, main comparison
  and ablation.
- `references.bib`: verified core Ocean Engineering references.
- `latex_static_audit.md`: source-level checks for citation keys, figure paths,
  input files and claim-boundary risks.

The LaTeX package references figures directly from
`results/oe_full_20_adaptive/figures/`. Compile from inside
`manuscript_latex/` after installing a LaTeX distribution with
`elsarticle.cls`.
