# Paper Readiness Audit

Audit date: 2026-07-01

This file checks the current project state against the latest user-side
requirements and external suggestions in `open.txt` and `ds.txt`.

## 1. Do Not Add New Algorithm Modules

Status: **satisfied for the current step**

Evidence:

- The current method remains short-term prediction + SVT + Hungarian slot
  assignment + uncertainty margin + lightweight safety projection.
- No new CBF-QP, MPC, UKF/IMM, intelligent evasion, random packet loss,
  communication interruption, acoustic communication model or 6-DOF module was
  added in this step.

Action:

- Continue writing and auditing. Do not expand the algorithm unless a specific
  reviewer demand appears later.

## 2. Full Result Files

Status: **satisfied**

Evidence:

- `results/oe_full_20_adaptive/all_run_summaries.csv`
- `results/oe_full_20_adaptive/main_comparison_summary.csv`
- `results/oe_full_20_adaptive/ablation_summary.csv`
- `results/oe_full_20_adaptive/sensitivity_summary.csv`
- `results/oe_full_20_adaptive/prediction_horizon_sensitivity.csv`
- `results/oe_full_20_adaptive/report.md`

The formal result directory contains 20-seed summaries and publication figures.

Action:

- Keep this directory as the current evidence source unless a new formal run is
  intentionally launched.

## 3. Table Deliverables

Status: **satisfied**

Evidence:

- `manuscript_assets/tables_and_results.md` contains Table 1 to Table 4.
- `manuscript_assets/latex_tables.tex` contains LaTeX table material.

Current tables:

1. Simulation parameters.
2. Scenario settings.
3. Main comparison under `combined_stress`.
4. Ablation study under `combined_stress`.

Action:

- Before submission, convert table captions to the final journal format and
  replace any corrupted `mean +/- std` symbols if needed.

## 4. Figure Deliverables

Status: **satisfied for the current manuscript draft**

Evidence:

- `fig1_algorithm_framework.png/.pdf`
- `fig2_clean_adaptive_svt_structure.png/.pdf`
- `fig3_combined_trajectory_views.png/.pdf`
- `fig4_enclosing_process_snapshots.png/.pdf`
- `fig5_formation_error_curves.png/.pdf`
- `fig6_safety_curves.png/.pdf`
- `fig7_mechanism_curves.png/.pdf`
- `fig8_physical_constraint_curves.png/.pdf`
- `fig9_main_comparison_boxplots.png/.pdf`
- `fig10_ablation_robustness.png/.pdf`
- `figS_full_environment_views.png/.pdf`
- `enclosing_process.gif`
- `enclosing_process_3d.gif`

Action:

- Final submission still needs a last PDF-layout check, but the current PNG
  figures have been visually re-opened after the latest edits.
- Keep the simplified obstacle version in the main text and the full
  environment version as supplementary material.

Latest figure QA notes:

- Fig. 5 now includes dashed success-threshold reference lines for radius
  error, maximum angular gap, vertical error and zero tube violations.
- Fig. 7 now shows dynamic SVT slot-allocation evidence directly through
  proposed-vs-heuristic mean slot distance and slot cost, followed by the
  adaptive margin curves.
- Fig. 9 now marks APF/DVPF as having no successful formation-time sample in
  the combined stress scenario.

## 5. Main Comparison Evidence

Status: **satisfied**

Combined stress, 20 seeds:

| Method | Pass rate | Formation time | Radius error | Max gap |
|---|---:|---:|---:|---:|
| `apf_dvpf_delayed` | 0% | N/A | 21.16 m | 305.50 deg |
| `fixed_virtual_points` | 25% | 71.31 s | 8.56 m | 132.51 deg |
| `heuristic_svt` | 40% | 48.95 s | 7.17 m | 110.41 deg |
| `no_prediction_svt` | 70% | 62.65 s | 5.52 m | 110.74 deg |
| `proposed` | 100% | 45.24 s | 1.84 m | 90.17 deg |

Action:

- Use these numbers for the Abstract and Results.
- Do not interpret APF's lower control energy as better efficiency, because it
  fails the enclosing task.

## 6. Ablation Evidence

Status: **partly strong, partly conservative**

Strongly supported:

- Prediction: `proposed` outperforms `no_prediction_svt`.
- Dynamic slot assignment: `proposed` outperforms `heuristic_svt`.
- Safety projection: `proposed_no_safety` has lower minimum UUV distance and
  nonzero collision steps.

Conservative:

- Adaptive margin: `proposed_fixed_margin` remains competitive, so adaptive
  margin should not be written as the dominant performance source.

Action:

- In the paper, frame adaptive margin as uncertainty-aware safety/tube response.
- Do not claim it is the main reason for the reported success-rate gain.

## 7. Physical Constraint Evidence

Status: **satisfied within constrained-kinematic scope**

Evidence:

- Formal result summaries report zero speed violations for the proposed method.
- Acceleration, yaw rate, pitch rate, pitch angle, vertical speed and minimum
  turning radius are logged and bounded by configured limits.
- README states the study is constrained-kinematic, not full 6-DOF.

Action:

- Keep the wording "constrained-kinematic feasibility".
- Do not write "hydrodynamically validated" or "field validated".

## 8. Parameter Consistency

Status: **requires manuscript attention**

Evidence:

- Earlier brainstorming used `T_p = 3 s`.
- The current formal code/results use `prediction_horizon = 1.0 s`.
- Sensitivity results show `T_p = 1.0 s` gives the strongest or near-strongest
  performance in the tested maneuver setting.

Action:

- The manuscript must report `T_p = 1.0 s` as the default for the current
  formal results.
- Do not leave any old statement saying the default prediction horizon is 3 s.

## 9. Manuscript Text Assets

Status: **substantially complete for a first draft**

Evidence:

- `manuscript_assets/methods_section_draft.md`
- `manuscript_assets/method_formulas.tex`
- `manuscript_assets/results_section_draft.md`
- `manuscript_assets/front_matter_discussion_draft.md`
- `manuscript_assets/figure_captions_and_claims.md`
- `manuscript_assets/reference_verification.md`

Action:

- Next writing step should be broadening the Related Work reference list, not
  new method development.

## 10. Remaining Before OE Submission

Not yet complete:

1. Broader Related Work references beyond the six verified core OE papers.
2. Final PDF-layout QA after LaTeX compilation.
3. Author information, funding, acknowledgements and journal-specific
   declarations.
4. Optional raw time-series archive for the exact representative runs used in
   Figures 3 to 8.

## 11. Automated Consistency Check

Status: **passed on 2026-07-01**

Checks performed:

- Citation keys used in `manuscript_full_draft.md` all exist in
  `references_oe_core.bib`.
- No `卤` encoding artifacts remain in `manuscript_assets/*.md` or
  `manuscript_assets/*.tex`.
- No formal-manuscript file checked in this audit retains the old default
  prediction-horizon wording `T_p = 3 s`.
- Main figures `fig1` to `fig10` all exist in both PNG and PDF form under
  `results/oe_full_20_adaptive/figures`.

## 12. LaTeX Manuscript Package

Status: **source package assembled, PDF compilation pending**

Evidence:

- `manuscript_latex/main.tex`
- `manuscript_latex/tables.tex`
- `manuscript_latex/references.bib`
- `manuscript_latex/README.md`
- `manuscript_latex/latex_static_audit.md`

Static checks passed:

- Citation keys in `main.tex` all exist in `references.bib`.
- `\input{tables}` resolves to `tables.tex`.
- All `\includegraphics{...}` targets exist in
  `results/oe_full_20_adaptive/figures`.
- No old `T_p = 3` default, unsupported field-validation claim, or
  hydrodynamic-validation claim was found in the LaTeX source.

Limitation:

- `pdflatex`, `latexmk` and `kpsewhich` are not available in the current shell,
  so a rendered PDF has not yet been produced on this machine.

Current verdict:

The simulation evidence is now strong enough to support a first OE-style
manuscript draft, and a LaTeX source package now exists. The next highest-value
work is broadening and formatting the bibliography, installing/using a LaTeX
environment for PDF QA, and filling author-side metadata. Do not add algorithm
modules unless a reviewer or supervisor specifically requests it.
