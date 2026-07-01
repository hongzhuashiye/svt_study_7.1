# LaTeX Manuscript Package

This folder contains a first Ocean Engineering oriented LaTeX manuscript
package assembled from the current simulation results and manuscript assets.

## Files

- `main.tex`: main manuscript using the Elsevier `elsarticle` class.
- `tables.tex`: simulation-parameter, scenario, main-comparison and ablation
  tables.
- `references.bib`: six verified Ocean Engineering core references.

Figures are not duplicated. `main.tex` reads them from:

```text
../results/oe_full_20_adaptive/figures/
```

## Compile Command

After installing a LaTeX distribution with `elsarticle.cls`, run:

```powershell
pdflatex main.tex
bibtex main
pdflatex main.tex
pdflatex main.tex
```

or, if `latexmk` is available:

```powershell
latexmk -pdf main.tex
```

## Author-Side Placeholders

Before supervisor review or submission, replace:

- `Author One`
- `Author Two`
- `School or laboratory, University, City, Country`

## Scope Notes

- The manuscript is explicitly framed as a constrained-kinematic simulation
  study.
- It does not claim full 6-DOF hydrodynamic validation, field validation, MPC
  or CBF-QP.
- The current formal default prediction horizon is `1.0 s`.
- The current nominal speed ratio is `target:UUV = 1:1.5`.
- The navigation frame in the simulation uses `z` increasing upward, so
  underwater positions have negative `z` values. This is stated in
  `main.tex` to match the generated figures.

## Remaining Before Submission

- Broaden the bibliography beyond the six directly read Ocean Engineering
  papers.
- Convert author information, funding, acknowledgements and data availability
  to the final journal/supervisor-required format.
- Compile and visually check the generated PDF after LaTeX is installed.
