# LaTeX Static Audit

Audit date: 2026-07-01

## Files Checked

- `main.tex`
- `tables.tex`
- `references.bib`
- `README.md`

## Results

| Check | Result |
|---|---|
| Citation keys in `main.tex` exist in `references.bib` | PASS |
| `\input{tables}` target exists | PASS |
| All `\includegraphics{...}` targets exist as PNG/PDF in `../results/oe_full_20_adaptive/figures/` | PASS |
| No old formal prediction-horizon wording such as `T_p = 3` | PASS |
| No unsupported strong claims such as field validation or hydrodynamic validation | PASS |
| No non-ASCII characters in the LaTeX package files | PASS |

## Compiler Status

`pdflatex`, `latexmk` and `kpsewhich` were not found in the current shell
environment. The package has therefore been checked statically but not rendered
to PDF on this machine.

## Notes

- `main.tex` uses the Elsevier `elsarticle` document class for Ocean
  Engineering style preparation.
- The figure paths are relative to the `manuscript_latex` directory. Compile
  from this directory.
- The manuscript explicitly states that the simulation uses a Cartesian
  navigation frame with `z` increasing upward, matching the generated figures
  where underwater positions have negative `z` values.
