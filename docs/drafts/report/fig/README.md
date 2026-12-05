The four pages of `figures.pdf` are drawn from `figures.tex`: road, closed loop,
margins, and the held-out trade-off separated by traffic mode. Page 4 reads
`tradeoff-by-mode.tex`, whose coordinates and intervals come from the conclusion-
figure table in `results/2026-12-03-pass-criteria.md`. No episodes or statistics
are recomputed to draw it. The report includes selected pages of this PDF
so the main Overleaf build does not redraw the TikZ plots. `resources/` holds
the SNU logo.

From `docs/drafts/report/`, build the figures without replacing `main.tex`:

```sh
pdflatex -interaction=nonstopmode -halt-on-error -output-directory=fig fig/figures.tex
pdflatex -interaction=nonstopmode -halt-on-error -output-directory=fig fig/figures.tex
pdflatex -interaction=nonstopmode -halt-on-error main.tex
pdflatex -interaction=nonstopmode -halt-on-error main.tex
```

For Overleaf, compile `fig/figures.tex` as the main document first, download its
PDF, and upload it as `fig/figures.pdf`. Then select `main.tex` and recompile.
