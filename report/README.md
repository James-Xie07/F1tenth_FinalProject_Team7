# Final report

[`Team7_Final_Report.pdf`](Team7_Final_Report.pdf): the final report (10 pages, US Letter). It covers:
- approach, architecture, algorithms and every equation;
- the setup, tests and results;
- challenges, limitations, future work, and how to reproduce the results.

## Files

| File | What it is |
|---|---|
| `report.src.html` | the source text: HTML with LaTeX math between `\( \)` and in `<eq id=…>` blocks |
| `report.css` | page layout (Letter, Nimbus Roman text, DejaVu Math TeX Gyre for math) |
| `references.json` | the bibliography, cited in the source as `<cite>key</cite>` |
| `build_report.py` | converts the source to HTML + MathML, prints it to PDF and adds page numbers |
| `tools/ff_print_pdf.py` | prints an HTML file to PDF with headless Firefox (WebDriver BiDi) |
| `figures/make_figures.py` | draws every figure as SVG (`figures/fig_*.svg`) from the results in `ball_dribble/results/` |
| `figures/*.jpg` | photos of the printed pushers and the camera mount |

## Rebuild

You need:
- Python 3 with `docutils` (for its LaTeX-to-MathML converter);
- Firefox (the snap package works);
- `gs` (Ghostscript) and `pdfinfo` (poppler-utils);
- the fonts Nimbus Roman (`fonts-urw-base35`) and DejaVu Math TeX Gyre (`fonts-dejavu-extra`).

```bash
# from the repository root
python3 report/figures/make_figures.py --traces DIR        # figures; omit --traces to keep the existing fig_traj.svg
python3 report/build_report.py                             # -> report/Team7_Final_Report.pdf (prints the page count)
python3 report/build_report.py --html                      # HTML only: report/build/report.html, view it in a browser
```

The source uses a few conventions that `build_report.py` resolves:
- `<cite>a,b</cite>` becomes a citation such as [1, 2];
- `<ref to="id"/>` becomes Fig. n, Table n, (n) or Sec. n, and `<refn to="id"/>` gives the bare number;
- `<h2>`/`<h3>` headings, figures, tables and `<eq id>` blocks are numbered automatically;
- `<bibliography/>` is replaced by the reference list.

The docutils math converter does not support `\rm`, `\iff`, `aligned`, `array` or `\eqref`. Use `\mathrm`,
`\Leftrightarrow` and top-level `\\` line breaks instead.

## Traces for Fig. 6

All figures except Fig. 6 come from files in the repository. Fig. 6 (`fig_traj.svg`) draws per-step traces, which are
not stored in the repo, so they have to be re-run (deterministic, about 3 minutes in total). Run from `ball_dribble/`, with `DIR`
an empty folder:

```bash
python3 -m ball_dribble.benchmark --scenarios levine2nd_level4_s0 levine2nd_level3_s0 --controller improved --jobs 2 --quiet --traces --out DIR/suite_imp
python3 -m ball_dribble.benchmark --scenarios levine2nd_level4_s0 levine2nd_level3_s0 --controller baseline --jobs 2 --quiet --traces --out DIR/suite_base
L="--scenarios levineclosed_lap5x2_s7 --perception lidar --lidar-det car --set max_speed=0.8 --set mpc_max_speed=0.8 --set chase_speed=0.9 --quiet --traces"
python3 -m ball_dribble.benchmark $L --controller lap --t-max 200 --out DIR/lap_full
python3 -m ball_dribble.benchmark $L --controller baseline --t-max 60 --out DIR/lap_base
```

The closed lap with the full method should finish in 80.15 s with no collision and no ball loss. Set `PREVIEW_PNG=DIR`
to also write PNG copies of the figures for a quick look.
