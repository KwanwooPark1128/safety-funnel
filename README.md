# Safety Funnels at the Merge

Term project, *Introduction to Autonomy Behaviors* (SNU, Fall 2026, Prof. Eunhyek Joa).
Team GapGuard: Kwanwoo Park, Seongmin Son, Zihe Wang.

**In one line.** A cheap point-mass planner, given a margin *measured* from how
far its plans and its predictions of other cars actually miss: does it merge
as safely as an expensive kinematic-bicycle planner, at a fraction of the
compute, and where does that trade stop paying?

## Read

| File | What it is |
|---|---|
| [DESIGN.md](DESIGN.md) | The design document (v7.0): question, method, evaluation, pass criteria, results so far, remaining work |
| [docs/overview-ko.md](docs/overview-ko.md) | 처음 보는 사람을 위한 한국어 안내 |
| [AGENTS.md](AGENTS.md) | Rules for AI coding agents and contributors |
| [config/constants.md](config/constants.md) | Where every number comes from |

## Run

The runtime is WSL Ubuntu with Python 3.12. The virtualenv lives outside the
tree (`~/.venvs/safety-funnel`), because a venv on `/mnt/c` pays the 9p penalty
on every import.

```bash
make venv     # once: casadi, numpy, scipy, osqp, pytest, pyyaml
make test     # the whole suite; must pass before every PR
make help     # every command
```

| Command | Produces |
|---|---|
| `make gate` | the four lecture study tasks as tests (integrator order, SE(2) drift, eigenvalues, Jacobians), plus everything since |
| `make tracking` | how far the car ends up from its plan → `results/tracking_error_probe.md` |
| `make margin` | the arms' margins → `config/margins.yaml`, `results/margin_budget.md` |
| `make horizon` | what a 4–8 s horizon costs → `results/horizon_sweep.md` |
| `make sweep` | which envelope check rejects, over every scenario state |
| `make batch ARGS="--name N --seeds 0-249"` | closed-loop episodes on exiD-drawn scenes → `results/runs/N/` (DESIGN.md section 9.8) |
| `make latency` | re-measure the planner's delay model (idle machine) |
| `make exid EXID_ROOT=...` | regenerate the exiD summaries in `config/` |
| `make prediction EXID_ROOT=...` | prediction error of mainline cars |

## Reproduce the report

One command on a clean checkout, from WSL/Linux:

```bash
make reproduce                  # held-out batches again, then every table and GIF (~7 h on 30 jobs)
make reproduce ARGS=--quick     # the same tables and GIFs from the archived runs (minutes)
```

Or with the pinned container, which runs the same command:
`docker build -t safety-funnel . && docker run --rm -v "$PWD/results:/repo/results" safety-funnel`.

`tools/reproduce.py` reruns the 14 held-out batches (seeds 1000–1299, both
traffic modes) into `results/runs/reproduce-*`, checks every terminal outcome
against the archived `results/runs/heldout-*`, regenerates the S1–S8 report and
conclusion tables (`tools/pass_criteria.py`) and the fault diagnoses
(`tools/fault_diagnosis.py`), compares each with the file the report cites, and
renders the closed-loop GIFs (`tools/render_gif.py --cases` → `results/gifs/`).
The verdict of every step is written to `results/reproduce/check.md`; the exit
status is 0 only if everything matched.

| What | Where |
|---|---|
| scenario list and seed splits | `scenarios/manifest.yaml` (design 0–249, held-out 1000–1299, margin hold-out 7000–7059) |
| frozen method | tag `frozen-v1` → commit `a5957dd`, `config/frozen_v1.yaml` |
| pinned environment | `requirements.lock` (Python 3.12), `Dockerfile` |
| archived runs, one row per episode | `results/runs/*/episodes.jsonl` with `run.json` (commit, command, seeds, config hashes) |
| GIFs | `results/gifs/` and its README (rule that picked each design scene) |

**exiD data stays out of the repository.** The exiD licence forbids
redistribution; request the dataset from its publisher at
<https://www.exid-dataset.com>. Everything above runs without it, because the
summary statistics drawn from it are committed in `config/`. With the data
unpacked, `make exid EXID_ROOT=...` regenerates those summaries, and
`EXID_ROOT=... make reproduce` also reruns S5's recording-level check
(`tools/margin_exceedance.py`). `tools/exid_extract.py` reads the dataset from
wherever it was unpacked and writes only summary statistics.

## Layout

```
DESIGN.md        the design document
docs/            overview-ko.md (Korean guide); drafts/, proposals/, sources/ for contributions
config/          constants.md (provenance) and the generated exiD/margin/prediction files
scenarios/       manifest.yaml: road, traffic modes, seed splits
src/model/       point mass, kinematic and dynamic bicycle (one CasADi graph each)
src/road/        the lane-drop carriageway
src/planner/     candidates, envelope, cost, grid search + fallback, traffic check
src/tracker/     Stanley + PI
src/sim/         plant (200 Hz), sensor noise, latency, closed loop, contact; scene generator, batch episodes
src/traffic/     IDM fitted to exiD, yielding, driver population
src/funnel/      tracking-error measurement and the arms' margins
src/eval/        the RSS judge: raw RSS and the human-calibrated traffic fault
tools/           measurement tools behind every number in results/ and config/;
                 reproduce.py (make reproduce), render_gif.py (closed-loop GIFs)
results/         generated measurement reports; runs/ (one row per episode), gifs/
tests/           the lecture gate and every module
```
