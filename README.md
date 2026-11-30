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

**exiD data stays out of the repository.** The exiD licence forbids
redistribution. `tools/exid_extract.py` reads the dataset from wherever it was
unpacked and writes only summary statistics.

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
src/eval/        evaluation (to be built, DESIGN.md section 11)
tools/           measurement tools behind every number in results/ and config/
results/         generated measurement reports
tests/           the lecture gate and every module
```
