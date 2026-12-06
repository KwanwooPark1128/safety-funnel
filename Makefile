# Fast Vehicle Trajectory Planning with Dynamics-Aware Safety Funnels
#
# Reproducibility: a clean checkout plus one command must give the same result
# on another machine. `make reproduce` is that one command.
#
# Run from WSL / Linux. The venv lives outside the repo on purpose: this tree is
# on the Windows filesystem (/mnt/c/...), and a venv there pays the 9p penalty on
# every import.

VENV ?= $(HOME)/.venvs/safety-funnel
PY   := $(VENV)/bin/python
PIP  := $(VENV)/bin/pip

# This tree is on the Windows filesystem, so bytecode caches written by WSL show
# up in the editor. Nothing here imports often enough for the cache to matter.
export PYTHONDONTWRITEBYTECODE := 1

# One planner, one core. OpenBLAS (inside NumPy, SciPy and CasADi) otherwise
# starts a thread per core on every larger factorisation: an arm-D plan took
# 2.52 s on 13.5 cores against 0.71 s on one, and threaded sums need not repeat
# bit for bit, while arm D's delay is its iteration count. The tools also set it.
export OPENBLAS_NUM_THREADS := 1
export OMP_NUM_THREADS := 1

.DEFAULT_GOAL := help
.PHONY: help venv test test-v gate lint clean reproduce probe sweep tracking latency exid \
        horizon margin prediction batch scenes scene-check

help:
	@echo "make venv      - create the virtualenv with the pinned dependencies (requirements.lock)"
	@echo "make test      - run the unit test suite"
	@echo "make gate      - the week 1-2 lecture gate, plus every test since"
	@echo "make probe     - envelope diagnostic: which check rejects, and where"
	@echo "make sweep     - the same, over every state of the scenario"
	@echo "make tracking  - how far the car ends up from the plan, per noise level"
	@echo "make horizon   - what a 4-8 s planning horizon costs and changes"
	@echo "make margin    - margin budget: own tracking + prediction of other cars"
	@echo "make batch ARGS=\"--name N --seeds 0-249\" - closed-loop runs -> results/runs/N/"
	@echo "make latency   - re-measure seconds per planner work unit (idle machine; ARGS=\"--arm D\" for arm D)"
	@echo "make exid EXID_ROOT=/path/to/exiD - regenerate config/ from the dataset"
	@echo "make prediction EXID_ROOT=... - prediction error of mainline cars, held out"
	@echo "make scenes EXID_ROOT=... - what merging cars meet + real drivers' RSS -> config/exid_scenes.yaml"
	@echo "make scene-check - drawn scenes against held-out exiD -> results/scene_validation.md"
	@echo "make reproduce - rerun the held-out batches, then every table and GIF (about 7 h on 30 jobs)"
	@echo "make reproduce ARGS=--quick - the same tables and GIFs from the archived runs (minutes)"
	@echo "make clean     - remove caches and generated results"

$(VENV)/bin/python:
	python3 -m venv $(VENV)
	$(PIP) install -q --upgrade pip

# Exactly the pinned versions, as the Dockerfile installs them. Unpinned, two
# machines got NumPy 2.5.3 and 2.5.4 for the same commit; for arm D a different
# CasADi / IPOPT would change iteration counts, and with them the delay applied.
# An existing venv is brought back to the lock whenever the lock changes.
$(VENV)/.lock-installed: requirements.lock | $(VENV)/bin/python
	$(PIP) install -q -r requirements.lock
	touch $@

venv: $(VENV)/.lock-installed
	@$(PY) -c "import casadi, numpy, scipy, osqp; \
print('casadi', casadi.__version__, '| numpy', numpy.__version__, \
'| scipy', scipy.__version__, '| osqp', osqp.__version__)"

test: venv
	$(PY) -m pytest tests -q

test-v: venv
	$(PY) -m pytest tests -v

# The week 1-2 gate, named explicitly so it can be quoted in the report. Note it
# runs the WHOLE suite, not only the four lecture files: those four are the gate
# proper (39 of the tests) and the rest are the week-3 planner and road tests,
# which have to keep passing for the gate number to be worth quoting.
gate: venv
	@echo "== week 1-2 gate (integrator order / SE(2) drift / A(V) / Jacobian) + since =="
	$(PY) -m pytest tests -v --tb=short -rs

# Envelope diagnostic. ARGS lets you move the drop or straighten the road:
#   make probe ARGS="--drop 330"
probe: venv
	$(PY) tools/envelope_probe.py $(ARGS)

sweep: venv
	$(PY) tools/envelope_probe.py --sweep $(ARGS)

tracking: venv
	$(PY) tools/tracking_error_probe.py $(ARGS)

latency: venv
	$(PY) tools/latency_calibrate.py $(ARGS)

horizon: venv
	$(PY) tools/horizon_sweep.py

margin: venv
	$(PY) tools/margin_budget.py

# Closed-loop episodes on scenes drawn from exiD (src/sim/scene.py, src/sim/batch.py).
#   make batch ARGS="--name design-abc --seeds 0-249"
batch: venv
	$(PY) tools/run_batch.py $(ARGS)

# Not part of `reproduce`: the dataset cannot be redistributed, so the results
# it produced are committed in config/ and the run needs the data locally.
exid: venv
	@test -n "$(EXID_ROOT)" || (echo "set EXID_ROOT to the unpacked exiD release"; exit 1)
	$(PY) tools/exid_extract.py --root "$(EXID_ROOT)"

prediction: venv
	@test -n "$(EXID_ROOT)" || (echo "set EXID_ROOT to the unpacked exiD release"; exit 1)
	$(PY) tools/exid_prediction.py --root "$(EXID_ROOT)"

scenes: venv
	@test -n "$(EXID_ROOT)" || (echo "set EXID_ROOT to the unpacked exiD release"; exit 1)
	$(PY) tools/exid_scene_stats.py --root "$(EXID_ROOT)"

# Needs no data: compares drawn scenes with the held-out summary in config/.
scene-check: venv
	$(PY) tools/scene_validation.py

lint: venv
	@$(PY) -m compileall -q src tests && echo "compile ok"

# Every table and GIF of the report from a clean checkout (tools/reproduce.py):
# the held-out batches again (hours), then the reports, compared with the
# archived ones, and the GIFs. ARGS="--quick" recomputes from the archived runs.
reproduce: venv
	$(PY) tools/reproduce.py $(ARGS)

clean:
	rm -rf .pytest_cache
	find . -name __pycache__ -type d -prune -exec rm -rf {} +
	@echo "results/ left alone; remove by hand if you mean it"
