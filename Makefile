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

.DEFAULT_GOAL := help
.PHONY: help venv test test-v gate lint clean reproduce probe

help:
	@echo "make venv      - create the virtualenv and install dependencies"
	@echo "make test      - run the unit test suite"
	@echo "make gate      - the week 1-2 lecture gate, plus every test since"
	@echo "make probe     - envelope diagnostic: which check rejects, and where"
	@echo "make reproduce - full held-out batch (not implemented until week 8)"
	@echo "make clean     - remove caches and generated results"

$(VENV)/bin/python:
	python3 -m venv $(VENV)
	$(PIP) install -q --upgrade pip
	$(PIP) install -q casadi numpy scipy osqp pytest pyyaml

venv: $(VENV)/bin/python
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

lint: venv
	@$(PY) -m compileall -q src tests && echo "compile ok"

reproduce:
	@echo "not implemented yet -- week 8 gate (design doc v6.0)"
	@exit 1

clean:
	rm -rf .pytest_cache
	find . -name __pycache__ -type d -prune -exec rm -rf {} +
	@echo "results/ left alone; remove by hand if you mean it"
