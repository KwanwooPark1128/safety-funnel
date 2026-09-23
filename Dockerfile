# Reproducibility container: a clean checkout plus one command must give the
# same result on another machine.
#
#   docker build -t safety-funnel .
#   docker run --rm -v "$PWD/results:/repo/results" safety-funnel
#
# Pinned base image and pinned dependencies -- an unpinned `pip install casadi`
# would make reproducibility a claim rather than a check. Deliberately no
# acados: its C toolchain is what breaks "clean checkout, one command".

FROM python:3.12-slim-bookworm

# Solver wheels are manylinux; no compiler needed. Keep the image thin so the
# build is fast enough that people actually run it.
RUN apt-get update \
 && apt-get install -y --no-install-recommends make \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /repo

# Dependency layer first so source edits do not re-resolve the environment.
COPY requirements.lock .
RUN pip install --no-cache-dir -r requirements.lock

COPY . .

# Single-threaded and deterministic: the solver-fairness protocol fixes the
# thread count, and the latency injection must be reproducible.
ENV OMP_NUM_THREADS=1 \
    OPENBLAS_NUM_THREADS=1 \
    MKL_NUM_THREADS=1 \
    PYTHONHASHSEED=0 \
    PYTHONDONTWRITEBYTECODE=1

CMD ["make", "reproduce"]
