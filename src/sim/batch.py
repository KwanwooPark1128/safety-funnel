"""Batch episodes: one seed x one arm x one traffic mode, and the row it leaves.

An episode builds the seed's scene (sim/scene.py), gives the arm its margin
(funnel/margins.py), runs the closed loop and keeps one row: the episode's
settings, the scene, `LoopLog.summary()`, the RSS judgement of who made which
situation dangerous (eval/rss.py) and the planner's timing. Every table and
figure is computed from these rows; per-frame logs are not kept, so a metric
that needs frames is computed here.

Pairing. The scene and the sensor-noise stream both come from the seed, so the
arms and both modes of one seed meet the same world and the same noise. The
analysis pairs by seed (DESIGN.md section 9.7).

Which seeds may run is the manifest's business (scenarios/manifest.yaml):
design seeds always; held-out seeds only once config/frozen_v1.yaml says
frozen; the margin hold-out never, since it holds open-loop trajectories, not
closed-loop runs.

Wall-clock timings are taken under whatever else the machine is doing, and the
runner works in parallel. The loop never depends on them -- the delay it
applies is counted work (sim/latency.py) -- so they are indicative only.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from functools import lru_cache, partial
from pathlib import Path

import numpy as np
import yaml

from ..eval.rss import assess
from ..funnel.margins import ARMS, epsilons, margin
from ..road.road import MergeRoad
from ..traffic.fleet import MODES
from .latency import LatencyModel
from .loop import LoopConfig, arm_d_planner, run
from .scene import generate
from .sensor import NOISE_LEVELS

REPO = Path(__file__).resolve().parents[2]
LATENCY_MODES = ("work", "zero")


@lru_cache(maxsize=1)
def _splits() -> dict[str, tuple[int, int]]:
    with open(REPO / "scenarios" / "manifest.yaml") as fh:
        splits = yaml.safe_load(fh)["splits"]
    return {name: (int(s["seeds"][0]), int(s["seeds"][1])) for name, s in splits.items()}


def split_of(seed: int) -> str | None:
    for name, (lo, hi) in _splits().items():
        if lo <= seed <= hi:
            return name
    return None


def frozen() -> bool:
    with open(REPO / "config" / "frozen_v1.yaml") as fh:
        return bool(yaml.safe_load(fh)["frozen"])


def check_seeds(seeds) -> str:
    """The one split these seeds belong to, or ValueError if they may not run."""
    names = {split_of(int(s)) for s in seeds}
    if None in names:
        raise ValueError("some seeds are in no split of scenarios/manifest.yaml")
    if len(names) != 1:
        raise ValueError(f"one batch, one split; these seeds span {sorted(names)}")
    (name,) = names
    if name == "held_out" and not frozen():
        raise ValueError("held-out seeds run only after config/frozen_v1.yaml is frozen "
                         "and tagged (DESIGN.md section 9.3)")
    if name == "funnel_holdout":
        raise ValueError("the margin hold-out is open-loop trajectories, not closed-loop runs")
    return name


@dataclass(frozen=True)
class Episode:
    seed: int
    arm: str
    mode: str
    epsilon: float = 0.05
    latency: str = "work"
    noise: str = "large"   # the declared condition (DESIGN.md section 9.4)

    def __post_init__(self) -> None:
        if self.arm not in ARMS:
            raise ValueError(f"arm must be one of {ARMS}, got {self.arm!r}")
        if self.mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {self.mode!r}")
        if float(self.epsilon) not in epsilons():
            raise ValueError(f"epsilon {self.epsilon} is not one of the declared {epsilons()}")
        if self.latency not in LATENCY_MODES:
            raise ValueError(f"latency must be one of {LATENCY_MODES}, got {self.latency!r}")
        if self.noise not in NOISE_LEVELS:
            raise ValueError(f"noise must be one of {tuple(NOISE_LEVELS)}, got {self.noise!r}")


def run_episode(ep: Episode, road: MergeRoad | None = None) -> dict:
    """One closed-loop run and its row."""
    road = road or MergeRoad()
    scene = generate(ep.seed, road)
    cfg = LoopConfig(noise=NOISE_LEVELS[ep.noise], latency=LatencyModel(mode=ep.latency),
                     seed=ep.seed, margin=margin(ep.arm, ep.epsilon))
    if ep.arm == "D":
        # Its own planner, delay model and margin; everything else as A-C.
        cfg = replace(cfg, planner=partial(arm_d_planner, cfg),
                      latency=LatencyModel.arm_d(ep.latency))
    log = run(road, scene.start, cfg, traffic=scene.fleet(road, ep.mode))
    wall = 1e3 * np.array([pl["wall_s"] for pl in log.plans])
    work = np.array([pl["work_units"] for pl in log.plans])
    traffic_work = np.array([pl["traffic_work"] for pl in log.plans])
    rss = assess(log.frames, log.traffic, {c.id: (c.length, c.width) for c in scene.cars},
                 road, collision=log.collision)
    return {**asdict(ep), "scene": scene.as_row(), **log.summary(), "rss": rss,
            "planner": {"wall_ms_p50": round(float(np.percentile(wall, 50)), 3),
                        "wall_ms_p99": round(float(np.percentile(wall, 99)), 3),
                        "wall_ms_max": round(float(wall.max()), 3),
                        "work_units_p50": float(np.percentile(work, 50)),
                        "traffic_work_p50": float(np.percentile(traffic_work, 50)),
                        "rejected_traffic": int(sum(pl["rejected_traffic"] for pl in log.plans)),
                        "rejected_solver": int(sum(pl["rejected_solver"] for pl in log.plans)),
                        "build_s": round(float(sum(pl["build_wall_s"] for pl in log.plans)), 3)}}
