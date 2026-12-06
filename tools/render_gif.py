"""Closed-loop GIFs: one design scene, arms A-D stacked, on one clock.

Qualitative only (DESIGN.md section 9.6). Each panel replays one episode
through the batch runner's own set-up (src/sim/batch.py: the same scene,
margin, planner, delay model, noise stream and traffic) and draws what the loop
logged; nothing the planner, traffic or evaluation does is changed. Every
replay is checked against its archived row in results/runs/design-*-eps0.05
(outcome and calibrated fault must match) and the GIF is not written otherwise.

Design seeds only (AGENTS.md rule 3). The cases are fixed by a rule, not picked
by eye: the lowest design seed (reactive or non-reactive) for which the
archived ε = 0.05 rows show the stated outcome pattern -- see CASES.

Drawn per panel: the road (the dropping lane ends at s = 260 m), the ego in its
arm's colour, traffic cars in grey (red once a collision has happened), and a
header with the arm, the clock, the age of the plan being followed (time since
the observation it was planned from: long for a slow planner), and the final
outcome. Pure NumPy and the standard library: no plotting dependency.

    python tools/render_gif.py --cases                  # every case -> results/gifs/
    python tools/render_gif.py --seed 6 --mode non_reactive --out /tmp/x.gif
"""
from __future__ import annotations

import argparse
import json
import os
import struct
import subprocess
import sys
from dataclasses import replace
from functools import partial
from multiprocessing import Pool
from pathlib import Path

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

import numpy as np  # noqa: E402

import src.sim.batch as batch  # noqa: E402
from src.model.frames import body_extents  # noqa: E402
from src.model.params import REFERENCE_CAR as P  # noqa: E402
from src.road import MergeRoad  # noqa: E402

ARMS = ("A", "B", "C", "D")
NAMES = {"A": "NO MARGIN", "B": "CONSTANT MARGIN", "C": "MEASURED MARGIN", "D": "BICYCLE NLP"}
ARCHIVE = {"A": "design-abc-eps0.05", "B": "design-abc-eps0.05", "C": "design-abc-eps0.05",
           "D": "design-d-eps0.05"}

# (file name, rule, caption). The rule reads the four archived rows of one
# (seed, mode); the case is the lowest seed, then reactive before non-reactive.
CASES = (
    ("typical", "all four merge, none at fault, reactive traffic",
     lambda R: R["A"]["mode"] == "reactive"
     and all(R[a]["outcome"] == "merged" and not _fault(R[a]) for a in ARMS)),
    ("a-collides", "A collides at fault while B and C merge without fault",
     lambda R: R["A"]["rss"]["calibrated"]["collision_fault"] == "ego"
     and all(R[a]["outcome"] == "merged" and not _fault(R[a]) for a in "BC")),
    ("c-at-fault", "C is at fault while B merges without fault",
     lambda R: _fault(R["C"]) and R["B"]["outcome"] == "merged" and not _fault(R["B"])),
    ("d-at-fault", "D is at fault while C merges without fault",
     lambda R: _fault(R["D"]) and R["C"]["outcome"] == "merged" and not _fault(R["C"])),
)

# Palette: 16 entries, so 4-bit LZW codes.
PALETTE = ("F7F7F4", "DADDE2", "FCFCFA", "8A8F98", "3A4250", "D9822B", "1F4FA3", "2E8B57",
           "A3A9B3", "C2410C", "1C2433", "EEF0EC", "14213D", "545C6A", "FFFFFF", "000000")
BG, ROAD, MARK, EDGE, TRAFFIC, RED, TEXT, HEAD, END_LINE, MUTED = 0, 1, 2, 3, 8, 9, 10, 11, 12, 13
EGO = {"A": 4, "B": 5, "C": 6, "D": 7}

# Geometry of one panel: px per metre, window length, layout rows.
SCALE, WINDOW, BEHIND = 6.0, 120.0, 45.0
WIDTH = int(SCALE * WINDOW)
HEADER, PAD = 22, 6
FPS = 5


def _fault(r: dict) -> bool:
    return bool(r["rss"]["calibrated"]["ego_at_fault"])


# --------------------------------------------------------------------------- #
# GIF encoding (GIF89a, one global 16-colour table, LZW, looping)

def lzw(pixels: bytes, min_size: int = 4) -> bytes:
    """GIF's variable-width LZW of palette indices (each < 2**min_size)."""
    clear, eoi = 1 << min_size, (1 << min_size) + 1
    out = bytearray()
    acc = nbits = 0
    size, nxt = min_size + 1, eoi + 1
    table: dict[int, int] = {}

    def emit(code: int, width: int) -> None:
        nonlocal acc, nbits
        acc |= code << nbits
        nbits += width
        while nbits >= 8:
            out.append(acc & 0xFF)
            acc >>= 8
            nbits -= 8

    emit(clear, size)
    prefix = pixels[0]
    for k in pixels[1:]:
        key = (prefix << 8) | k
        code = table.get(key)
        if code is not None:
            prefix = code
            continue
        emit(prefix, size)
        if nxt < 4096:
            table[key] = nxt
            nxt += 1
            # The decoder adds each entry one code later; switch width when
            # the code just assigned no longer fits (GIF's "late change").
            if nxt > (1 << size) and size < 12:
                size += 1
        else:
            emit(clear, size)
            table.clear()
            size, nxt = min_size + 1, eoi + 1
        prefix = k
    emit(prefix, size)
    emit(eoi, size)
    if nbits:
        out.append(acc & 0xFF)
    return bytes(out)


def _blocks(data: bytes) -> bytes:
    return b"".join(bytes([len(data[i:i + 255])]) + data[i:i + 255]
                    for i in range(0, len(data), 255)) + b"\x00"


def write_gif(path: Path, frames: list[np.ndarray], delay_cs: int, hold_cs: int) -> None:
    """Frames are (H, W) uint8 palette indices; the last one is held `hold_cs`."""
    h, w = frames[0].shape
    out = bytearray(b"GIF89a" + struct.pack("<HHBBB", w, h, 0xF3, BG, 0))
    out += b"".join(bytes.fromhex(c) for c in PALETTE)
    out += b"\x21\xFF\x0BNETSCAPE2.0\x03\x01\x00\x00\x00"
    for i, fr in enumerate(frames):
        d = hold_cs if i == len(frames) - 1 else delay_cs
        out += b"\x21\xF9\x04\x04" + struct.pack("<H", d) + b"\x00\x00"
        out += b"\x2C" + struct.pack("<HHHHB", 0, 0, w, h, 0)
        out += b"\x04" + _blocks(lzw(np.ascontiguousarray(fr, dtype=np.uint8).tobytes()))
    out += b"\x3B"
    path.write_bytes(bytes(out))


# --------------------------------------------------------------------------- #
# A 5x7 bitmap font, drawn at twice its size

FONT = {
    "A": "01110100011000111111100011000110001", "B": "11110100011000111110100011000111110",
    "C": "01110100011000010000100001000101110", "D": "11110100011000110001100011000111110",
    "E": "11111100001000011110100001000011111", "F": "11111100001000011110100001000010000",
    "G": "01110100011000010111100011000101111", "H": "10001100011000111111100011000110001",
    "I": "01110001000010000100001000010001110", "J": "00111000100001000010000101001001100",
    "K": "10001100101010011000101001001010001", "L": "10000100001000010000100001000011111",
    "M": "10001110111010110101100011000110001", "N": "10001100011100110101100111000110001",
    "O": "01110100011000110001100011000101110", "P": "11110100011000111110100001000010000",
    "Q": "01110100011000110001101011001001101", "R": "11110100011000111110101001001010001",
    "S": "01111100001000001110000010000111110", "T": "11111001000010000100001000010000100",
    "U": "10001100011000110001100011000101110", "V": "10001100011000110001100010101000100",
    "W": "10001100011000110101101011010101010", "X": "10001100010101000100010101000110001",
    "Y": "10001100010101000100001000010000100", "Z": "11111000010001000100010001000011111",
    "0": "01110100011001110101110011000101110", "1": "00100011000010000100001000010001110",
    "2": "01110100010000100010001000100011111", "3": "11111000100010000010000011000101110",
    "4": "00010001100101010010111110001000010", "5": "11111100001111000001000011000101110",
    "6": "00110010001000011110100011000101110", "7": "11111000010001000100010000100001000",
    "8": "01110100011000101110100011000101110", "9": "01110100011000101111000010001001100",
    ".": "00000000000000000000000000110001100", "-": "00000000000000011111000000000000000",
    ":": "00000011000110000000011000110000000", "/": "00001000100001000100010000100010000",
    "=": "00000000001111100000111110000000000", " ": "0" * 35,
}
GLYPH = 2   # pixels per font pixel


def text(img: np.ndarray, x: int, y: int, s: str, colour: int) -> int:
    """Draw `s` with its top-left at (x, y); returns the x after it."""
    for ch in s.upper():
        bits = np.array([int(b) for b in FONT[ch]], dtype=bool).reshape(7, 5)
        big = np.kron(bits, np.ones((GLYPH, GLYPH), dtype=bool))
        h, w = big.shape
        region = img[y:y + h, x:x + w]
        region[big[:region.shape[0], :region.shape[1]]] = colour
        x += w + GLYPH
    return x


def text_width(s: str) -> int:
    return len(s) * 6 * GLYPH


# --------------------------------------------------------------------------- #
# Replay

def replay(seed: int, arm: str, mode: str) -> dict:
    """One design episode exactly as src/sim/batch.py runs it, keeping its log."""
    if batch.split_of(seed) != "design":
        raise ValueError(f"seed {seed} is not a design seed; GIFs replay design seeds only")
    ep = batch.Episode(seed=seed, arm=arm, mode=mode)
    road = MergeRoad()
    scene = batch.generate(ep.seed, road)
    cfg = batch.LoopConfig(noise=batch.NOISE_LEVELS[ep.noise],
                           latency=batch.LatencyModel(mode=ep.latency),
                           seed=ep.seed, margin=batch.margin(ep.arm, ep.epsilon))
    if arm == "D":
        cfg = replace(cfg, planner=partial(batch.arm_d_planner, cfg),
                      latency=batch.LatencyModel.arm_d(ep.latency))
    log = batch.run(road, scene.start, cfg, traffic=scene.fleet(road, ep.mode))
    rss = batch.assess(log.frames, log.traffic, {c.id: (c.length, c.width) for c in scene.cars},
                       road, collision=log.collision)
    return {"arm": arm, "frames": log.frames, "traffic": log.traffic, "plans": log.plans,
            "outcome": log.outcome, "collision": log.collision,
            "fault": bool(rss["calibrated"]["ego_at_fault"]),
            "dims": {c.id: (c.length, c.width) for c in scene.cars}}


def archived(seed: int, arm: str, mode: str) -> dict:
    path = REPO / "results" / "runs" / ARCHIVE[arm] / "episodes.jsonl"
    with open(path) as fh:
        for line in fh:
            r = json.loads(line)
            if r["seed"] == seed and r["arm"] == arm and r["mode"] == mode:
                return r
    raise KeyError(f"no archived row for seed {seed}, arm {arm}, {mode} in {path}")


def find_case(rule) -> tuple[int, str]:
    rows: dict[tuple[int, str], dict] = {}
    for arm in ARMS:
        with open(REPO / "results" / "runs" / ARCHIVE[arm] / "episodes.jsonl") as fh:
            for line in fh:
                r = json.loads(line)
                if r["arm"] == arm:
                    rows.setdefault((r["seed"], r["mode"]), {})[arm] = r
    for (seed, mode) in sorted(rows, key=lambda k: (k[0], k[1] != "reactive")):
        R = rows[(seed, mode)]
        if len(R) == len(ARMS) and rule(R):
            return seed, mode
    raise LookupError("no design scene satisfies the rule")


# --------------------------------------------------------------------------- #
# Drawing

def _fill_poly(img: np.ndarray, pts: np.ndarray, colour: int) -> None:
    """Fill a convex polygon given in pixel coordinates (x, y), counter-clockwise or not."""
    x0, y0 = np.floor(pts.min(0)).astype(int)
    x1, y1 = np.ceil(pts.max(0)).astype(int)
    x0, y0 = max(x0, 0), max(y0, 0)
    x1, y1 = min(x1, img.shape[1] - 1), min(y1, img.shape[0] - 1)
    if x1 < x0 or y1 < y0:
        return
    xs, ys = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
    inside_pos = np.ones_like(xs, dtype=bool)
    inside_neg = np.ones_like(xs, dtype=bool)
    for i in range(len(pts)):
        (ax, ay), (bx, by) = pts[i], pts[(i + 1) % len(pts)]
        cross = (bx - ax) * (ys - ay) - (by - ay) * (xs - ax)
        inside_pos &= cross >= 0
        inside_neg &= cross <= 0
    img[y0:y1 + 1, x0:x1 + 1][inside_pos | inside_neg] = colour


class Panel:
    """Maps road (s, d) to the pixels of one panel; d grows upwards."""

    def __init__(self, road: MergeRoad, top: int):
        self.road = road
        self.d_top = road.through[-1].d_center + 0.5 * road.lane_width
        self.d_bot = road.dropping.d_center - 0.5 * road.lane_width
        self.y_road = top + HEADER + PAD
        self.height = HEADER + 2 * PAD + int(round(SCALE * (self.d_top - self.d_bot)))
        self.top = top

    def y(self, d):
        return self.y_road + SCALE * (self.d_top - np.asarray(d, dtype=float))

    def draw_road(self, img: np.ndarray, s0: float) -> None:
        s = s0 + (np.arange(WIDTH) + 0.5) / SCALE
        through_bottom = self.road.through[0].d_center - 0.5 * self.road.lane_width
        y_top, y_mid = int(round(float(self.y(self.d_top)))), int(round(float(self.y(through_bottom))))
        y_bot = int(round(float(self.y(self.d_bot))))
        img[y_top:y_mid, :] = ROAD
        drop = s < self.road.drop_at
        img[y_mid:y_bot, drop] = ROAD
        dash = (np.mod(s, 12.0) < 6.0)
        for lane in self.road.through[1:]:
            yy = int(round(float(self.y(lane.d_center - 0.5 * self.road.lane_width))))
            img[yy - 1:yy + 1, dash] = MARK
        img[y_mid - 1:y_mid + 1, dash & drop] = MARK
        img[y_mid - 1:y_mid + 1, ~drop] = EDGE
        img[y_top - 1:y_top + 1, :] = EDGE
        img[y_bot - 1:y_bot + 1, drop] = EDGE
        x_end = int(round((self.road.drop_at - s0) * SCALE))
        if 0 <= x_end < WIDTH:
            img[y_mid:y_bot, max(x_end - 1, 0):x_end + 1] = END_LINE

    def car(self, img: np.ndarray, s0: float, s: float, d: float, psi: float,
            fore: float, aft: float, half_w: float, colour: int) -> None:
        c, sn = np.cos(psi), np.sin(psi)
        local = np.array([[fore, half_w], [fore, -half_w], [-aft, -half_w], [-aft, half_w]])
        ss = s + local[:, 0] * c - local[:, 1] * sn
        dd = d + local[:, 0] * sn + local[:, 1] * c
        pts = np.stack([(ss - s0) * SCALE, self.y(dd)], axis=1)
        _fill_poly(img, pts, colour)


def frame_at(img: np.ndarray, panel: Panel, ep: dict, t: float) -> None:
    f = ep["frames"]
    i = min(int(np.searchsorted(f["t"], t)), len(f["t"]) - 1)
    done = t >= f["t"][-1]
    s, d = float(f["s"][i]), float(f["d"][i])
    psi = float(f["psi"][i] - panel.road.lane_heading(s))
    s0 = s - BEHIND
    img[panel.top:panel.top + HEADER, :] = HEAD
    panel.draw_road(img, s0)
    tr = ep["traffic"]
    if tr is not None:
        j = min(int(np.searchsorted(tr["t"], t)), len(tr["t"]) - 1)
        hit = ep["collision"]["car"] if ep["collision"] and t >= ep["collision"]["t"] else None
        for k, cid in enumerate(tr["ids"]):
            length, width = ep["dims"][cid]
            sc = float(tr["s"][j][k])
            if s0 - 10 <= sc <= s0 + WINDOW + 10:
                lane = panel.road.through[tr["lane"][k]]
                panel.car(img, s0, sc, lane.d_center, 0.0, 0.5 * length, 0.5 * length,
                          0.5 * width, RED if cid == hit else TRAFFIC)
    fore, aft, half_w = body_extents(P)
    panel.car(img, s0, s, d, psi, fore, aft, half_w, EGO[ep["arm"]])
    # Header: arm, clock, plan age; the outcome once the run has ended.
    arm = ep["arm"]
    x = text(img, 8, panel.top + 4, arm, EGO[arm])
    text(img, x + 10, panel.top + 4, NAMES[arm], TEXT)
    active = [pl for pl in ep["plans"] if pl["t_release"] <= f["t"][i]]
    age = f["t"][i] - active[-1]["t_obs"] if active else 0.0
    right = f"T {min(t, f['t'][-1]):4.1f} S   PLAN AGE {age:3.1f} S"
    if done:
        right = ep["outcome"].replace("_", " ") + (" - AT FAULT" if ep["fault"] else "")
    colour = RED if done and (ep["fault"] or ep["outcome"] != "merged") else (TEXT if done else MUTED)
    text(img, WIDTH - 8 - text_width(right), panel.top + 4, right, colour)


def render(seed: int, mode: str, eps: list[dict], out: Path) -> None:
    road = MergeRoad()
    panels, top = [], 0
    for _ in eps:
        p = Panel(road, top)
        panels.append(p)
        top += p.height + 4
    height = top - 4
    t_end = max(float(ep["frames"]["t"][-1]) for ep in eps)
    times = list(np.arange(0.0, t_end, 1.0 / FPS)) + [t_end]   # the last shows every outcome
    frames = []
    for t in times:
        img = np.full((height, WIDTH), BG, dtype=np.uint8)
        for panel, ep in zip(panels, eps):
            frame_at(img, panel, ep, float(t))
        frames.append(img)
    out.parent.mkdir(parents=True, exist_ok=True)
    write_gif(out, frames, delay_cs=100 // FPS, hold_cs=300)


def _replay_args(args):
    return replay(*args)


def make(seed: int, mode: str, out: Path, arms=ARMS, jobs: int = 4) -> list[str]:
    """Replay, check against the archive, render. Returns the check lines."""
    with Pool(min(jobs, len(arms))) as pool:
        eps = pool.map(_replay_args, [(seed, a, mode) for a in arms])
    lines, ok = [], True
    for ep in eps:
        ref = archived(seed, ep["arm"], mode)
        same = ep["outcome"] == ref["outcome"] and ep["fault"] == _fault(ref)
        ok &= same
        lines.append(f"seed {seed} {mode} {ep['arm']}: {ep['outcome']}"
                     f"{' at fault' if ep['fault'] else ''} "
                     f"({'matches the archived row' if same else 'DIFFERS from ' + ref['outcome']})")
    if not ok:
        raise RuntimeError("replay differs from the archived run:\n" + "\n".join(lines))
    render(seed, mode, eps, out)
    return lines


def _commit() -> str:
    try:
        return subprocess.run(["git", "rev-parse", "HEAD"], cwd=REPO, capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--cases", action="store_true", help="render every case in CASES")
    ap.add_argument("--seed", type=int)
    ap.add_argument("--mode", default="reactive", choices=("reactive", "non_reactive"))
    ap.add_argument("--out", type=Path, default=REPO / "results" / "gifs")
    ap.add_argument("--jobs", type=int, default=max(1, min(4, (os.cpu_count() or 2) - 1)))
    a = ap.parse_args(argv)
    if a.cases:
        notes = [f"# Closed-loop GIFs (design seeds, ε = 0.05, delay on, large noise)", "",
                 f"- commit: `{_commit()}`",
                 "- command: `python tools/render_gif.py --cases`",
                 "- each case is the lowest design seed whose archived rows "
                 "(results/runs/design-abc-eps0.05, design-d-eps0.05) match its rule; "
                 "every replay is checked against those rows", "",
                 "Qualitative illustration, not a result: the numbers come from the held-out "
                 "batches. Header: arm, clock, plan age (time since the observation the "
                 "followed plan was made from), and the final outcome.", "",
                 "| file | rule | seed | traffic | replay check |", "|---|---|---|---|---|"]
        for name, rule_text, rule in CASES:
            seed, mode = find_case(rule)
            out = a.out / f"{name}-seed{seed}-{mode.replace('_', '-')}.gif"
            lines = make(seed, mode, out, jobs=a.jobs)
            print("\n".join(lines), f"\nwrote {out.relative_to(REPO)}", flush=True)
            notes.append(f"| `{out.name}` | {rule_text} | {seed} | {mode} | "
                         + "; ".join(ln.split(': ', 1)[1] for ln in lines) + " |")
        (a.out / "README.md").write_text("\n".join(notes) + "\n", encoding="utf-8")
        return 0
    if a.seed is None:
        ap.error("give --cases or --seed")
    out = a.out if a.out.suffix == ".gif" else a.out / f"seed{a.seed}-{a.mode}.gif"
    print("\n".join(make(a.seed, a.mode, out, jobs=a.jobs)), f"\nwrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
