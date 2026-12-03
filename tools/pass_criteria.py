"""Pass criteria S1-S8 and the conclusion figure's numbers, from run files only.

Reads the batches of one split (results/runs/<prefix>-...) and judges what can
be judged from them, with the statistics DESIGN.md section 9.7 declares. It
runs nothing. S5 has its own tool (tools/margin_exceedance.py) and S7 is the
reference check of docs/tasks/2026-12-02-held-out-batches.md; both are named
here, not computed.

How each criterion (DESIGN.md section 9.4) is read:
- At eps 0.05, noise large, latency on; both traffic modes together unless the
  criterion names one (S6). Every run counts, void runs included.
- "violation rate": the share of runs with the ego at fault against real
  drivers (rss.calibrated.ego_at_fault, section 9.2); the frames at fault per
  scene go to the Wilcoxon test. "success": merged. "collision rate": runs
  that end in a collision, and among them those that are the ego's fault.
- The verdict is read from the point estimates, as the criteria are worded.
  The test beside it says whether the difference could be chance.
- Paired by seed. The two modes share a seed, so a seed is one unit: the
  exact sign (McNemar) test counts seeds where an arm did worse over its two
  runs, and the Wilcoxon test sums the frames over them. The tests of the
  three declared pairs A-B, B-C and C-D are Holm-corrected together.
- Intervals are 95% percentile intervals of a paired bootstrap over seeds.
- Planning time (S4): the rows keep each run's p99 wall time and its largest
  counted delay, not every plan; both readings are given and both must pass.

    python tools/pass_criteria.py --prefix heldout [--resamples 10000] [--rng 0]
        [--out results/<date>-pass-criteria.md]
"""
from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
from math import comb
from pathlib import Path

import numpy as np
from scipy import stats

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from src.funnel.margins import margin  # noqa: E402

MODES = ("reactive", "non_reactive")
EPSILONS = (0.20, 0.10, 0.05, 0.01)
EPS = 0.05
CODE = ("src", "config", "scenarios", "Makefile", "requirements.lock")


def merged(r: dict) -> bool:
    return r["outcome"] == "merged"


def at_fault(r: dict) -> bool:
    return bool(r["rss"]["calibrated"]["ego_at_fault"])


def frames(r: dict) -> int:
    return int(r["rss"]["calibrated"]["frames"] or 0)


def collided(r: dict) -> bool:
    return r["outcome"] == "collision"


def collided_at_fault(r: dict) -> bool:
    return r["rss"]["calibrated"]["collision_fault"] == "ego"


class Runs:
    """Rows of one or more run files, as per-seed arrays: arm -> mode -> value per seed."""

    def __init__(self, rows: list[dict]):
        self.rows_list = rows
        self.seeds = sorted({r["seed"] for r in rows})
        self.rows = {(r["arm"], r["mode"], r["seed"]): r for r in rows}
        self.arms = sorted({r["arm"] for r in rows})

    def array(self, arm: str, metric, modes=MODES) -> np.ndarray:
        """Shape (len(modes), seeds)."""
        return np.array([[float(metric(self.rows[(arm, m, s)])) for s in self.seeds] for m in modes])

    def rate(self, arm: str, metric, modes=MODES) -> float:
        return float(self.array(arm, metric, modes).mean())


def sign_test(d: np.ndarray) -> tuple[int, int, float]:
    """Exact two-sided sign test: (seeds where d > 0, seeds where d < 0, p)."""
    pos, neg = int((d > 0).sum()), int((d < 0).sum())
    n = pos + neg
    if n == 0:
        return pos, neg, 1.0
    tail = sum(comb(n, k) for k in range(min(pos, neg) + 1)) / 2 ** n
    return pos, neg, min(1.0, 2 * tail)


def wilcoxon(d: np.ndarray) -> float:
    d = d[d != 0]
    return 1.0 if d.size == 0 else float(stats.wilcoxon(d).pvalue)


def holm(p: list[float]) -> list[float]:
    order = np.argsort(p)
    out, running = [0.0] * len(p), 0.0
    for i, j in enumerate(order):
        running = max(running, min(1.0, (len(p) - i) * p[j]))
        out[j] = running
    return out


def bootstrap(values: np.ndarray, resamples: int, rng: np.random.Generator) -> np.ndarray:
    """Means of `values` (shape (..., seeds)) over seeds drawn with replacement: (resamples,)."""
    flat = values.reshape(-1, values.shape[-1]).mean(axis=0)
    idx = rng.integers(0, flat.size, size=(resamples, flat.size))
    return flat[idx].mean(axis=1)


def interval(draws: np.ndarray) -> tuple[float, float]:
    lo, hi = np.percentile(draws, [2.5, 97.5])
    return float(lo), float(hi)


def pct(x: float) -> str:
    return f"{100 * x:.1f}%"


def ci(draws: np.ndarray, scale: float = 100.0, unit: str = "", digits: int = 1) -> str:
    lo, hi = interval(draws)
    return f"[{scale * lo:.{digits}f}, {scale * hi:.{digits}f}]{unit}"


# --------------------------------------------------------------------------- #
def load(name: str) -> tuple[dict, list[dict]]:
    folder = REPO / "results" / "runs" / name
    run = json.loads((folder / "run.json").read_text())
    rows = [json.loads(line) for line in (folder / "episodes.jsonl").read_text().splitlines() if line]
    return run, rows


def run_names(prefix: str) -> dict:
    """(arm group, eps, variant) -> folder name, as docs/tasks/*-batches.md names them."""
    names = {}
    for group in ("abc", "d"):
        for e in EPSILONS:
            names[(group, e, "")] = f"{prefix}-{group}-eps{e:.2f}"
        for v in ("latency-zero", "noise-none", "noise-small"):
            names[(group, EPS, v)] = f"{prefix}-{group}-eps{EPS:.2f}-{v}"
    return names


def primary_tests(R: Runs) -> list[dict]:
    """The tests of the three declared pairs, per seed over both modes."""
    def per_seed(arm, metric):
        return R.array(arm, metric).sum(axis=0)

    tests = []
    for pair, what, metric, test in (
            (("A", "B"), "at fault", at_fault, "sign"), (("A", "B"), "frames at fault", frames, "wilcoxon"),
            (("C", "B"), "merged", merged, "sign"), (("C", "B"), "at fault", at_fault, "sign"),
            (("C", "B"), "frames at fault", frames, "wilcoxon"),
            (("C", "D"), "collision", collided, "sign"), (("C", "D"), "merged", merged, "sign")):
        d = per_seed(pair[0], metric) - per_seed(pair[1], metric)
        pos, neg, p = sign_test(d) if test == "sign" else (int((d > 0).sum()), int((d < 0).sum()), wilcoxon(d))
        tests.append(dict(pair=pair, what=what, test=test, pos=pos, neg=neg, p=p))
    for t, p in zip(tests, holm([t["p"] for t in tests])):
        t["p_holm"] = p
    return tests


def criteria(R: Runs, resamples: int, rng: np.random.Generator) -> list[tuple[str, str, str]]:
    """(id, what was measured, verdict) for S1-S4, S6, S8."""
    r = {a: {k: R.rate(a, f) for k, f in (("merged", merged), ("fault", at_fault),
                                          ("coll", collided), ("coll_fault", collided_at_fault))}
         for a in R.arms}
    out = []
    ok = r["A"]["fault"] > r["B"]["fault"]
    out.append(("S1", f"at fault: A {pct(r['A']['fault'])}, B {pct(r['B']['fault'])}", "pass" if ok else "**fail**"))
    more, le = r["C"]["merged"] > r["B"]["merged"], r["C"]["fault"] <= r["B"]["fault"]
    out.append(("S2", f"merged: C {pct(r['C']['merged'])}, B {pct(r['B']['merged'])}; "
                      f"at fault: C {pct(r['C']['fault'])}, B {pct(r['B']['fault'])}",
                "pass" if more and le else "**fail** (" + ", ".join(
                    s for s, bad in (("merges more" if more else "does not merge more", not more),
                                     ("more often at fault", not le)) if bad) + ")"))
    coll = {a: R.array(a, collided) for a in ("C", "D")}
    succ = {a: R.array(a, merged) for a in ("C", "D")}
    flat = lambda x: x.mean(axis=0)  # noqa: E731
    idx = rng.integers(0, len(R.seeds), size=(resamples, len(R.seeds)))
    d_coll = flat(coll["C"])[idx].mean(1) - flat(coll["D"])[idx].mean(1)
    ratio = flat(succ["C"])[idx].mean(1) / np.maximum(flat(succ["D"])[idx].mean(1), 1e-12)
    ok_c = r["C"]["coll"] <= r["D"]["coll"] + 0.01
    ok_s = r["C"]["merged"] >= 0.95 * r["D"]["merged"]
    out.append(("S3", f"collision: C {pct(r['C']['coll'])}, D {pct(r['D']['coll'])}, C - D "
                      f"{100 * (r['C']['coll'] - r['D']['coll']):+.1f} pp {ci(d_coll, unit=' pp')} (limit +1.0 pp); "
                      f"ego's fault: C {pct(r['C']['coll_fault'])}, D {pct(r['D']['coll_fault'])}; reactive only: "
                      f"C {pct(R.rate('C', collided, ('reactive',)))}, D {pct(R.rate('D', collided, ('reactive',)))}; "
                      f"merged C/D {r['C']['merged'] / r['D']['merged']:.3f} {ci(ratio, 1.0, digits=3)} (limit 0.95)",
                "pass" if ok_c and ok_s else "**fail**"))
    t = planning_times(R)
    ok4 = all(t["C"][k] <= t["D"][k] / 5 for k in ("wall", "counted"))
    out.append(("S4", f"p99 wall per run, median over runs: C {t['C']['wall']:.1f} ms, D {t['D']['wall']:.1f} ms "
                      f"(C/D {t['C']['wall'] / t['D']['wall']:.4f}); largest counted delay per run, p99 over runs: "
                      f"C {t['C']['counted']:.1f} ms, D {t['D']['counted']:.1f} ms "
                      f"(C/D {t['C']['counted'] / t['D']['counted']:.4f}); limit 0.2", "pass" if ok4 else "**fail**"))
    out.append(("S5", "margin exceedance on the hold-out trajectories: tools/margin_exceedance.py", "see its report"))
    cells, ok6 = [], True
    for a in R.arms:
        k = int(R.array(a, merged, ("reactive",)).sum())
        n = len(R.seeds)
        lo, hi = stats.binomtest(k, n).proportion_ci(method="exact")
        ok6 &= k / n >= 0.90
        cells.append(f"{a} {k}/{n} = {pct(k / n)} [{100 * lo:.1f}, {100 * hi:.1f}]")
    out.append(("S6", "merged in reactive traffic (exact 95% interval): " + "; ".join(cells),
                "pass" if ok6 else "**fail** (" + ", ".join(
                    a for a in R.arms if R.rate(a, merged, ("reactive",)) < 0.90) + " below 90%)"))
    out.append(("S7", "reference check, seeds 0-9 on another machine: docs/tasks/2026-12-02-held-out-batches.md",
                "see the held-out pull requests"))
    out.append(("S8", "; ".join(mode_difference(R, what, f, resamples, rng)
                                for what, f in (("merged", merged), ("at fault", at_fault))), "reported"))
    return out


def planning_times(R: Runs) -> dict:
    t = {}
    for a in ("C", "D"):
        rows = [R.rows[(a, m, s)] for m in MODES for s in R.seeds]
        t[a] = {"wall": float(np.median([x["planner"]["wall_ms_p99"] for x in rows])),
                "counted": float(np.percentile([1000 * x["latency_s_max"] for x in rows], 99)),
                "counted_median": float(np.median([1000 * x["latency_s_max"] for x in rows]))}
    return t


def mode_difference(R: Runs, what: str, metric, resamples: int, rng: np.random.Generator) -> str:
    """C - D in reactive against C - D in non-reactive traffic, paired by seed."""
    c, d = R.array("C", metric), R.array("D", metric)
    gap = c - d                       # (modes, seeds)
    z = gap[0] - gap[1]
    pos, neg, p = sign_test(z)
    idx = rng.integers(0, len(R.seeds), size=(resamples, len(R.seeds)))
    draws = z[idx].mean(axis=1)
    return (f"{what}: C - D reactive {100 * gap[0].mean():+.1f} pp, non-reactive {100 * gap[1].mean():+.1f} pp, "
            f"difference {100 * z.mean():+.1f} pp {ci(draws, unit=' pp')}, sign test {pos}/{neg} seeds p = {p:.3g}")


def figure_points(runs: dict, resamples: int, rng: np.random.Generator) -> list[str]:
    """The conclusion figure (section 9.5): merge rate and at-fault rate with intervals,
    per curve and eps; both modes together and each mode."""
    L = ["| curve | eps | modes | merged | 95% | at fault | 95% | C lon. margin at 7 s [m] |",
         "|---|---|---|---|---|---|---|---|"]
    curves = [("A", "abc", "", (EPS,)), ("B", "abc", "", EPSILONS), ("C", "abc", "", EPSILONS),
              ("D, latency on", "d", "", EPSILONS), ("D, latency off", "d", "latency-zero", (EPS,))]
    for name, group, variant, eps_list in curves:
        arm = name[0]
        for e in eps_list:
            R = runs.get((group, e, variant))
            if R is None:
                continue
            for modes in (MODES, ("reactive",), ("non_reactive",)):
                m, f = R.array(arm, merged, modes), R.array(arm, at_fault, modes)
                lon = float(margin("C", e).at(np.array([7.0]))[0][0]) if arm == "C" else None
                L.append(f"| {name} | {e:.2f} | {'both' if modes == MODES else modes[0]} | {pct(m.mean())} | "
                         f"{ci(bootstrap(m, resamples, rng))} | {pct(f.mean())} | {ci(bootstrap(f, resamples, rng))} | "
                         f"{'' if lon is None else f'{lon:.2f}'} |")
    return L


def crossings(runs: dict, resamples: int, rng: np.random.Generator) -> list[str]:
    """C - B and C - D, paired, at each eps: a crossing is claimed only where the interval excludes 0."""
    L = ["| eps | pair | merged, difference | 95% | at fault, difference | 95% |", "|---|---|---|---|---|---|"]
    for e in EPSILONS:
        abc, d = runs.get(("abc", e, "")), runs.get(("d", e, ""))
        if abc is None:
            continue
        pairs = [("B", "B", abc), ("D", "D", d)]
        if e == EPS:
            pairs.append(("D", "D, latency off", runs.get(("d", e, "latency-zero"))))
        for other, label, R2 in pairs:
            if R2 is None:
                continue
            row = [f"| {e:.2f} | C - {label} "]
            for metric in (merged, at_fault):
                diff = (abc.array("C", metric) - R2.array(other, metric)).mean(axis=0)
                idx = rng.integers(0, diff.size, size=(resamples, diff.size))
                row.append(f"| {100 * diff.mean():+.1f} pp | {ci(diff[idx].mean(axis=1), unit=' pp')} ")
            L.append("".join(row) + "|")
    return L


def sensitivity(runs: dict, variant_list, resamples: int, rng: np.random.Generator) -> list[str]:
    L = ["| run | arm | merged | at fault | collision |", "|---|---|---|---|---|"]
    for v in variant_list:
        for group in ("abc", "d"):
            R = runs.get((group, EPS, v))
            if R is None:
                continue
            for a in R.arms:
                L.append(f"| {v or 'large noise, latency on'} | {a} | {pct(R.rate(a, merged))} | "
                         f"{pct(R.rate(a, at_fault))} | {pct(R.rate(a, collided))} |")
    return L


ALLOWED = (0.0, 0.5, 1.0, 2.0, 5.0, 10.0)


def frontier(runs: dict) -> list[str]:
    """For an allowed at-fault rate, the most merges each curve reaches with an eps that keeps
    within it (both modes). A reading of the declared sweep after the fact: exploratory."""
    curves = (("B", "abc", "", EPSILONS), ("C", "abc", "", EPSILONS),
              ("D, latency on", "d", "", EPSILONS), ("D, latency off", "d", "latency-zero", (EPS,)))
    points = {}
    for name, group, variant, eps_list in curves:
        points[name] = []
        for e in eps_list:
            R = runs.get((group, e, variant))
            if R is not None:
                points[name].append((e, 100 * R.rate(name[0], merged), 100 * R.rate(name[0], at_fault)))
    L = ["| allowed at fault | " + " | ".join(n for n, *_ in curves) + " |", "|---|" + "---|" * len(curves)]
    for limit in ALLOWED:
        cells = []
        for name, *_ in curves:
            within = [p for p in points[name] if p[2] <= limit + 1e-9]
            if within:
                e, m, f = max(within, key=lambda p: p[1])
                cells.append(f"{m:.1f}% (eps {e:.2f}, at fault {f:.1f}%)")
            else:
                cells.append("—")
        L.append(f"| {limit:g}% | " + " | ".join(cells) + " |")
    return L


def _git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True).stdout.strip()


def report(args, meta: dict, runs: dict) -> str:
    rng = np.random.default_rng(args.rng)
    core = Runs(runs[("abc", EPS, "")].rows_list + runs[("d", EPS, "")].rows_list)
    dirty = _git("status", "--porcelain", "--untracked-files=no")
    L = [f"# Pass criteria S1-S8: `{args.prefix}` split", "",
         f"- commit: `{_git('rev-parse', 'HEAD')}`{' (uncommitted changes)' if dirty else ''}",
         f"- command: `python tools/pass_criteria.py {shlex.join(args.argv)}`",
         f"- bootstrap: {args.resamples} resamples over seeds, generator seed {args.rng}",
         "- run files (results/runs/), each with its commit, seeds and split:"]
    for name, run in sorted(meta.items()):
        L.append(f"  - `{name}`: commit `{run['commit'][:7]}`, seeds {run['seeds']['first']}-"
                 f"{run['seeds']['last']} ({run['seeds']['split']}), eps {run['epsilon']}, "
                 f"latency {run['latency']}, noise {run['noise']}, reportable {run['reportable']}")
    L += ["", "How each criterion is read is in the tool's docstring (DESIGN.md sections 9.4 and 9.7).", "",
          "## Verdicts (eps 0.05, noise large, latency on)", "", "| ID | measured | verdict |", "|---|---|---|"]
    L += [f"| {i} | {m} | {v} |" for i, m, v in criteria(core, args.resamples, rng)]
    L += ["", "## Tests of the three declared pairs (paired by seed, Holm over all seven)", "",
          "`+`/`-`: seeds where the first arm's count over its two runs is higher / lower.", "",
          "| pair | outcome | test | + | - | p | p, Holm |", "|---|---|---|---|---|---|---|"]
    L += [f"| {t['pair'][0]} - {t['pair'][1]} | {t['what']} | {t['test']} | {t['pos']} | {t['neg']} | "
          f"{t['p']:.3g} | {t['p_holm']:.3g} |" for t in primary_tests(core)]
    t = planning_times(core)
    L += ["", "## Planning time", "", "| arm | p99 wall per run, median [ms] | largest counted delay per run, "
          "median [ms] | the same, p99 [ms] |", "|---|---|---|---|"]
    L += [f"| {a} | {t[a]['wall']:.1f} | {t[a]['counted_median']:.1f} | {t[a]['counted']:.1f} |" for a in ("C", "D")]
    L += ["", "Wall times were taken with 30 runs in parallel (run.json `jobs`); the loop itself runs on counted delay.",
          "", "## The conclusion figure (DESIGN.md section 9.5)", ""]
    L += figure_points(runs, args.resamples, rng)
    L += ["", "## Where C crosses B and D (paired differences)", ""]
    L += crossings(runs, args.resamples, rng)
    L += ["", "## Most merges within an allowed at-fault rate (read off the sweep; exploratory)", "",
          "Each cell: the eps of that curve that merges most among those whose at-fault rate stays within "
          "the limit. `—`: no tested eps stays within it.", ""]
    L += frontier(runs)
    L += ["", "## Sensitivity at eps 0.05 (exploratory)", ""]
    L += sensitivity(runs, ("", "noise-none", "noise-small", "latency-zero"), args.resamples, rng)
    a_same = [e for e in EPSILONS if ("abc", e, "") in runs and
              all(runs[("abc", e, "")].rows[k]["outcome"] == core.rows[k]["outcome"]
                  for k in core.rows if k[0] == "A")]
    zero = runs.get(("abc", EPS, "latency-zero"))
    if zero is not None:
        same = sum(zero.rows[k]["outcome"] == core.rows[k]["outcome"] for k in zero.rows)
        L += ["", f"A-C with latency off: the same outcome as with latency on in {same} of {len(zero.rows)} runs."]
    L += ["", f"Arm A has no margin, so its runs must not depend on eps: outcomes identical to eps 0.05 at "
              f"eps {', '.join(f'{e:.2f}' for e in a_same)}.",
          "", "The figure is not split by traffic density: DESIGN.md section 12 allows a dense/sparse split only "
              "with boundaries from exiD quantiles, and none was declared."]
    return "\n".join(L) + "\n"


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--prefix", default="heldout", help="run folders are <prefix>-abc-eps0.05 and so on")
    ap.add_argument("--resamples", type=int, default=10000)
    ap.add_argument("--rng", type=int, default=0, help="seed of the bootstrap's generator")
    ap.add_argument("--out", default=None, help="write the report here (default: print)")
    args = ap.parse_args(argv)
    args.argv = argv
    runs, meta = {}, {}
    for key, name in run_names(args.prefix).items():
        if not (REPO / "results" / "runs" / name / "episodes.jsonl").exists():
            continue
        run, rows = load(name)
        if not run["reportable"]:
            print(f"{name} is not reportable", file=sys.stderr)
            return 2
        runs[key], meta[name] = Runs(rows), run
    if ("abc", EPS, "") not in runs or ("d", EPS, "") not in runs:
        print(f"need {args.prefix}-abc-eps0.05 and {args.prefix}-d-eps0.05", file=sys.stderr)
        return 2
    commits = sorted({m["commit"] for m in meta.values()})
    if any(_git("diff", "--name-only", commits[0], c, "--", *CODE) for c in commits[1:]):
        print(f"the run files come from commits whose code differs: {commits}", file=sys.stderr)
        return 2
    text = report(args, meta, runs)
    if args.out:
        Path(args.out).write_text(text)
        print(f"wrote {args.out}")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
