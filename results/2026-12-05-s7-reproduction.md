# S7 Reproducibility Check Evidence

Machine: brl1-B850MT-E-PRO — AMD Ryzen 9 9950X 16-Core Processor; 32 logical CPUs; Linux-6.8.0-138-generic-x86_64-with-glibc2.35<br>
Run commit: a5957dd835f45fc1dc3ed9ec07b0013e333aa4cc (frozen-v1)<br>
Report PR base (main): 782d77742420dba5b16443461be4f6051f67e495<br>
Environment: Python 3.12.16, NumPy 2.5.3, CasADi 3.8.0, BLAS threads 1<br>
Run metadata: both reportable: true; design seeds 0–9; 60 ABC outcomes and 20 D outcomes.

## Comparison result

```text
results/runs/reference-check-abc MATCH 60 / 60
results/runs/reference-check-d MATCH 20 / 20
```

The section 0 comparison checks the outcome field keyed by (seed, arm, mode). It does not claim byte-for-byte equality of all run metadata or planner timing.

## Commands

The requested commands were run unchanged after selecting the frozen tag. VENV was set to the existing pinned environment under /home/brl1/Downloads/sonseongmin/01_working/ so the Python environment remains inside the user's project folder.

```bash
git checkout frozen-v1
make batch ARGS="--name check-abc --seeds 0-9 --out /tmp/check-abc-frozen"
make batch ARGS="--name check-d --seeds 0-9 --arms D --out /tmp/check-d-frozen"
```

The Python comparison body from section 0 of docs/tasks/2026-12-02-held-out-batches.md was run against the two /tmp folders and the reference folders on frozen-v1:

```python
import json
def rows(path):
    return {(r["seed"], r["arm"], r["mode"]): r["outcome"] for r in map(json.loads, open(path))}
for mine, ref in (("/tmp/check-abc-frozen", "results/runs/reference-check-abc"),
                  ("/tmp/check-d-frozen", "results/runs/reference-check-d")):
    a, b = rows(mine + "/episodes.jsonl"), rows(ref + "/episodes.jsonl")
    print(ref, "MATCH" if a == b else "DIFFERENT", sum(a.get(k) == v for k, v in b.items()), "/", len(b))
```

The exact Python body above was executed with python3 -c for a clean capture after a Windows-to-SSH heredoc wrapper encountered a CRLF delimiter issue.

## Batch metadata

| Run | Seeds / rows | Arms and modes | Settings | Started → finished (UTC) |
|---|---:|---|---|---|
| check-abc | 0–9 / 60 | A, B, C; reactive, non_reactive | epsilon 0.05; latency work; noise large; jobs 32 | 2026-12-05T12:33:10+00:00 → 2026-12-05T12:33:16+00:00 |
| check-d | 0–9 / 20 | D; reactive, non_reactive | epsilon 0.05; latency work; noise large; jobs 32 | 2026-12-05T12:33:24+00:00 → 2026-12-05T12:34:13+00:00 |

episodes.jsonl line counts: check-abc 60; check-d 20.<br>
SHA-256: check-abc 109a0fc02dc13f254d28c0a34921a0e1b5decbc1c684252e72ca2adeb862e47e; check-d 939d6c738b14de23ec20cbc7779144b9adb52f537c6c688e019578acd94870b5.

## Captured command output

Runner progress is emitted with carriage returns; each progress update is shown on its own line below, preserving the complete sequence.

### make test on frozen-v1

```text
casadi 3.8.0 | numpy 2.5.3 | scipy 1.18.1 | osqp 1.1.3
/home/brl1/Downloads/sonseongmin/01_working/.venvs/safety-funnel-heldout-20261202/bin/python -m pytest tests -q
........................................................................ [ 22%]
........................................................................ [ 44%]
........................................................................ [ 67%]
........................................................................ [ 89%]
.................................                                        [100%]
321 passed in 33.73s
```

### check-abc

```text
casadi 3.8.0 | numpy 2.5.3 | scipy 1.18.1 | osqp 1.1.3
/home/brl1/Downloads/sonseongmin/01_working/.venvs/safety-funnel-heldout-20261202/bin/python tools/run_batch.py --name check-abc --seeds 0-9 --out /tmp/check-abc-frozen

1/60
2/60
3/60
4/60
5/60
6/60
7/60
8/60
9/60
10/60
11/60
12/60
13/60
14/60
15/60
16/60
17/60
18/60
19/60
20/60
21/60
22/60
23/60
24/60
25/60
26/60
27/60
28/60
29/60
30/60
31/60
32/60
33/60
34/60
35/60
36/60
37/60
38/60
39/60
40/60
41/60
42/60
43/60
44/60
45/60
46/60
47/60
48/60
49/60
50/60
51/60
52/60
53/60
54/60
55/60
56/60
57/60
58/60
59/60
60/60
wrote /tmp/check-abc-frozen
```

### check-d

```text
casadi 3.8.0 | numpy 2.5.3 | scipy 1.18.1 | osqp 1.1.3
/home/brl1/Downloads/sonseongmin/01_working/.venvs/safety-funnel-heldout-20261202/bin/python tools/run_batch.py --name check-d --seeds 0-9 --arms D --out /tmp/check-d-frozen

1/20
2/20
3/20
4/20
5/20
6/20
7/20
8/20
9/20
10/20
11/20
12/20
13/20
14/20
15/20
16/20
17/20
18/20
19/20
20/20
wrote /tmp/check-d-frozen
```

### Section 0 comparison

```text
results/runs/reference-check-abc MATCH 60 / 60
results/runs/reference-check-d MATCH 20 / 20
```

### make test on the report PR base

The report branch was created from current origin/main; AGENTS.md requires tests before opening a PR.

```text
casadi 3.8.0 | numpy 2.5.3 | scipy 1.18.1 | osqp 1.1.3
/home/brl1/Downloads/sonseongmin/01_working/.venvs/safety-funnel-heldout-20261202/bin/python -m pytest tests -q
........................................................................ [ 21%]
........................................................................ [ 42%]
........................................................................ [ 63%]
........................................................................ [ 84%]
.....................................................                    [100%]
341 passed in 54.91s
```

## Execution note

The first Windows-to-SSH attempt to feed the section 0 heredoc exited with this wrapper error after printing its two comparison lines:

```text
bash: line 11: warning: here-document at line 3 delimited by end-of-file (wanted 'EOF')
results/runs/reference-check-abc MATCH 60 / 60
results/runs/reference-check-d MATCH 20 / 20
Traceback (most recent call last):
  File "<stdin>", line 8, in <module>
NameError: name 'EOF' is not defined
```

The error was in the shell wrapper, not the batches. The same comparison body was then executed successfully with python3 -c, producing the clean comparison output above. Neither batch was rerun. The December 2 logs contained batch completion output but did not contain the Python comparison output requested here.
