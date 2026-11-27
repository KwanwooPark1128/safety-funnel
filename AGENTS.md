# AGENTS.md — rules for AI coding agents working in this repository

Codex, Claude and any other coding agent must read and follow this file before
doing anything here. If a request conflicts with these rules, stop and say so
instead of working around them.

## 팀원용 요약 (사람이 읽는 부분)

- 핵심 코드와 수치(`src/`, `config/`, `scenarios/`)는 **관우가 검토해서 정합니다.** AI는 고치지 말고 **제안서**만 씁니다.
- AI에게 맡길 일: 정해진 명령으로 실험 돌리고 결과 정리, 그림, 보고서·발표 초안, 근거 자료 조사, `tools/` 안의 작은 독립 도구.
- 새 숫자 만들기 금지(출처 필수), 최종 시험 장면(1000–1299) 실행 금지, 실패하면 그대로 보고, PR 하나에 일 하나(300줄 이하).
- PR 설명은 쉬운 한국어로: 무엇을 했나 / 왜 / 어떻게 다시 만드나 / 확인 못 한 것.
- 설계 문서는 `DESIGN.md` 하나뿐입니다(쉬운 한국어 요약은 `docs/overview-ko.md`). 지금 할 일은 `DESIGN.md` 11절에 있습니다.
- CARLA/Autoware, 학습 후보, 카메라는 메인 결론(`DESIGN.md` 9.5절 그래프)이 나온 뒤에 합니다. 그 전엔 새 작업 금지.

## 1. The project in five lines

Point-mass planner + a **measured** safety margin (arm C) vs a kinematic-bicycle NLP
planner (arm D) for merging from an ending lane. Arms: A no margin, B constant
margin, C measured margin, D bicycle NLP. The design document is `DESIGN.md`
(v7.0); open tasks are in its section 11. All values come from the lecture,
cited papers, or exiD measurements (`config/constants.md`). Pass criteria S1–S8
are in `DESIGN.md` section 9.4 (declared in v5.0, unchanged) and must not be
changed after seeing results.

## 2. Hard rules

1. **Core code is owner-reviewed.** Do not modify anything under `src/`,
   `config/`, `scenarios/`, `Makefile`, `conftest.py`, `pyproject.toml`,
   `requirements.lock`, `Dockerfile`, or any existing file under `tests/`.
   If a change there seems necessary, write a proposal (section 4) and stop.
2. **No new numbers.** Never introduce a parameter, threshold, candidate set or
   constant in code. Every value must already be in `config/constants.md` with
   its source. If you need a value, propose it with the source: paper + page or
   table + the quoted value, or the exact measurement command.
3. **Held-out discipline.** Only design seeds `0–249` may be run. Never run the
   held-out seeds `1000–1299`. Never run the funnel hold-out `7000–7059` or any
   other reserved range unless the owner asks in writing in the task.
4. **No result-driven changes.** If an experiment fails or is inconclusive,
   report it exactly as it came out. Do not change the method, a threshold, a
   rank or the seed set and run again until it passes. Do not add more seeds
   after an inconclusive result. Ask first.
5. **No hand-made scenarios as results.** Demos may exist only if labelled
   "demo" and kept out of every results table and claim.
6. **exiD licence.** Never commit raw data (`data/`, `*_tracks.csv`,
   `*_tracksMeta.csv`, `*_recordingMeta.csv`) or anything with per-track rows.
   Only summary statistics are allowed.
7. **Reproducible results only.** Every number in `results/` must come from a
   committed command run on committed code. The result file must start with:
   the git commit hash, the exact command, the seeds, and the config files used.
   Never report numbers produced by uncommitted or older code.
8. **Small PRs.** One task per PR, at most ~300 changed lines (generated tables
   excluded). Branch from `main`, never push to `main`, never build on another
   unmerged PR's branch (PR #1 is on hold — do not build on it).
9. **Tests.** Never delete, skip or weaken a test, and never edit a test to make
   it pass. `make test` must pass before opening a PR.
10. **Names and files.** Use descriptive names (`margin_exceedance_table.py`),
    not session labels (`stage7`, `C2`, `D2`, `v2`). No notes in the repository
    root. Do not force-add files that `.gitignore` excludes.
11. **Scope.** CARLA/Autoware, learned candidate proposals and camera
    perception are paused until the conclusion figure (`DESIGN.md` section
    9.5) is answered. Do not start new work on them (`DESIGN.md` section 11.4).

## 3. What you may do

| Task | Where | Notes |
|---|---|---|
| Run existing commands and summarise the output | `results/<YYYY-MM-DD>-<topic>.md` | design seeds only; header per rule 7 |
| Figures and tables from existing outputs | new files in `tools/plot_*.py`, images in `results/` | read outputs only; never import to change behaviour |
| Report / slide drafts | `docs/drafts/` | plain language; every number traceable to a results file |
| Literature search for sources of values | `docs/sources/<topic>.md` | full citation, link, page/table, quoted value |
| Small standalone tools (log summaries, checks) | new files in `tools/` + new `tests/test_tool_*.py` | must not change planner, traffic, margin or evaluation logic |
| Research ideas, design changes, bug reports | `docs/proposals/<YYYY-MM-DD>-<topic>.md` | problem, evidence (file:line), proposed change, expected effect, risks |

## 4. Proposal format (for anything outside section 3)

```
# <title>
Problem: what is wrong or missing, with file:line evidence.
Proposal: the change, in words. Do not include a patch to core files.
Values: any number needed, with its source (rule 2).
How to check: the test or measurement that would show it worked.
Risks: what could break; which S1–S8 criteria it touches.
```

## 5. How to run

Run from WSL/Linux (`Makefile` assumes it):

```
make venv     # once
make test     # must pass before every PR
make help     # list of available commands
```

## 6. PR description template (write it in plain Korean)

```
무엇을 했나:
왜:
다시 만드는 법: (명령어, 커밋, 사용한 seed)
바뀐 파일: (section 3 경로만 있어야 함)
확인 못 한 것 / 한계:
```
