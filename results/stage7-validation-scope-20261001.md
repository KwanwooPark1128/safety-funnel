# Stage 7 integration and validation scope — 2026-10-01

## Integrated software

The PR adds the accumulated working-copy changes since the team repository snapshot: surrounding-vehicle IDM traffic, gap acceptance and interaction records, A/B/C uncertainty margins, the bicycle-NLP D planner, actual-trajectory constraint auditing, batch evaluation, configuration, tests, and reproduction tools. The exiD dataset itself is not included.

## Completed saved-data comparisons

- B selection: 1,250/1,250 cases (250 design seeds × five fixed margins). The declared contact/emergency screen selects 0.5 m provisionally. That candidate has 206 merges, 23 unresolved traffic emergencies, 20 unresolved planning emergencies, one off-road outcome, zero observed contacts, and zero void runs. This is not a safety optimum.
- A/B/C/D: 96/96 rows (12 design seeds × two traffic modes × four arms): 80 merges, 16 unresolved emergencies, zero observed ego or background contacts, and zero voids. All six Holm-adjusted paired tests report p=1.0. The 12 design seeds overlap the B selection set, so this is not independent held-out evidence. The records use the original frozen-v2 comparison source; they do not establish results for the later hardened D checker. See the accompanying comparison report for per-arm outcomes and provenance limits.
- The full row-level B and A/C/D JSONL files are retained outside this PR. Their SHA-256 values and B summary are recorded here and in the B summary JSON; raw exiD data is not redistributed.

B comparison log SHA-256: be5723fa119be02b36103eb8f8a65a51f841b0f5b1d9cdc77e936b83d57a7d0a
A/C/D comparison log SHA-256: 05983d3b1140b74dc367a433d7042683c53e843ab49c7ec95068f9d65893794e

## Scoped margin validation

- C2: 400 fresh fixed-plan validations. With exact initial truth and zero computation delay, longitudinal exceedance was 1/400 and lateral exceedance 2/400. One-sided 95% upper bounds were 1.18043% and 1.56552%, below the declared 1.66667% per-axis target.
- D2: separate additional 1,600 fixed-plan validations. Longitudinal exceedance was 16/1,600 (1.00%) and lateral exceedance 12/1,600 (0.75%); one-sided 95% upper bounds were 1.51488% and 1.21233%, below that target. This does not combine the earlier 400 cases.
- These checks do not validate measurement error at release, noisy closed-loop replanning, real traffic, full-plan safety, or real-time behavior.

## Traffic interaction example

A controlled courtesy scenario demonstrates one conditional planner response: with yielding enabled, the ego merged at 8.34 s and remained stable for 3.10 s; the matched no-yield run ended in an unresolved traffic emergency. At 0.25 s injected delay both enabled and disabled cases merged, so yielding is not shown to be necessary in every case. This is a representative engineered example, not a population success rate. General handling of a fast, non-yielding rear vehicle remains incomplete.

## Verification recorded on the final local checkpoint

The final checkpoint recorded python -m pytest -q: 509 passed in 123.65 s. A small B/C/D reproduction also merged once per arm under one reactive, zero-delay, no-noise case; B=2 m was a development override, not the selected B value. These records were made on the Windows Python 3.12 working copy. The PR does not claim that the WSL/Linux clean-checkout gate, team laptop, host-specific latency calibration, or CARLA has been verified.

## Remaining work

The final 300-seed holdout was not run. Statistical superiority, fault attribution, broad non-cooperative interaction performance, noisy/receding-horizon margin coverage, host wall-time calibration, Linux/laptop reproduction, ML training, and CARLA demonstration remain unverified or future work.