from copy import deepcopy
import json

import pytest

from src.eval.batch import DesignCase, run_design_case
from src.sim.loop import LoopConfig
from tools.audit_stage6 import audit_file, verify_trace
from tools.design_batch import signature


@pytest.fixture(scope="module")
def paired_rows():
    run_signature, digests, runtime = signature({"test": "stage6_evidence_integrity"})
    rows = []
    for mode in ("reactive", "non_reactive"):
        row = run_design_case(DesignCase(0, mode, "A"),
                              cfg=LoopConfig(seed=0, t_max=0.1),
                              include_interaction_trace=True)
        row.update(run_signature=run_signature, input_sha256=digests,
                   runtime_versions=runtime)
        rows.append(row)
    return rows


def write_rows(tmp_path, rows):
    path = tmp_path / "evidence.jsonl"
    path.write_text("\n".join(json.dumps(row, allow_nan=False) for row in rows), encoding="utf-8")
    return path


def test_saved_raw_trace_recomputes_and_pairs_successfully(tmp_path, paired_rows):
    result = audit_file(write_rows(tmp_path, paired_rows), require_current=True)
    assert result["status"] == "pass"
    assert result["candidate_evaluations_verified"] > 0
    assert result["paired_shadow_samples_verified"] > 0
    assert result["source_mismatches"] == []


def test_tampered_summary_fails_instead_of_becoming_evidence(paired_rows):
    row = deepcopy(paired_rows[0])
    row["interaction_summary"]["interaction_negotiation_success"] = True
    with pytest.raises(ValueError, match="recomputed interaction summary differs"):
        verify_trace(row)


def test_paired_initial_state_hash_mismatch_is_rejected(tmp_path, paired_rows):
    rows = deepcopy(paired_rows)
    rows[1]["initial_state_sha256"] = "0" * 64
    with pytest.raises(ValueError, match="paired initial states differ"):
        audit_file(write_rows(tmp_path, rows))


def test_compact_summary_without_gap_samples_keeps_statistics_unavailable(tmp_path, paired_rows):
    rows = deepcopy(paired_rows)
    for row in rows:
        del row["interaction_trace"]
        row["interaction_summary"] = {key: value for key, value in row["interaction_summary"].items()
                                      if not isinstance(value, (list, tuple))}
    result = audit_file(write_rows(tmp_path, rows))
    assert result["rows"][0]["available_snapshot_gap_m"] is None
    assert result["rows"][0]["accepted_candidate_min_checked_gap_m"] is None
