"""Source ZIP and recording split contracts for the Stage-5 CV component."""
from __future__ import annotations

from pathlib import Path
from zipfile import ZipFile

import numpy as np
import pytest

from tools.exid_prediction_split import (
    CALIBRATION_RECORDINGS,
    LEGACY_PREDICTION_RECORDINGS,
    SPLIT_STATUS,
    VALIDATION_RECORDINGS,
    RecordingErrors,
    _errors_from_columns,
    _target_lanelets,
    evaluate,
    process_recording,
)


def test_predeclared_recording_groups_cover_legacy_source_without_overlap():
    assert set(CALIBRATION_RECORDINGS).isdisjoint(VALIDATION_RECORDINGS)
    assert sorted(CALIBRATION_RECORDINGS + VALIDATION_RECORDINGS) == list(
        LEGACY_PREDICTION_RECORDINGS
    )
    assert len(CALIBRATION_RECORDINGS) == 11
    assert len(VALIDATION_RECORDINGS) == 7
    assert "not_blind" in SPLIT_STATUS


def test_cv_errors_keep_original_one_second_stride_and_seven_second_horizon():
    fps = 25.0
    frame = np.arange(201)
    time = frame / fps
    errors = _errors_from_columns(
        np.zeros(len(frame), dtype=np.int64),
        np.full(len(frame), 10, dtype=np.int64),
        10.0 + time,
        10.0 * time + 0.5 * time**2,
        fps=fps,
        target_lanelets={10},
    )
    # A 201-frame track allows starts at frames 0 and 25 only.
    assert errors.shape == (2, 7)
    np.testing.assert_allclose(errors, np.tile(0.5 * np.arange(1, 8) ** 2, (2, 1)))
    assert _errors_from_columns(
        np.zeros(len(frame), dtype=np.int64),
        np.full(len(frame), 11, dtype=np.int64),
        np.full(len(frame), 10.0),
        10.0 * time,
        fps=fps,
        target_lanelets={10},
    ).shape == (0, 7)


def _synthetic_zip(path: Path) -> None:
    xml = (
        '<osm><way id="100"/><way id="200"/><way id="300"/>'
        '<relation id="10"><member type="way" ref="100" role="left"/>'
        '<member type="way" ref="200" role="right"/>'
        '<tag k="type" v="lanelet"/><tag k="subtype" v="highway"/></relation>'
        '<relation id="20"><member type="way" ref="200" role="left"/>'
        '<member type="way" ref="300" role="right"/>'
        '<tag k="type" v="lanelet"/><tag k="onramp" v="yes"/></relation></osm>'
    )
    header = [f"field_{i}" for i in range(21)]
    rows = [",".join(header)]
    for frame in range(201):
        values = ["0"] * 21
        values[1] = "0"  # trackId
        t = frame / 25
        values[13] = str(10 + t)  # lonVelocity
        values[17] = str(10 * t + 0.5 * t * t)  # traveledDistance
        values[20] = "10"  # target lanelet
        rows.append(",".join(values))
    with ZipFile(path, "w") as archive:
        archive.writestr("maps/lanelet2/0_test/location0.osm", xml)
        archive.writestr("data/04_recordingMeta.csv",
                         "recordingId,locationId,frameRate\n4,0,25\n")
        archive.writestr("data/04_tracks.csv", "\n".join(rows) + "\n")


def test_zip_stream_uses_target_lanelet_and_matches_cv_error_definition(tmp_path):
    source = tmp_path / "tiny-exid.zip"
    _synthetic_zip(source)
    with ZipFile(source) as archive:
        assert _target_lanelets(archive, 0) == {10}
    result = process_recording((str(source), 4))
    assert (result.recording_id, result.location_id) == (4, 0)
    assert result.absolute_error_m.shape == (2, 7)
    np.testing.assert_allclose(result.absolute_error_m,
                               np.tile(0.5 * np.arange(1, 8) ** 2, (2, 1)))


def test_epsilon_over_three_quantiles_and_validation_are_recording_disjoint():
    records = [
        RecordingErrors(recording, 0, np.full((2, 7), float(recording)))
        for recording in LEGACY_PREDICTION_RECORDINGS
    ]
    result = evaluate(records)
    assert result["calibration_eligible_starts"] == 22
    assert result["validation_eligible_starts"] == 14
    row = result["budgets"][0]
    assert row["calibration_percentile"] == pytest.approx(100 * (1 - .20 / 3))
    expected = np.percentile(
        np.concatenate([np.full(2, float(rec))
                        for rec in CALIBRATION_RECORDINGS]),
        100 * (1 - .20 / 3),
    )
    assert row["calibration_abs_cv_error_quantile_m_by_horizon"] == pytest.approx(
        [expected] * 7
    )
    expected_fails = sum(rec > expected for rec in VALIDATION_RECORDINGS) * 2
    assert row["validation_pooled_exceedance_count_by_horizon"] == [expected_fails] * 7
    assert row["validation_pooled_any_of_1_to_7_s_count"] == expected_fails
    assert result["split_status"] == SPLIT_STATUS
