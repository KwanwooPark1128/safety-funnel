"""Recording-disjoint internal check of exiD constant-velocity prediction error.

This reads the original exiD v2.1 ZIP directly, one recording at a time.  It
uses the eligible-start and displacement-error definitions of exid_prediction.py:
target-lane lanelet at a 1 s start, at least 7 s of track remaining, current
lonVelocity >= 1 m/s, and e(tau) = traveledDistance(t+tau) -
traveledDistance(t) - lonVelocity(t)*tau for tau = 1..7 s.

The split below was fixed before this script's evaluation, but the original
project already used ALL 18 recordings to choose CV over IDM and to create
config/prediction_error.yaml.  Thus these results are an internal, recording-
disjoint re-analysis, not a strictly blind or external validation.  The
epsilon/3 quantiles are a candidate prediction component; this tool never
changes the running C margin configuration.

Only summary statistics are written.  exiD tracks stay in the source ZIP and
must not be redistributed under the dataset licence.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import io
import json
import re
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from datetime import date
from pathlib import Path
from zipfile import ZipFile
import xml.etree.ElementTree as ET

import numpy as np
import yaml


CALIBRATION_RECORDINGS = (4, 9, 19, 24, 29, 39, 49, 54, 69, 79, 84)
VALIDATION_RECORDINGS = (14, 34, 44, 59, 64, 74, 89)
LEGACY_PREDICTION_RECORDINGS = tuple(range(4, 90, 5))
HORIZONS_S = (1, 2, 3, 4, 5, 6, 7)
EPSILONS = (0.20, 0.10, 0.05, 0.01)
SPLIT_STATUS = "internal_recording_disjoint_not_blind"

assert set(CALIBRATION_RECORDINGS).isdisjoint(VALIDATION_RECORDINGS)
assert tuple(sorted(CALIBRATION_RECORDINGS + VALIDATION_RECORDINGS)) == LEGACY_PREDICTION_RECORDINGS


@dataclass(frozen=True)
class RecordingErrors:
    recording_id: int
    location_id: int
    absolute_error_m: np.ndarray  # one row per eligible start, 1..7 s columns


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(8 * 1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _target_lanelets(archive: ZipFile, location: int) -> set[int]:
    """Match exid_prediction.target_lanelets without extracting map files."""
    matches = [name for name in archive.namelist()
               if re.fullmatch(rf"maps/lanelet2/{location}_[^/]+/[^/]+\.osm", name)]
    if len(matches) != 1:
        raise ValueError(f"expected one Lanelet2 map for location {location}, got {matches!r}")
    root = ET.parse(archive.open(matches[0])).getroot()
    kind: dict[int, str] = {}
    left: dict[int, int] = {}
    right: dict[int, int] = {}
    for relation in root.findall("relation"):
        tags = {tag.get("k"): tag.get("v") for tag in relation.findall("tag")}
        if tags.get("type") != "lanelet":
            continue
        lanelet = int(relation.get("id"))
        members = {member.get("role"): int(member.get("ref"))
                   for member in relation.findall("member")
                   if member.get("type") == "way"}
        left[lanelet], right[lanelet] = members["left"], members["right"]
        if tags.get("onramp") == "yes":
            kind[lanelet] = "onramp"
        elif tags.get("offramp") == "yes":
            kind[lanelet] = "offramp"
        elif tags.get("subtype") == "highway":
            kind[lanelet] = "mainline"
        else:
            kind[lanelet] = tags.get("subtype", "other")
    by_right: dict[int, list[int]] = defaultdict(list)
    for lanelet, boundary in right.items():
        by_right[boundary].append(lanelet)
    accel = {
        lanelet for lanelet, category in kind.items()
        if category == "onramp"
        and any(kind.get(neighbor) == "mainline"
                for neighbor in by_right[left[lanelet]])
    }
    accel_left = {left[lanelet] for lanelet in accel}
    return {lanelet for lanelet, category in kind.items()
            if category == "mainline" and right[lanelet] in accel_left}


def _recording_meta(archive: ZipFile, recording: int) -> dict[str, str]:
    name = f"data/{recording:02d}_recordingMeta.csv"
    with archive.open(name) as raw:
        rows = csv.DictReader(io.TextIOWrapper(raw, encoding="utf-8-sig"))
        return next(rows)


def _errors_from_columns(
    track_id: np.ndarray,
    lanelet_id: np.ndarray,
    velocity_mps: np.ndarray,
    traveled_distance_m: np.ndarray,
    *,
    fps: float,
    target_lanelets: set[int],
) -> np.ndarray:
    """Exact 7 s, 1 s-stride start rule and CV displacement error."""
    if fps <= 0 or not np.isfinite(fps):
        raise ValueError("recording frame rate must be positive and finite")
    if not (len(track_id) == len(lanelet_id) == len(velocity_mps)
            == len(traveled_distance_m)):
        raise ValueError("recording columns have unequal lengths")
    if not len(track_id):
        return np.empty((0, len(HORIZONS_S)), dtype=np.float64)
    first = np.flatnonzero(np.r_[True, track_id[1:] != track_id[:-1]])
    last = np.r_[first[1:], len(track_id)] - 1
    horizon = int(round(max(HORIZONS_S) * fps))
    stride = int(round(fps))
    if stride < 1:
        raise ValueError("recording frame rate rounds below one frame per second")
    parts: list[np.ndarray] = []
    for r0, r1 in zip(first, last):
        starts = np.arange(r0, r1 - horizon + 1, stride, dtype=np.int64)
        if not len(starts):
            continue
        valid = (np.isin(lanelet_id[starts], tuple(target_lanelets))
                 & np.isfinite(velocity_mps[starts])
                 & (velocity_mps[starts] >= 1.0))
        starts = starts[valid]
        if not len(starts):
            continue
        initial = traveled_distance_m[starts, None]
        offsets = np.array([int(round(tau * fps)) for tau in HORIZONS_S])
        elapsed = np.array(HORIZONS_S, dtype=np.float64)
        signed = (traveled_distance_m[starts[:, None] + offsets[None, :]]
                  - initial - velocity_mps[starts, None] * elapsed[None, :])
        if not np.all(np.isfinite(signed)):
            raise ValueError("non-finite CV displacement error in eligible starts")
        parts.append(np.abs(signed))
    return (np.concatenate(parts, axis=0) if parts
            else np.empty((0, len(HORIZONS_S)), dtype=np.float64))


def process_recording(job: tuple[str, int]) -> RecordingErrors:
    """Open only one track CSV; a worker never holds the whole release."""
    zip_path, recording = job
    with ZipFile(zip_path) as archive:
        meta = _recording_meta(archive, recording)
        location = int(meta["locationId"])
        targets = _target_lanelets(archive, location)
        name = f"data/{recording:02d}_tracks.csv"
        with archive.open(name) as stream:
            # Columns: trackId, lonVelocity, traveledDistance, laneletId.
            # exiD v2.1 numeric columns are complete on these fields.
            data = np.loadtxt(stream, delimiter=",", skiprows=1,
                              usecols=(1, 13, 17, 20), ndmin=2)
    errors = _errors_from_columns(
        data[:, 0].astype(np.int64), data[:, 3].astype(np.int64),
        data[:, 1], data[:, 2],
        fps=float(meta["frameRate"]), target_lanelets=targets,
    )
    return RecordingErrors(recording, location, errors)


def evaluate(records: list[RecordingErrors]) -> dict[str, object]:
    by_id = {record.recording_id: record for record in records}
    if set(by_id) != set(LEGACY_PREDICTION_RECORDINGS) or len(by_id) != len(records):
        raise ValueError("every predeclared recording must appear exactly once")
    calibration = [by_id[recording] for recording in CALIBRATION_RECORDINGS]
    validation = [by_id[recording] for recording in VALIDATION_RECORDINGS]
    if any(not record.absolute_error_m.size for record in records):
        raise ValueError("a predeclared recording has no eligible CV starts")
    train = np.concatenate([record.absolute_error_m for record in calibration])
    held = np.concatenate([record.absolute_error_m for record in validation])
    if train.shape[1] != len(HORIZONS_S) or held.shape[1] != len(HORIZONS_S):
        raise ValueError("error matrices must have one column per horizon")
    rows = []
    for epsilon in EPSILONS:
        quantile_percent = 100.0 * (1.0 - epsilon / 3.0)
        bounds = np.percentile(train, quantile_percent, axis=0)
        exceed = held > bounds[None, :]
        by_recording = []
        for record in validation:
            failures = record.absolute_error_m > bounds[None, :]
            by_recording.append({
                "recording_id": record.recording_id,
                "location_id": record.location_id,
                "eligible_starts": int(len(failures)),
                "exceedance_count_by_horizon": failures.sum(axis=0).astype(int).tolist(),
                "exceedance_rate_by_horizon": failures.mean(axis=0).tolist(),
                "any_of_1_to_7_s_exceedance_count": int(np.any(failures, axis=1).sum()),
                "any_of_1_to_7_s_exceedance_rate": float(np.any(failures, axis=1).mean()),
            })
        rows.append({
            "epsilon": epsilon,
            "per_source_exceedance_allocation": epsilon / 3.0,
            "calibration_percentile": quantile_percent,
            "calibration_abs_cv_error_quantile_m_by_horizon": bounds.tolist(),
            "validation_pooled_exceedance_count_by_horizon": exceed.sum(axis=0).astype(int).tolist(),
            "validation_pooled_exceedance_rate_by_horizon": exceed.mean(axis=0).tolist(),
            "validation_recording_macro_exceedance_rate_by_horizon": np.mean(
                [record["exceedance_rate_by_horizon"] for record in by_recording], axis=0
            ).tolist(),
            "validation_pooled_any_of_1_to_7_s_count": int(np.any(exceed, axis=1).sum()),
            "validation_pooled_any_of_1_to_7_s_rate": float(np.any(exceed, axis=1).mean()),
            "validation_recording_macro_any_of_1_to_7_s_rate": float(np.mean(
                [record["any_of_1_to_7_s_exceedance_rate"] for record in by_recording]
            )),
            "validation_by_recording": by_recording,
        })
    return {
        "split_status": SPLIT_STATUS,
        "calibration_recordings": list(CALIBRATION_RECORDINGS),
        "validation_recordings": list(VALIDATION_RECORDINGS),
        "calibration_eligible_starts": int(len(train)),
        "validation_eligible_starts": int(len(held)),
        "horizons_s": list(HORIZONS_S),
        "per_recording_eligible_starts": [
            {"recording_id": record.recording_id, "location_id": record.location_id,
             "split": "calibration" if record.recording_id in CALIBRATION_RECORDINGS
             else "validation", "count": int(len(record.absolute_error_m))}
            for record in sorted(records, key=lambda item: item.recording_id)
        ],
        "budgets": rows,
        "limitations": [
            "These recordings were already used to choose CV over IDM and in the earlier C budget; not strict blind validation.",
            "Starts within a recording overlap heavily and are not independent; pooled rates are descriptive. Recording macro rates retain the split unit.",
            "These longitudinal CV errors do not validate ego tracking, combined clearance, or whole-plan multi-actor safety.",
            "Location 5 has one legacy prediction recording (74), reserved for validation; treat it as a site-transfer stress stratum.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--zip", required=True, type=Path, help="local exiD v2.1 source ZIP")
    parser.add_argument("--output", required=True, type=Path, help="new summary JSON; never raw tracks")
    parser.add_argument("--config-output", required=True, type=Path,
                        help="new aggregate prediction component YAML; never raw tracks")
    parser.add_argument("--workers", type=int, choices=(1, 2), default=1)
    args = parser.parse_args()
    source = args.zip.resolve(strict=True)
    with ZipFile(source) as archive:
        version = archive.read("changelog.txt").decode("utf-8-sig").splitlines()[0].strip()
        if version != "v2.1":
            parser.error(f"expected exiD v2.1, found {version!r}")
        names = set(archive.namelist())
        missing = [f"data/{recording:02d}_tracks.csv"
                   for recording in LEGACY_PREDICTION_RECORDINGS
                   if f"data/{recording:02d}_tracks.csv" not in names]
        if missing:
            parser.error(f"missing recordings: {missing}")
    jobs = [(str(source), recording) for recording in LEGACY_PREDICTION_RECORDINGS]
    if args.workers == 1:
        records = [process_recording(job) for job in jobs]
    else:
        with ProcessPoolExecutor(max_workers=2) as pool:
            records = list(pool.map(process_recording, jobs))
    source_sha256 = _sha256(source)
    result = {
        "schema_version": 1,
        "generated_by": "tools/exid_prediction_split.py",
        "generated_on": date.today().isoformat(),
        "source_dataset": "exiD v2.1",
        "source_zip_sha256": source_sha256,
        "code_sha256": _sha256(Path(__file__)),
        "definition": (
            "target-lane lanelet, 1 s start stride, >=7 s remaining, lonVelocity>=1 m/s; "
            "|traveledDistance(t+tau)-traveledDistance(t)-lonVelocity(t)*tau|, tau=1..7 s"
        ),
        "quantile_method": "numpy.percentile default linear interpolation",
        "comparison": "strictly greater than calibration quantile",
        "workers": args.workers,
        **evaluate(records),
    }
    output = args.output.resolve()
    config_output = args.config_output.resolve()
    if output == config_output:
        parser.error("JSON evidence and YAML component must have different paths")
    if output.exists() or config_output.exists():
        parser.error("output paths must be new; previous evidence is immutable")
    validation_maxima = [
        {
            "epsilon": row["epsilon"],
            "max_pooled_pointwise_exceedance_rate": max(
                row["validation_pooled_exceedance_rate_by_horizon"]
            ),
            "max_recording_macro_pointwise_exceedance_rate": max(
                row["validation_recording_macro_exceedance_rate_by_horizon"]
            ),
        }
        for row in result["budgets"]
    ]
    observed_undercoverage = any(
        row["max_pooled_pointwise_exceedance_rate"] > row["epsilon"] / 3.0
        for row in validation_maxima
    )
    component = {
        "schema_version": 1,
        "generated_by": "tools/exid_prediction_split.py",
        "predictor": "constant_velocity",
        "status": SPLIT_STATUS,
        "validation_status": (
            "observed_undercoverage_against_epsilon_div_3" if observed_undercoverage
            else "no_observed_undercoverage_against_epsilon_div_3"
        ),
        "validation_max_pointwise_exceedance_rate_by_epsilon": validation_maxima,
        "source_zip_sha256": source_sha256,
        "calibration_recordings": list(CALIBRATION_RECORDINGS),
        "validation_recordings": list(VALIDATION_RECORDINGS),
        "calibration_starts": result["calibration_eligible_starts"],
        "validation_starts": result["validation_eligible_starts"],
        "rows": [
            {
                "epsilon": row["epsilon"],
                "quantile_percent_each_source": row["calibration_percentile"],
                "time_s": [0.0] + [float(tau) for tau in HORIZONS_S],
                "prediction_cv_m": [0.0] + row["calibration_abs_cv_error_quantile_m_by_horizon"],
            }
            for row in result["budgets"]
        ],
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    config_output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    with config_output.open("x", encoding="utf-8") as stream:
        yaml.safe_dump(component, stream, sort_keys=False, allow_unicode=True)
    print(json.dumps({
        "output": str(output),
        "config_output": str(config_output),
        "split_status": result["split_status"],
        "calibration_eligible_starts": result["calibration_eligible_starts"],
        "validation_eligible_starts": result["validation_eligible_starts"],
    }, ensure_ascii=False))


if __name__ == "__main__":
    main()
