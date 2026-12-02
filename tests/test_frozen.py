"""The freeze holds: every file config/frozen_v1.yaml records a hash of is
still that file (DESIGN.md section 9.3). After the held-out run a change here
is reported, never made quietly."""
from __future__ import annotations

import hashlib
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
FROZEN = yaml.safe_load((REPO / "config" / "frozen_v1.yaml").read_text())
FILES = {
    ("margins", "sha256"): "config/margins.yaml",
    ("margins", "prediction_error_sha256"): "config/prediction_error.yaml",
    ("scenes", "exid_scenes_sha256"): "config/exid_scenes.yaml",
    ("scenes", "exid_merge_sha256"): "config/exid_merge.yaml",
    ("scenes", "idm_params_sha256"): "config/idm_params.yaml",
    ("scenes", "manifest_sha256"): "scenarios/manifest.yaml",
    ("evaluation", "rss_sha256"): "config/rss.yaml",
    ("environment", "requirements_lock_sha256"): "requirements.lock",
}


def test_every_frozen_file_is_unchanged():
    assert FROZEN["frozen"] is True and FROZEN["tuned_on"] == "design"
    for (section, key), path in FILES.items():
        digest = hashlib.sha256((REPO / path).read_bytes()).hexdigest()
        assert digest == FROZEN[section][key], f"{path} changed after the freeze"
