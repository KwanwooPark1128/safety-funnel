import importlib.util
import json
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location(
    'freshness_summary',
    Path(__file__).resolve().parents[1] / 'tools/controller_freshness_summary.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def record(frame, accepted=True):
    return {'frame': frame, 'wall_s': 0.02, 'reply': {
        'frame': frame, 'status': 'ok',
        'controller_output_status': 'fresh' if accepted else 'stale',
        'freshness': {'accepted': accepted}}}


def write_rows(tmp_path, rows):
    path = tmp_path / 'replies.jsonl'
    path.write_text('\n'.join(json.dumps(row) for row in rows))
    return path


def test_rejected_reply_is_retained_in_total(tmp_path):
    result = module.summarize(write_rows(tmp_path, [record(60), record(62, False)]))
    assert result['reply_count'] == 2
    assert result['accepted_count'] == result['rejected_count'] == 1
    assert result['rejected_frames'] == [62]
    assert result['controller_output_status_counts'] == {'fresh': 1, 'stale': 1}
    assert len(result['input_sha256']) == 64


@pytest.mark.parametrize('case', ['duplicate', 'mismatch', 'missing', 'string_bool',
                                  'nan', 'contradiction', 'transport_error', 'empty'])
def test_invalid_evidence_fails_closed(tmp_path, case):
    rows = [record(60)]
    if case == 'duplicate':
        rows.append(record(60))
    elif case == 'mismatch':
        rows[0]['reply']['frame'] = 61
    elif case == 'missing':
        del rows[0]['reply']['freshness']
    elif case == 'string_bool':
        rows[0]['reply']['freshness']['accepted'] = 'true'
    elif case == 'nan':
        rows[0]['wall_s'] = float('nan')
    elif case == 'contradiction':
        rows[0]['reply']['controller_output_status'] = 'stale'
    elif case == 'transport_error':
        rows[0]['reply']['status'] = 'error'
    elif case == 'empty':
        rows = []
    with pytest.raises(ValueError):
        module.summarize(write_rows(tmp_path, rows))
