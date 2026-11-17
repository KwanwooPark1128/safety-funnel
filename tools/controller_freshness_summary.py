"""Audit archived ROS reply JSONL without loading a planner or starting ROS."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path


def summarize(path):
    path = Path(path)
    raw = path.read_bytes()
    seen, accepted_frames, rejected_frames = set(), [], []
    statuses = Counter()
    wall_total = 0.0
    for line_number, line in enumerate(raw.splitlines(), 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
            frame, reply, wall = row['frame'], row['reply'], row['wall_s']
            accepted = reply['freshness']['accepted']
            status = reply['controller_output_status']
            if type(frame) is not int or frame in seen:
                raise ValueError('frame must be a unique integer')
            if type(reply['frame']) is not int or reply['frame'] != frame:
                raise ValueError('request/reply frame mismatch')
            if type(accepted) is not bool:
                raise ValueError('freshness.accepted must be a boolean')
            if not isinstance(status, str) or not status:
                raise ValueError('missing controller output status')
            if type(wall) not in (int, float) or not math.isfinite(wall) or wall < 0:
                raise ValueError('wall_s must be finite and nonnegative')
            if accepted and (status != 'fresh' or reply.get('status') != 'ok'):
                raise ValueError('accepted reply contradicts transport/output status')
            seen.add(frame)
            statuses[status] += 1
            (accepted_frames if accepted else rejected_frames).append(frame)
            wall_total += wall
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f'{path}:{line_number}: {error}') from error
    if not seen:
        raise ValueError(f'{path}: no reply rows')
    return {
        'schema': 'controller_freshness_summary_v1',
        'input_sha256': hashlib.sha256(raw).hexdigest(),
        'reply_count': len(seen),
        'accepted_count': len(accepted_frames),
        'rejected_count': len(rejected_frames),
        'rejected_frames': rejected_frames,
        'controller_output_status_counts': dict(sorted(statuses.items())),
        'response_wall_total_s': wall_total,
        'scope': 'archived reply audit; no plant, merge, deadline or safety claim',
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('replies', type=Path)
    args = parser.parse_args()
    try:
        result = summarize(args.replies)
    except (OSError, ValueError) as error:
        parser.exit(2, f'{error}\n')
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
