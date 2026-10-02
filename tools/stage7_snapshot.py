"""Create a protected source snapshot and content manifest, without a ZIP."""
from pathlib import Path
import argparse
import hashlib
import json
import shutil
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[1]


def snapshot(destination, source=ROOT):
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if destination.exists() or source == destination or source in destination.parents:
        raise ValueError('destination must be new and outside source')
    shutil.copytree(source, destination, ignore=shutil.ignore_patterns(
        '__pycache__', '.pytest_cache', '.git', '.vscode', 'results', '*.pyc'))
    hashes = {p.relative_to(destination).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted(destination.rglob('*')) if p.is_file()}
    manifest = {'created_utc': datetime.now(timezone.utc).isoformat(),
                'source': str(source), 'destination': str(destination), 'sha256': hashes}
    (destination / 'STAGE7_SOURCE_MANIFEST.json').write_text(
        json.dumps(manifest, indent=2), encoding='utf-8')
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--destination', type=Path, required=True)
    args = parser.parse_args()
    manifest = snapshot(args.destination)
    print(f"snapshot {len(manifest['sha256'])} files -> {args.destination}")
