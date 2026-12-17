"""Keep driver-judged lap results alongside immutable LoopTrial recordings.

Local files only. A drive may include a coast or extra travel after the line,
so the reported lap time must come from a person or an external timer.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import re
from statistics import median
import sys
from tempfile import NamedTemporaryFile

from looptrial import engine

OUTCOMES = ('valid', 'tyre', 'cross', 'dnf', 'other')


def key(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def reviewed(run_id):
    if not re.fullmatch('[0-9a-f]{32}', run_id):
        raise ValueError('Use the 32-character id from pit collect or LoopTrial last_run.')
    _, run = engine.load_record(run_id)
    if (run.get('id') != run_id or run.get('device') != 'carcheck' or run.get('action') != 'last_run'
            or run.get('status') != 'completed' or not run.get('recording')):
        raise ValueError(f'{run_id} is not a completed CarCheck last_run.')
    if run.get("segment",1)>1:
        raise ValueError("This is a partial training segment. Time a separate, complete validation lap.")
    check = engine.review(run_id)
    if not check['recomputed'] or not check['metrics']['drive_samples']:
        raise ValueError(f'{run_id} has no verified driving samples.')
    signature = key([run['instance'], run['recording'], check['samples_sha256']])
    return run, check, signature


def label(run_id, batch, direction, result, seconds=None, note='', replace=False):
    batch = batch.strip()
    if not batch or direction not in ('A', 'B') or result not in OUTCOMES:
        raise ValueError('Specify comparable track conditions, direction A/B and a judged result.')
    if result == 'valid':
        if seconds is None or not math.isfinite(seconds) or seconds <= 0:
            raise ValueError('Supply a positive external lap time for a judged valid lap.')
    elif seconds is not None:
        raise ValueError('Only valid laps can be timed for ranking. Use --note for observations.')
    run, check, signature = reviewed(run_id)
    folder = engine.home() / 'laps'
    folder.mkdir(parents=True, exist_ok=True)
    dest = folder / (signature + '.json')
    mark = dict(id=run_id, batch=batch, direction=direction, result=result, seconds=seconds,
                note=note, config=key([run['version'], check['setup'], check['parameters']]))
    with NamedTemporaryFile(dir=folder, delete=False, mode='w', encoding='utf-8') as f:
        temp = Path(f.name)
        json.dump(mark, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')
    try:
        if replace:
            temp.replace(dest)
        else:
            # Windows rename refuses replacement, including on exFAT.
            # POSIX rename replaces the target, so use link there.
            try:
                if os.name == 'nt':
                    temp.rename(dest)
                else:
                    os.link(temp, dest)
            except FileExistsError:
                raise ValueError('This drive has already been scored. Use --replace to correct the label.') from None
    finally:
        temp.unlink(missing_ok=True)
    return mark


def table(batch):
    groups = {}
    for file in sorted((engine.home() / 'laps').glob('*.json')):
        mark = json.loads(file.read_text(encoding='utf-8'))
        if mark['batch'] != batch.strip():
            continue
        run, check, signature = reviewed(mark['id'])
        config = key([run['version'], check['setup'], check['parameters']])
        if file.stem != signature or config != mark['config']:
            raise ValueError(f'Recording or setup differs for {mark["id"]}. Check the original log.')
        group = groups.setdefault((run['instance'], config, mark['direction']), dict(
            vehicle=run['instance'], setup=check['setup'], parameters=check['parameters'],
            direction=mark['direction'], attempts=[]))
        m = check['metrics']
        attempt = {k: mark[k] for k in ('id', 'result', 'seconds', 'note')}
        attempt.update(recorded_s=m['duration_s'], fault=bool(m['fault']), error_p95=m.get('error_p95'))
        if mark['seconds'] is not None and mark['seconds'] > m['duration_s']:
            attempt['check_timing'] = 'Timed lap exceeds onboard duration. Confirm timer and run id.'
        group['attempts'].append(attempt)
    for item in groups.values():
        rows = item['attempts']
        times = [r['seconds'] for r in rows if r['result'] == 'valid']
        item.update(valid=len(times), total=len(rows), results=dict(Counter(r['result'] for r in rows)),
                    best_s=min(times) if times else None, median_s=median(times) if times else None)
    return sorted(groups.values(), key=lambda item: item['best_s'] or math.inf)


def main():
    root = Path(__file__).resolve().parents[1]
    os.environ.setdefault('LOOPTRIAL_HOME', str(root / 'lab'))
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action', required=True)
    add = sub.add_parser('add', help='Score one drive after visual inspection')
    add.add_argument('run_id')
    add.add_argument('--batch', required=True, help='Same layout, start and comparable test conditions')
    add.add_argument('--direction', choices=('A','B'), required=True)
    add.add_argument('--result', choices=OUTCOMES, required=True)
    add.add_argument('--seconds', type=float, help='External lap time, only for valid laps')
    add.add_argument('--note', default='')
    add.add_argument('--replace', action='store_true', help='Correct a previously entered label')
    show = sub.add_parser('show')
    show.add_argument('--batch', required=True)
    args = vars(parser.parse_args())
    action = args.pop('action')
    rows = label(**args) if action == 'add' else table(**args)
    print(json.dumps(rows, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, engine.Problem) as error:
        sys.exit(str(error))
