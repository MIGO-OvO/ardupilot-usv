"""Reproduce the paired survey experiment and independent authority checks on Linux SITL."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

from score import check, write_csv
from study import GROUPS, score

HERE = Path(__file__).resolve().parent
EXTRA = 'mag_late mag_flicker dir_clear all_clear transient turn heel mixed squall wind_step'


def execute(root, jobs):
    def launch(name, binary, speedup, *args):
        subprocess.run([sys.executable, '-B', HERE / 'run.py', root / binary, root / name,
                        '--instance', '3', '--jobs', str(jobs), '--speedup', str(speedup), *args], check=True)

    for name, (cases, variants, count) in GROUPS.items():
        binary = {'stock': 'original-bin', 'previous': 'previous-bin'}.get(name, 'dev-bin')
        launch(name, binary, 35, '--cases', *cases.split(), '--variants', *variants.split(), '--repeat', str(count))
    launch('extended', 'dev-bin', 35, '--cases', *EXTRA.split(), '--variants', 'track', 'survey')
    launch('stress', 'dev-bin', 35, '--cases', 'mag_repeat', '--variants', 'pid', 'survey', '--repeat', '12')
    launch('takeovers', 'dev-bin', 15, '--variants', 'survey', '--takeovers')
    launch('cancel', 'dev-bin', 10, '--interruptions')


def authority(root, out):
    rows = []
    digest = json.loads((root / 'main/slow-survey-0/run.json').read_text())['sha256']

    def verify(batch, case, variant, rep, outcome, *, takeover=None, interrupt=None):
        path = root / batch / f'{case}-{variant}-{rep}'
        meta = json.loads((path / 'run.json').read_text())
        expected = dict(case=case, variant=variant, repeat=rep, outcome=outcome,
                        takeover=takeover, interrupt=interrupt, sha256=digest)
        check(all(meta[k] == v for k, v in expected.items()), str(path))
        events = json.loads((path / 'events.json').read_text())
        resumed = sum('resuming AUTO' in str(e) for e in events)
        check(resumed <= 1, str(path))
        if batch in ('takeovers', 'cancel'):
            check(not resumed and any('AUTO paused' in str(e) for e in events), str(path))
        if case in ('dir_clear', 'all_clear', 'transient') and variant == 'survey':
            check(resumed and any('progress verified' in str(e) for e in events), str(path))
        rows.append(dict(batch=batch, resumed=resumed, **expected))

    for case in EXTRA.split():
        for variant in ('track', 'survey'):
            transient = case in ('dir_clear', 'all_clear', 'transient')
            stop = case in ('mag_late', 'mag_flicker') or (variant == 'track' and transient)
            verify('extended', case, variant, 0, 'hold' if stop else 'reached')
    for i in range(12):
        for variant in ('pid', 'survey'):
            verify('stress', 'mag_repeat', variant, i, 'hold')
    for i, mode in enumerate((0, 4, 5, 11, 15)):
        verify('takeovers', 'mag_clear', 'survey', i, 'takeover', takeover=mode)
    for i, change in enumerate(('edit', 'disarm', 'disable', 'options')):
        verify('cancel', 'mag_clear', 'survey', i, 'hold', interrupt=change)
    write_csv(out / 'supplement.csv', rows)
    print(len(rows), 'supplementary trials checked')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('results', type=Path)
    parser.add_argument('--jobs', type=int, default=8)
    parser.add_argument('--rescore', action='store_true', help='use existing data, do not launch SITL')
    args = parser.parse_args()
    if not args.rescore:
        execute(args.root, args.jobs)
    score(args.root, args.results)
    authority(args.root, args.results)
    subprocess.run([sys.executable, '-B', HERE / 'logcheck.py', args.root, args.results / 'dataflash.csv'], check=True)
    subprocess.run([sys.executable, '-B', HERE / 'figures.py', args.root, args.results], check=True)
