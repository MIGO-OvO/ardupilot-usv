"""Cross-check the DataFlash evidence against the independent SITL trace."""
import argparse
import json
from pathlib import Path

import numpy as np
from pymavlink import DFReader

from field import stream
from score import check, write_csv


def readback(folder):
    meta = json.loads((folder / 'run.json').read_text())
    log = DFReader.DFReader_binary(str(next((folder / 'logs').glob('*.BIN'))))
    pm = stream(log, 'PM', 'TimeUS LR NLon NL MaxT InE ErC')
    check(not pm[:, 5:].any(), f'internal error {folder}')
    row = dict(run=folder.name, batch=folder.parent.name, lr_hz=np.median(pm[:, 1]), long=int(pm[:, 2].sum()),
               cycles=int(pm[:, 3].sum()), max_us=int(pm[:, 4].max()), count=0, phases='', reasons='', peak_ff=0)
    active = 'USVN' in log.name_to_id and log.counts[log.name_to_id['USVN']] > 0
    check(active == (meta['variant'] not in ('base', 'no_i', 'field', 'previous')), f'logging gate {folder}')
    if active:
        nav = stream(log, 'USVN', 'TimeUS WP M Q Why Ph XT V R VI RI FF SM DY Eff W')
        check(np.all(np.isfinite(nav)), f'non-finite USVN {folder}')
        check(np.all(nav[:, 2] == (2 if meta['variant'] == 'pid' else 3)), f'wrong mode {folder}')
        phases = set(nav[:, 5].astype(int))
        reasons = set(nav[:, 4].astype(int))
        check(np.all(abs(nav[:, 15]) <= 1.00001), f'blend {folder}')
        if meta['variant'] in ('track', 'survey'):
            check(not nav[:, 11].any(), f'unrequested differential trim {folder}')
        if meta['variant'] == 'survey' and meta['case'] in ('mag_clear', 'jam') and not meta.get('interrupt') \
                and meta.get('takeover') is None:
            check({0, 1, 3} <= phases, f'missing recovery state {folder}')
        row.update(count=len(nav), phases=','.join(map(str, sorted(phases))), reasons=','.join(map(str, sorted(reasons))),
                   peak_ff=float(abs(nav[:, 11]).max()))
    return row


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    rows = [readback(p.parent) for batch in ('main', 'stock', 'previous', 'ablation', 'repeat')
            for p in sorted((args.root / batch).glob('*/run.json'))]
    write_csv(args.out, rows)
    print(len(rows), 'DataFlash logs;', sum(r['count'] for r in rows), 'USVN records')
