"""Make vector and 300 dpi figures from the complete scored run, without smoothing."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from run import GRID  # noqa: E402

STYLES = {'field': ('Recorded revision', '#545c67', '--'), 'base': ('Standard', '#555e69', '--'),
          'pid': ('Mode 2', '#c36321', '-.'), 'survey': ('Mode 3', '#00796c', '-')}
plt.rcParams.update({'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.titleweight': 'bold', 'axes.titlelocation': 'left', 'pdf.fonttype': 42,
                     'axes.labelcolor': '#202b34', 'axes.titlecolor': '#162d40', 'svg.fonttype': 'none',
                     'axes.grid': True, 'grid.color': '#e6ebef', 'grid.linewidth': 0.6, 'axes.axisbelow': True})


def save(fig, out, name):
    for suffix in ('.pdf', '.svg', '.png'):
        fig.savefig(out/(name + suffix), dpi=300, bbox_inches='tight', facecolor='white')
    plt.close(fig)


def traces(root, out):
    fig, ax = plt.subplots(2, 2, figsize=(10.2, 6.2), layout='constrained')
    for panel, case, title, key, unit in zip(ax.flat, ['slow_step', 'scatter', 'reverse', 'grid'],
                                             ['a   Beam wind, 0.1 m/s', 'b   GNSS error, 0.2 m/s',
                                              'c   Opposite initial heading', 'd   Five-leg route'],
                                             ['e', 'rate', 'n', 'grid'],
                                             ['Cross-track error (m)', 'Yaw rate (deg/s)', 'North (m)', 'North (m)']):
        panel.set_title(title)
        for v in ('field', 'pid', 'survey'):
            label, color, ls = STYLES[v]
            directory = root / ('stock' if v == 'field' else 'main') / f'{case}-{v}-0'
            d = np.genfromtxt(directory / 'truth.csv', names=True, delimiter=',')
            x, y = (d['e'], d['n']) if key == 'grid' else (d['t'], d[key])
            panel.plot(x, y, color=color, lw=1.15, ls=ls, label=label)
        panel.set(xlabel='East (m)' if key == 'grid' else 'Time since first drive (s)', ylabel=unit)
        if key == 'grid':
            n, e = zip(*GRID)
            panel.plot(e, n, 'o:', lw=0.8, ms=3, color='black', label='Mission')
            panel.axis('equal')
            panel.legend(frameon=False, loc='center left', bbox_to_anchor=(1, 0.5))
        elif case == 'slow_step':
            panel.axvspan(12, 42, color='#bdd5e3', alpha=0.45, lw=0)
            panel.set_xlim(0, 120)
        elif case == 'scatter':
            panel.set_xlim(20, 70)
    save(fig, out, 'tracking')
    fig, axes = plt.subplots(2, 2, figsize=(10.2, 5.5), layout='constrained', sharex='col')
    for col, case in enumerate(('jam', 'mag_clear')):
        path = root / 'main' / f'{case}-survey-0'
        d = np.genfromtxt(path/'truth.csv', names=True, delimiter=',')
        q = np.genfromtxt(path/'nav.csv', names=True, delimiter=',')
        nt = q['sim_s'] - d['sim_s'][0]
        a, b = axes[:, col]
        a.set_title(['a   Locked thrust, released at 21 s', 'b   Field disturbance, cleared at 23 s'][col])
        a.plot(d['t'], d['rate'], color='#00796c', label='Hull')
        a.plot(nt, q['command'], color='#c36321', lw=1, label='Demand', ls='--')
        b.plot(d['t'], d['left'], color='#386698', label='Left')
        b.plot(d['t'], d['right'], color='#ae4c26', label='Right', ls='--')
        for p in (a, b):
            p.axvspan(*[(8, 21), (20, 23)][col], color='#acb9c3', lw=0, alpha=0.26)
            for flag, color in zip(('waiting', 'verify'), ('#d59f22', '#008a81')):
                mask = q[flag] > 0
                p.axvspan(nt[mask][0], nt[mask][-1], color=color, lw=0, alpha=0.15)
            p.legend(frameon=False, ncol=2, loc='upper right')
            p.set_xlim(5, 40)
        a.set_ylabel('Yaw rate (deg/s)')
        b.set(xlabel='Time since first drive (s)', ylabel='Command (µs)')
    fig.supxlabel('Grey = injection     Amber = neutral observation     Green = correction and progress check', fontsize=9)
    save(fig, out, 'recovery')


def paired(table, out):
    names = ['slow_wind', 'slow_step', 'noisy', 'wind', 'gust', 'current']
    labels = ['Slow wind', 'Wind step', 'Velocity noise', 'Beam wind', 'Gust', 'Current']
    fig, axes = plt.subplots(2, 2, figsize=(10.2, 6.3), layout='constrained')
    for ax, key, title in zip(axes.flat, ['rmse_m', 'yaw_deg', 'speed_rmse_mps', 'differential_tv_us_s'],
                              ['a   Cross-track RMSE (m)', 'b   Absolute rotation (deg)',
                               'c   Along-track speed RMSE (m/s)', 'd   Differential PWM variation (µs/s)']):
        for shift, v in enumerate(('base', 'pid', 'survey')):
            label, color, _ = STYLES[v]
            samples = np.array([[float(r[key]) for r in table if r['case'] == c and r['variant'] == v
                                 and r['group'] == 'repeat'] for c in names])
            middle = np.median(samples, axis=1)
            x = np.arange(len(names)) + 0.2 * (shift - 1)
            ax.errorbar(x, middle, yerr=[middle-samples.min(axis=1), samples.max(axis=1)-middle], fmt='o',
                        capsize=2.6, ms=4.5, color=color, lw=1.2, label=label)
        ax.set_title(title)
        ax.set_xticks(range(len(names)), labels, rotation=22, ha='right')
        ax.set_ylim(bottom=0)
    axes[0, 1].legend(frameon=False)
    fig.supxlabel('Points show the median. Whiskers span the minimum and maximum of three paired trials.', fontsize=9)
    save(fig, out, 'paired')


def incident(source, out):
    data = np.genfromtxt(source, names=True, delimiter=',')
    fig, axes = plt.subplots(4, 2, layout='constrained', figsize=(10.2, 7.8), sharex='col')
    panels = [('field', 'Field (mG)', None), ('WpDist', 'WP distance (m)', None),
              ('request', 'Yaw rate (deg/s)', 'rate'), ('C1', 'PWM (µs)', 'C3')]
    for col, center in enumerate((1073.490749, 3835.290580)):
        t = data['us'] * 1e-6 - center
        mask = (t > -55) & (t < 60)
        axes[0, col].set_title(f'{"ab"[col]}   ATT transition at boot time {center:.3f} s')
        for ax, (key, label, other) in zip(axes[:, col], panels):
            ax.axvline(0, ls=':', color='#414853', lw=1.2)
            values = data[key].copy()
            if key == 'WpDist':
                values[(data['mode'] != 10) | (np.diff(data['wp'], prepend=0) != 0)] = np.nan
            ax.plot(t[mask], values[mask], label=key, color='#00796c', lw=1)
            if other:
                ax.plot(t[mask], data[other][mask], label=other, color='#c36321', lw=0.9, ls='--')
                ax.legend(ncol=2, frameon=False, fontsize=8, loc='upper right')
            ax.set(ylabel=label, xlim=(-55, 60))
        axes[-1, col].set_xlabel('Time relative to ATT transition (s)')
    fig.supxlabel('DataFlash · 25 Dec 2026     request = STER.DesTurnRate     rate = STER.TurnRate', fontsize=9)
    save(fig, out, 'incident')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('results', type=Path)
    args = parser.parse_args()
    folder = args.results / 'figures'
    folder.mkdir(exist_ok=True)
    traces(args.root, folder)
    source = args.results / 'field/2026-12-25.csv'
    if source.exists():
        incident(source, folder)
    with (args.results / 'runs.csv').open() as file:
        paired(list(csv.DictReader(file)), folder)
