"""IEEE-sized figures for analyze_ekf.py --paper: one column wide (3.5 in), 8 pt Times-style
text, vector PDF with embedded TrueType fonts, no titles (they belong in the captions)."""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

import analyze_ekf as ekf_plots

COLUMN = 3.5  # [in] IEEE single-column width (two columns: 7.16 in)
STYLE = {
    'font.family': 'STIXGeneral', 'mathtext.fontset': 'stix', 'font.size': 8,
    'axes.labelsize': 8, 'xtick.labelsize': 8, 'ytick.labelsize': 8, 'legend.fontsize': 8,
    'axes.linewidth': 0.6, 'lines.linewidth': 1.0, 'grid.linewidth': 0.4, 'grid.alpha': 0.3, 'axes.grid': True,
    'legend.frameon': False, 'pdf.fonttype': 42,  # 42: TrueType; IEEE PDF eXpress rejects Type 3
}
TRUTH = dict(color=ekf_plots.TRUTH_COLOUR, lw=1.0)
EKF = dict(color=ekf_plots.EKF_COLOUR, lw=1.0, ls='--')  # dashed: still told apart printed in grey
ERRORS = (('ex', 'x error [m]'), ('ey', 'y error [m]'), ('eh', 'Heading error [deg]'))


def save(fig, path):
    fig.savefig(path)  # no bbox_inches='tight': it would change the width
    plt.close(fig)


def stacked(rows):
    """A column-wide figure of rows panels over time."""
    fig, ax = plt.subplots(rows, 1, figsize=(COLUMN, 1.15 * rows + 0.5), sharex=True, layout='constrained')
    ax[-1].set_xlabel('Time [s]')
    return fig, ax


def axes_figure(r, path):
    """x, y and heading over time, truth and EKF."""
    fig, ax = stacked(3)
    series = (('x [m]', r['gx'], r['ekf_xy'][:, 0]), ('y [m]', r['gy'], r['ekf_xy'][:, 1]),
              ('Heading [deg]', r['g_psi'], r['ex_psi']))
    for a, (label, truth, est) in zip(ax, series):
        a.plot(r['t'], truth, label='Ground truth', **TRUTH)
        a.plot(r['t'], est, label='EKF', **EKF)
        a.set_ylabel(label)
    fig.legend(*ax[0].get_legend_handles_labels(), loc='outside upper center', ncol=2)
    save(fig, path)


def trajectory_figure(r, path, pool, frame):
    """Top-down view: ground truth and EKF."""
    gt, ekf = r['gt_xy'], r['ekf_xy']
    walls, lo, hi = ekf_plots.pool_view(r, pool, frame)
    wide = hi[0] - lo[0] > hi[1] - lo[1]
    fig, ax = plt.subplots(figsize=(COLUMN, 2.4 if wide else 3.4), layout='constrained' if wide else None)
    ax.plot(*walls.T, color='0.3', lw=2, label='Pool wall')
    gaps = np.where(np.diff(r['gt_t']) > ekf_plots.TRUTH_GAP)[0] + 1
    ax.plot(*np.insert(gt, gaps, np.nan, axis=0).T, label='Ground truth', **TRUTH)
    ax.plot(*ekf.T, label='EKF', **EKF)
    ax.plot(*gt[0], 'o', color='k', ms=4, ls='', label='Start')
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect('equal')
    ax.set_xlabel(ekf_plots.AXES[frame][0])
    ax.set_ylabel(ekf_plots.AXES[frame][1])
    if wide:
        fig.legend(loc='outside lower center', ncol=4)
    else:  # placed by hand: constrained layout cuts off the y label of a tall equal-aspect plot
        fig.subplots_adjust(left=0.13, right=0.66, bottom=0.11, top=0.98)
        ax.set_anchor('W')
        fig.legend(loc='center right')
    save(fig, path)


def errors_figure(runs, names, styles, path):
    """x, y and heading error over time, every run overlaid."""
    fig, ax = stacked(3)
    for (_, r), name, style in zip(runs, names, styles):
        for a, (key, _) in zip(ax, ERRORS):
            a.plot(r['t'], r[key], lw=0.7, label=name, **style)
    for a, (_, label) in zip(ax, ERRORS):
        a.set_ylabel(label)
        a.axhline(0, color='k', lw=0.4)
    handles = dict(zip(*ax[0].get_legend_handles_labels()[::-1]))
    fig.legend(handles.values(), handles.keys(), loc='outside upper center', ncol=min(3, len(handles)))
    save(fig, path)


def save_all(out_dir, results, views, labels, pool):
    """All paper figures into out_dir/paper/. Runs are called Run 1, 2, ... in the order of
    the report's table; returns that list as text."""
    folder = os.path.join(out_dir, 'paper')
    os.makedirs(folder, exist_ok=True)
    keys = [(r['bag'], r['run']) for _, r in results]
    per_run = len(results) <= len(ekf_plots.RUN_COLOURS) * len(ekf_plots.RUN_STYLES)
    with plt.rc_context(STYLE):
        for frame, runs in views.items():
            suffix = '' if frame == 'map' else '_' + frame
            names, styles = [], []
            for label, r in runs:
                number = keys.index((r['bag'], r['run']))
                i = number if per_run else labels.index(label)
                group = f'{label}, ' if len(labels) > 1 else ''
                names.append(f'{group}run {number + 1}' if per_run else label)
                styles.append(dict(color=ekf_plots.RUN_COLOURS[i % len(ekf_plots.RUN_COLOURS)],
                                   ls=ekf_plots.RUN_STYLES[i // len(ekf_plots.RUN_COLOURS) % len(ekf_plots.RUN_STYLES)]))
                names[-1] = names[-1][0].upper() + names[-1][1:]
                base = os.path.join(folder, f'run{number + 1}')
                axes_figure(r, f'{base}_axes{suffix}.pdf')
                trajectory_figure(r, f'{base}_trajectory{suffix}.pdf', pool, frame)
            errors_figure(runs, names, styles, os.path.join(folder, f'errors{suffix}.pdf'))
    return '\n'.join(f'  run {i + 1}: {bag} run {run}' for i, (bag, run) in enumerate(keys))
