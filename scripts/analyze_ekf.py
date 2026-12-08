#!/usr/bin/env python3
"""Paper-style error metrics for planar EKF sim runs, against the ground truth on /pose_topic_gt
(from Gazebo, or from the two reference sonars: pool_reference publish_gt).

  pixi run analyze-ekf kf_runs/ekf_sim_A                     # one run: a short report
  pixi run analyze-ekf kf_runs/ekf_sim_A kf_runs/ekf_sim_B kf_runs/ekf_sim_C
  pixi run analyze-ekf -g on kf_runs/ekf_sim_A kf_runs/ekf_sim_B -g off kf_runs/ekf_sim_C kf_runs/ekf_sim_D

Runs: each bag is split into runs where the ground truth teleports (reset-run)
or the EKF jumps back to its start. A run is evaluated from motion start
(ground-truth speed first above 0.05 m/s) to 2 s after the motion ends. Runs
with less motion than --min-moving (default 5 s; aborted runs) are skipped, with a note.

Per run
  RMSE x / y      position RMSE per pool axis (x across the pool, y along it), Eq. 7
  var x / y       variance of the error per axis [m^2]
  max x / y       largest absolute error per axis
  RMSE xy         Euclidean position RMSE
  truth %         share of the EKF samples with ground truth within TRUTH_GAP; only
                  those are scored (below 100 with the sonar reference, which has gaps)
  final           Euclidean error at the end of the window
  hdg RMSE        heading RMSE [deg]
  N sonar         sonar updates the EKF used (/ekf_planar/sonar_diagnostics, used = 1)
  N imu           IMU samples in the window
  sonar %         N sonar / (N sonar + N imu)
  CE              correction efficiency: mean(RMSE x, RMSE y) / N sonar [m per update], Eq. 9
  bias ax / ay    mean levelled accel x / y over the still start [m/s^2] (the sim's IMU bias)
Per group (the runs given after one -g, or all bags without -g)
  mean across runs and its 95 % confidence interval, Student's t with M - 1
  degrees of freedom (Eq. 8); needs at least 2 runs.

Every analysis saves everything in a new folder named after the time of the
analysis, with one folder per group (named by its -g label; "runs" without -g):
  kf_runs/analysis/<YYYY_MM_DD_HH_MM_SS>/
    errors.png                       x, y and heading error over time, every run overlaid
    <group>/runs.csv                 one row per run: bag, run, every metric, IMU bias
    <group>/summary.csv              one row per metric: mean and 95 % CI over the runs
    <group>/<bag>_run<N>_trajectory.png  top-down: ground truth, EKF, and EKF stretches without sonar updates
    <group>/<bag>_run<N>_axes.png        x, y and heading over time: truth vs EKF, and the error with
                                         the EKF's own +-2 sigma (from the odom covariance)

Bags without /pose_topic_gt (real-robot bags) have no ground truth and are skipped.
"""
import argparse
import csv
import math
import os
import re
import time
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy import stats

ODOM, GT, IMU = '/ekf_planar/odom', '/pose_topic_gt', '/imu/data'
DIAG = ('/ekf_planar/sonar_diagnostics', '/ekf_planar/sonar_diag')  # current name, and the name in older bags
MOVING_SPEED = 0.05  # [m/s] ground-truth speed that counts as moving
TAIL = 2.0  # [s] evaluated after the motion ends
TRUTH_GAP = 0.2  # [s] EKF samples farther than this from any ground-truth sample are not scored
TELEPORT_SPEED = 1.5  # [m/s] a ground-truth jump faster than this is a reset, not motion after a gap
SONAR_GAP = 0.5  # [s] trajectory plot: EKF stretches this long after the last used sonar update are highlighted

# (key, column title, format) for the per-run table and the group summary, in order
METRICS = [
    ('rmse_x', 'RMSE x', '.3f'), ('rmse_y', 'RMSE y', '.3f'), ('rmse_xy', 'RMSE xy', '.3f'),
    ('var_x', 'var x', '.4f'), ('var_y', 'var y', '.4f'),
    ('max_x', 'max x', '.3f'), ('max_y', 'max y', '.3f'), ('final', 'final', '.3f'),
    ('hdg_rmse', 'hdg RMSE', '.2f'), ('truth_pct', 'truth %', '.0f'),
    ('n_sonar', 'N sonar', '.0f'), ('n_imu', 'N imu', '.0f'), ('sonar_pct', 'sonar %', '.1f'),
    ('ce', 'CE', '.5f'),
]


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def level(m):
    """Accel x / y with roll and pitch undone, as the EKF's level_accel()."""
    q = m.orientation
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    a = m.linear_acceleration
    ay = cr * a.y - sr * a.z
    az = sr * a.y + cr * a.z
    return cp * a.x + sp * az, ay


def read(path):
    """Odom, ground truth, IMU (header time) and sonar diagnostics (receive time) of one bag."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in (ODOM, GT, IMU, *DIAG) if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    ekf, gt, imu, diag = [], [], [], []
    while reader.has_next():
        topic, data, recv = reader.read_next()
        m = deserialize_message(data, get_message(types[topic]))
        if topic == ODOM:
            p = m.pose.pose
            c = m.pose.covariance  # 6x6 over (x, y, z, roll, pitch, yaw), row-major
            ekf.append((stamp(m.header), p.position.x, p.position.y, yaw(p.orientation),
                        math.sqrt(max(c[0], 0.0)), math.sqrt(max(c[7], 0.0)), math.sqrt(max(c[35], 0.0))))
        elif topic == GT:
            p = m.pose.pose
            gt.append((stamp(m.header), p.position.x, p.position.y, yaw(p.orientation), recv * 1e-9))
        elif topic == IMU:
            imu.append((stamp(m.header), *level(m)))
        else:
            diag.append((recv * 1e-9, m.data[0], m.data[6]))  # [sonar, range, predicted, y, S, y^2/S, used]
    as_array = lambda rows, cols: np.array(sorted(rows)) if rows else np.empty((0, cols))
    return as_array(ekf, 7), as_array(gt, 5), as_array(imu, 3), as_array(diag, 3)


def split_runs(gt, ekf):
    """Run boundaries [header time]: the ground truth teleports or the EKF jumps (a reset)."""
    cuts = [gt[0, 0]]
    jump = np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2]))
    for i in np.where((jump > 0.3) & (jump > TELEPORT_SPEED * np.diff(gt[:, 0])))[0]:
        cuts.append(gt[i + 1, 0])
    for i in np.where(np.hypot(np.diff(ekf[:, 1]), np.diff(ekf[:, 2])) > 0.3)[0]:
        if all(abs(ekf[i + 1, 0] - c) > 3.0 for c in cuts):
            cuts.append(ekf[i + 1, 0])
    cuts = sorted(cuts) + [max(gt[-1, 0], ekf[-1, 0]) + 1]
    return list(zip(cuts[:-1], cuts[1:]))


def truth_speed(g):
    """Ground-truth speed at each sample, from median positions over 1 s so that noise is not read as motion."""
    t = g[:, 0]
    lo, hi = np.searchsorted(t, t - 0.25), np.searchsorted(t, t + 0.25, side='right')
    xy = np.array([np.median(g[a:b, 1:3], axis=0) for a, b in zip(lo, hi)])
    i = np.searchsorted(t, t - 0.5)
    j = np.searchsorted(t, t + 0.5, side='right') - 1
    return np.hypot(*(xy[j] - xy[i]).T) / np.maximum(t[j] - t[i], 0.5)


def near_truth(t, truth_t):
    """True where a ground-truth sample lies within TRUTH_GAP of t."""
    i = np.searchsorted(truth_t, t)
    before = t - truth_t[np.maximum(i - 1, 0)]
    after = truth_t[np.minimum(i, len(truth_t) - 1)] - t
    return np.minimum(np.abs(before), np.abs(after)) <= TRUTH_GAP


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def analyse_bag(path, min_moving):
    """Metrics for every run in one bag with at least min_moving s of motion (a list of dicts)."""
    ekf, gt, imu, diag = read(path)
    name = os.path.basename(os.path.normpath(path))
    if len(gt) == 0:
        print(f'{name}: no {GT} (real-robot bag?), skipped', file=sys.stderr)
        return []
    runs = []
    for k, (t0, t1) in enumerate(split_runs(gt, ekf)):
        g = gt[(gt[:, 0] >= t0) & (gt[:, 0] < t1)]
        e = ekf[(ekf[:, 0] >= t0) & (ekf[:, 0] < t1)]
        if len(g) < 50 or len(e) < 50:
            continue
        moving = np.where(truth_speed(g) > MOVING_SPEED)[0]
        if len(moving) == 0:
            continue
        tm, tend = g[moving[0], 0], g[moving[-1], 0] + TAIL
        if tend - TAIL - tm < min_moving:
            print(f'{name} run {k + 1}: only {tend - TAIL - tm:.1f} s of motion (aborted?), skipped', file=sys.stderr)
            continue

        es = e[(e[:, 0] >= tm) & (e[:, 0] <= tend)]
        covered = near_truth(es[:, 0], g[:, 0])
        truth_pct = 100.0 * covered.mean() if len(es) else 0.0
        es = es[covered]
        if len(es) == 0:
            continue
        gx = np.interp(es[:, 0], g[:, 0], g[:, 1])
        gy = np.interp(es[:, 0], g[:, 0], g[:, 2])
        gpsi = np.interp(es[:, 0], g[:, 0], np.unwrap(g[:, 3]))
        ex, ey = es[:, 1] - gx, es[:, 2] - gy
        exy = np.hypot(ex, ey)
        eh = np.degrees(wrap(es[:, 3] - gpsi))

        # sonar diagnostics have no header: window them in receive time, via the ground truth's receive times
        r0, r1 = np.interp([tm, tend], g[:, 0], g[:, 4])
        d = diag[(diag[:, 0] >= r0) & (diag[:, 0] <= r1)]
        n_sonar = int((d[:, 2] > 0.5).sum())
        n_imu = int(((imu[:, 0] >= tm) & (imu[:, 0] <= tend)).sum())
        # for the trajectory plot: EKF samples more than SONAR_GAP after the last used sonar update
        used_t = np.interp(d[d[:, 2] > 0.5, 0], g[:, 4], g[:, 0])  # receive time -> header time
        last = np.searchsorted(used_t, es[:, 0], side='right') - 1
        no_sonar = (last < 0) | (es[:, 0] - used_t[np.maximum(last, 0)] > SONAR_GAP) if len(used_t) else np.ones(len(es), bool)
        in_window = (g[:, 0] >= tm) & (g[:, 0] <= tend)
        still = imu[(imu[:, 0] > t0 + 0.5) & (imu[:, 0] < tm - 0.2)]

        r = dict(bag=name, run=k + 1, moving_s=tend - TAIL - tm,
                 rmse_x=np.sqrt(np.mean(ex ** 2)), rmse_y=np.sqrt(np.mean(ey ** 2)),
                 rmse_xy=np.sqrt(np.mean(exy ** 2)),
                 var_x=np.var(ex), var_y=np.var(ey),
                 max_x=np.abs(ex).max(), max_y=np.abs(ey).max(), final=exy[-1],
                 hdg_rmse=np.sqrt(np.mean(eh ** 2)), truth_pct=truth_pct,
                 n_sonar=n_sonar, n_imu=n_imu,
                 sonar_pct=100.0 * n_sonar / max(n_sonar + n_imu, 1),
                 bias_ax=still[:, 1].mean() if len(still) > 20 else float('nan'),
                 bias_ay=still[:, 2].mean() if len(still) > 20 else float('nan'),
                 t=es[:, 0] - tm, ex=ex, ey=ey, eh=eh,
                 ekf_xy=es[:, 1:3], gt_xy=g[in_window, 1:3], no_sonar=no_sonar,
                 gx=gx, gy=gy, ex_psi=np.degrees(np.unwrap(es[:, 3])), g_psi=np.degrees(gpsi),
                 sig=es[:, 4:7] * np.array([1.0, 1.0, 180 / np.pi]))  # std of x, y [m] and heading [deg]
        r['ce'] = 0.5 * (r['rmse_x'] + r['rmse_y']) / n_sonar if n_sonar else float('nan')
        runs.append(r)
    return runs


def mean_ci(values):
    """Mean and 95 % CI half-width (Student's t, M - 1 dof); half-width nan for fewer than 2 values."""
    v = np.asarray(values, dtype=float)
    v = v[~np.isnan(v)]
    if len(v) < 2:
        return (v.mean() if len(v) else float('nan')), float('nan')
    return v.mean(), stats.t.ppf(0.975, len(v) - 1) * v.std(ddof=1) / math.sqrt(len(v))


def plot_axes(r, label, path):
    """x, y and heading over time: truth vs EKF (left), error with the EKF's +-2 sigma (right)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    t = r['t']
    psi = r['ex_psi'] + 360.0 * np.round((r['g_psi'] - r['ex_psi']) / 360.0)  # same turn count as the truth
    rows = [('x, across [m]', r['gx'], r['ekf_xy'][:, 0], r['ex'], r['sig'][:, 0]),
            ('y, along [m]', r['gy'], r['ekf_xy'][:, 1], r['ey'], r['sig'][:, 1]),
            ('heading [deg]', r['g_psi'], psi, r['eh'], r['sig'][:, 2])]
    fig, ax = plt.subplots(3, 2, figsize=(13, 8.5), sharex=True)
    for i, (name, truth, est, err, sig) in enumerate(rows):
        a, b = ax[i, 0], ax[i, 1]
        a.plot(t, truth, color='k', lw=2, label='ground truth')
        a.plot(t, est, color='tab:blue', lw=1.2, label='EKF')
        a.set_ylabel(name)
        b.fill_between(t, -2 * sig, 2 * sig, color='tab:blue', alpha=0.15, label='EKF ±2σ')
        b.plot(t, err, color='tab:blue', lw=1.2, label='error (EKF − truth)')
        b.axhline(0, color='k', lw=0.5)
        b.set_ylabel(name.replace('[', 'error ['))
        inside = 100.0 * np.mean(np.abs(err) <= 2 * sig)
        b.text(0.01, 0.95, f'within ±2σ: {inside:.0f} % of the time (≈95 % if the EKF is honest)',
               transform=b.transAxes, va='top', fontsize=8)
        for c in (a, b):  # shade stretches without sonar updates
            c.fill_between(t, 0, 1, where=r['no_sonar'], transform=c.get_xaxis_transform(),
                           color='tab:red', alpha=0.12, lw=0, label=f'no sonar update > {SONAR_GAP:g} s')
            c.grid(alpha=0.3)
    ax[0, 0].legend(fontsize=8, loc='best')
    ax[0, 1].legend(fontsize=8, loc='lower left')
    for c in ax[2]:
        c.set_xlabel('time since motion start [s]')
    fig.suptitle(f"{label}: {r['bag']} run {r['run']}   RMSE x {r['rmse_x']:.3f}  y {r['rmse_y']:.3f} m, "
                 f"heading {r['hdg_rmse']:.2f} deg", fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_trajectory(r, label, path, pool):
    """Top-down pool view of one run: ground truth, EKF, and EKF stretches without sonar updates."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    gt, ekf = r['gt_xy'], r['ekf_xy']
    fig, ax = plt.subplots(figsize=(7, 7))
    width, length = pool
    ax.plot([0, width, width, 0, 0], [0, 0, length, length, 0], color='0.3', lw=3, label='pool walls')
    ax.plot(gt[:, 0], gt[:, 1], color='k', lw=2, label='ground truth')
    ax.plot(ekf[:, 0], ekf[:, 1], color='tab:blue', lw=1.5, label='EKF')
    gap = np.where(r['no_sonar'][:, None], ekf, np.nan)  # NaN breaks the line outside the gaps
    ax.plot(gap[:, 0], gap[:, 1], color='tab:red', lw=3, alpha=0.6,
            label=f'EKF, no sonar update for > {SONAR_GAP:g} s')
    ax.plot(*gt[0], 'o', color='tab:green', ms=9, label='start')
    ax.plot(*gt[-1], 's', color='k', ms=8, label='end (truth)')
    ax.plot(*ekf[-1], 's', color='tab:blue', ms=8, label='end (EKF)')

    # zoom on the run (1 m margin), but show any wall within 3 m of it (the walls the sonars see)
    pts = np.vstack([gt, ekf])
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    size = np.array([width, length])
    view_lo = np.where(lo < 3.0, -0.5, lo - 1.0)
    view_hi = np.where(size - hi < 3.0, size + 0.5, hi + 1.0)
    ax.set_xlim(view_lo[0], view_hi[0])
    ax.set_ylim(view_lo[1], view_hi[1])
    ax.set_aspect('equal')
    ax.set_xlabel('x, across the pool [m]')
    ax.set_ylabel('y, along the pool [m]')
    ax.set_title(f"{label}: {r['bag']} run {r['run']}\n"
                 f"RMSE x {r['rmse_x']:.3f}  y {r['rmse_y']:.3f}  xy {r['rmse_xy']:.3f} m, final {r['final']:.3f} m",
                 fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc='upper left', bbox_to_anchor=(1.02, 1.0))  # outside, so it never hides the path
    fig.savefig(path, dpi=110, bbox_inches='tight')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bags', nargs='*', help='bag folders, all in one group')
    parser.add_argument('-g', '--group', nargs='+', action='append', default=[], metavar=('LABEL', 'BAG'),
                        help='a labelled group of bags (the trials of one setting); repeatable')
    parser.add_argument('--pool', nargs=2, type=float, default=[15.0, 25.0], metavar=('WIDTH', 'LENGTH'),
                        help='pool size for the trajectory plot walls [m] (default 15 25, the sim pool)')
    parser.add_argument('--min-moving', type=float, default=5.0, metavar='S',
                        help='skip runs with less motion than this [s] (default 5)')
    args = parser.parse_args()

    groups = [(g[0], g[1:]) for g in args.group]
    if args.bags:
        groups.insert(0, ('runs', args.bags))
    if not groups or any(not bags for _, bags in groups):
        parser.error('give bag folders, or -g LABEL BAG [BAG ...] with at least one bag each')

    results = []  # (group label, run dict)
    for label, bags in groups:
        for bag in bags:
            results += [(label, r) for r in analyse_bag(bag, args.min_moving)]
    if not results:
        sys.exit('no runs with ground truth found')

    # ---- per group: mean ± 95 % CI (also for the summary CSV) ----
    labels = [label for label, _ in groups if any(l == label for l, _ in results)]
    summary, rows = [], []
    for key, title, fmt in METRICS:
        cells = []
        for lbl in labels:
            mean, half = mean_ci([r[key] for l, r in results if l == lbl])
            summary.append(dict(group=lbl, metric=key, mean=mean, ci_half=half, ci_lo=mean - half, ci_hi=mean + half))
            cells.append(f'{mean:{fmt}}' + ('' if math.isnan(half) else f' ± {half:{fmt}} [{mean - half:{fmt}}, {mean + half:{fmt}}]'))
        rows.append((title, cells))

    if len(results) == 1:
        # one run: a short vertical report (a group summary would only repeat it)
        _, r = results[0]
        print(f"{r['bag']} run {r['run']}: {r['moving_s']:.1f} s of motion")
        units = dict(rmse_x='m', rmse_y='m', rmse_xy='m', var_x='m^2', var_y='m^2', max_x='m', max_y='m',
                     final='m', hdg_rmse='deg', ce='m per sonar update', truth_pct='% of EKF samples scored', sonar_pct='% of measurements')
        for key, title, fmt in METRICS:
            print(f'  {title:<10}{r[key]:>12{fmt}}  {units.get(key, "")}')
        print(f"  {'IMU bias':<10}  ax {r['bias_ax']:+.4f}  ay {r['bias_ay']:+.4f}  m/s^2 (mean over the still start)")
    else:
        # ---- per run ----
        gw = max(8, max(len(l) for l, _ in results) + 2)  # group column fits the longest label
        head = f"{'group':<{gw}}{'bag':<36}{'run':>4}{'moving s':>9}" + ''.join(f'{t:>10}' for _, t, _ in METRICS)
        print(head)
        for label, r in results:
            print(f"{label:<{gw}}{r['bag']:<36}{r['run']:>4}{r['moving_s']:>9.1f}"
                  + ''.join(f'{r[k]:>10{f}}' for k, _, f in METRICS))
        print('(m, deg; CE in m per sonar update; still-start accel bias per run is in the runs CSV)')

        # ---- per group ----
        print()
        titles = [lbl + f" (M={sum(l == lbl for l, _ in results)})" for lbl in labels]
        cw = 2 + max(len(c) for c in titles + [c for _, cells in rows for c in cells])  # column fits the widest cell
        print(f"{'metric':<10}" + ''.join(f'{t:>{cw}}' for t in titles))
        for title, cells in rows:
            print(f'{title:<10}' + ''.join(f'{c:>{cw}}' for c in cells))
        if any(sum(l == lbl for l, _ in results) < 2 for lbl in labels):
            print('(no CI for a group with fewer than 2 runs)')

    # ---- outputs, always: kf_runs/analysis/<time of the analysis>/ ----
    root = os.environ.get('PIXI_PROJECT_ROOT', os.getcwd())
    out_dir = os.path.join(root, 'kf_runs', 'analysis', time.strftime('%Y_%m_%d_%H_%M_%S'))
    group_dirs = {lbl: os.path.join(out_dir, re.sub(r'[^A-Za-z0-9_.-]+', '_', lbl)) for lbl in labels}  # label as a safe folder name

    # per group: runs.csv, summary.csv
    run_keys = ['bag', 'run', 'moving_s'] + [k for k, _, _ in METRICS] + ['bias_ax', 'bias_ay']
    for lbl, group_dir in group_dirs.items():
        os.makedirs(group_dir, exist_ok=True)
        with open(os.path.join(group_dir, 'runs.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(run_keys)
            for label, r in results:
                if label == lbl:
                    w.writerow([r[k] for k in run_keys])
        with open(os.path.join(group_dir, 'summary.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=['metric', 'runs', 'mean', 'ci_half', 'ci_lo', 'ci_hi'])
            w.writeheader()
            m = sum(l == lbl for l, _ in results)
            for row in summary:
                if row['group'] == lbl:
                    w.writerow(dict(metric=row['metric'], runs=m, mean=row['mean'], ci_half=row['ci_half'],
                                    ci_lo=row['ci_lo'], ci_hi=row['ci_hi']))

    # per run, in its group folder: trajectory and per-axis plots
    for label, r in results:
        base = os.path.join(group_dirs[label], f"{r['bag']}_run{r['run']}")
        plot_trajectory(r, label, base + '_trajectory.png', args.pool)
        plot_axes(r, label, base + '_axes.png')

    # every run overlaid: errors.png
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    colours = {lbl: plt.cm.tab10(i % 10) for i, lbl in enumerate(labels)}  # one colour per group, a thin line per run
    for lbl in labels:
        ax[0].plot([], [], color=colours[lbl], lw=2, label=f"{lbl} ({sum(l == lbl for l, _ in results)} runs)")
    for label, r in results:
        for a, key in zip(ax, ('ex', 'ey', 'eh')):
            a.plot(r['t'], r[key], color=colours[label], lw=1, alpha=0.8)
    for a, ylabel in zip(ax, ['x error, across [m]', 'y error, along [m]', 'heading error [deg]']):
        a.set_ylabel(ylabel)
        a.axhline(0, color='k', lw=0.5)
        a.grid(alpha=0.3)
    ax[2].set_xlabel('time since motion start [s]')
    ax[0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, 'errors.png'), dpi=110)
    plt.close(fig)

    print(f"\nsaved in {out_dir}/: errors.png, and per group ({', '.join(os.path.basename(d) + '/' for d in group_dirs.values())}) "
          f"runs.csv, summary.csv and each run's _trajectory.png / _axes.png")

if __name__ == '__main__':
    main()
