#!/usr/bin/env python3
"""Paper-style error metrics for planar EKF sim runs, against a ground truth recorded in the bag:
  /pose_gt_sonar  the sonar ground truth: pool_reference, from three extra sonars the EKF does
                  not use; the one the real pool has (default)
  /pose_gt_sim    Gazebo's true pose (sim only)
Which one: truth_topic in the EKF yaml (--params, default ekf_sim_5sonar.yaml), or --truth-topic.
Bags with both also get a reference check: the sonar ground truth scored against Gazebo's, to
show how far it can be trusted where Gazebo's is not there (the real pool).
Older bags: /pose_ref is read as /pose_gt_sonar, and /pose_topic_gt as whichever it held.

The EKF's pose is scored in both frames it is published in:
  map    /ekf_planar/map_pose  the pool frame
  odom   /ekf_planar/odom      the frame at the EKF's start pose: x ahead of it, y to its left.
                               The ground truth is moved into it with the bag's static TF map -> odom
z (height, up, 0 at the water surface) is scored where the ground truth has it. The sonar
reference leaves it NaN when its down sonar has no usable reading (and bags recorded before
it had one have no z at all).
Both are the same estimate, so the distance errors (RMSE xy, final) and the heading error
agree; the per-axis ones differ, as the axes are turned by the start heading. Older bags
have only /ekf_planar/odom, in the pool frame: it is scored as map, and there is no odom.

  pixi run analyze-ekf kf_runs/ekf_sim_A                     # one run: a short report
  pixi run analyze-ekf kf_runs/ekf_sim_A kf_runs/ekf_sim_B kf_runs/ekf_sim_C
  pixi run analyze-ekf --paper kf_runs/ekf_sim_A            # also IEEE figures for a paper
  pixi run analyze-ekf -g on kf_runs/ekf_sim_A kf_runs/ekf_sim_B -g off kf_runs/ekf_sim_C kf_runs/ekf_sim_D

Runs: a run is evaluated from true to false on /run_in_progress (published by the
zig-zag driver, or by hand with pixi run mark-run). A bag that ends before the
false is evaluated to its end. Runs shorter than --min-moving (default 5 s;
aborted runs) are skipped, with a note.

Bags without /run_in_progress are split where the ground truth teleports (reset-run)
or the EKF jumps (more than 0.3 m, which a recovery correction can also do). With
--one-run-per-bag nothing is split: use it for bags recorded without reset-run,
such as batch-sim's. A run is evaluated from motion start
(ground-truth speed first above 0.05 m/s) to 2 s after the motion ends, and
--min-moving applies to the length of the motion.

Per run (pose metrics, heading included, once per frame; odom ones are named odom_* in the CSVs)
  RMSE x / y      position RMSE per axis (map: x across the pool, y along it), Eq. 7
  var x / y       variance of the error per axis [m^2]
  max x / y       largest absolute error per axis
  RMSE xy         Euclidean position RMSE
  RMSE z, max z   height RMSE and largest absolute height error
  truth %         share of the EKF samples with ground truth within TRUTH_GAP; only
                  those are scored (below 100 with the sonar ground truth, which has gaps)
  final           Euclidean error at the end of the window
  hdg RMSE        heading RMSE [deg]
  hdg late        heading RMSE over the last --late s of the window (default 10) [deg]: whether the
                  heading error stays bounded or keeps growing, which the whole-run RMSE averages away
  N sonar       sonar updates the EKF used (/ekf_planar/sonar_diagnostics, used = 1)
  N recover       recoveries: readings applied without the gate after gate_reset_count rejections
                  in a row (sonar_diagnostics, recovered = 1); NaN in bags recorded before that field.
                  A dead-reckoning run (no sonar updates) gets 0
  N imu           IMU samples in the window
  sonar %         N sonar / (N sonar + N imu)
  CE              correction efficiency: mean(RMSE x, RMSE y) / N sonar [m per update], Eq. 9
  bias ax / ay    mean levelled accel x / y over the still start [m/s^2] (the sim's IMU bias)
Against Gazebo, per run when the ground truth is not /pose_gt_sim but the bag has it (the sonar
ground truth's own error, the ref rows, adds to the columns above; this leaves it out, and scores the
whole window, not only where the sonar ground truth is; the names start with gz_ in the CSVs)
  RMSE x / y / xy, max x / y, final, RMSE z, max z, hdg RMSE, hdg late, truth %   as above, against /pose_gt_sim
Reference check, per run with both ground truths (the sonar one scored against Gazebo's,
over the same window; the names start with ref_ in the CSVs)
  ref RMSE x / y / xy, ref hdg RMSE, ref RMSE z   as above
  ref cover %     share of Gazebo's samples with a sonar ground-truth sample within TRUTH_GAP:
                  how much of the run the sonar ground truth covers
Per group (the runs given after one -g, or all bags without -g)
  mean across runs and its 95 % confidence interval, Student's t with M - 1
  degrees of freedom (Eq. 8); needs at least 2 runs.
Paired, with two or more groups whose bags sit in seed folders (<seed>/ekf_sim_*/, as batch-sim
and replay-ekf write them): every later group against the first, run by run with the same seed
and run number. Per metric, over the M pairs:
  first, other    the means of the paired runs only
  other - first   mean of the per-pair differences, its 95 % CI (Student's t, M - 1 dof) and the
                  paired t-test p; the disturbances both runs share cancel in the differences,
                  so this is tighter than comparing the two group CIs
  lower           in how many pairs the other group's value is the lower one
With replay-ekf conditions from the same source batch, the ref rows must differ by 0: the
same recorded reference.

Every analysis saves everything in a new folder named after the time of the
analysis, with one folder per group (named by its -g label; "runs" without -g):
  kf_runs/analysis/<YYYY_MM_DD_HH_MM_SS>/
    report.txt                       the command and everything printed in the terminal
    errors.png                       x, y and heading error over time, every run overlaid
    paper/                           with --paper: the same, the axes and trajectories as IEEE PDFs
    <group>/runs.csv                 one row per run: bag, run, every metric, IMU bias
    <group>/summary.csv              one row per metric: mean and 95 % CI over the runs, and median, min, max
    paired.csv                       the paired comparison, one row per group and metric
    <group>/[seed<S>_]<bag>_run<N>_trajectory.png  top-down: ground truth, EKF, and EKF stretches without sonar updates
    <group>/[seed<S>_]<bag>_run<N>_axes.png        x, y and heading over time: truth vs EKF, and the error with
                                         the EKF's own +-2 sigma (from the odom covariance)
    errors_odom.png, and _trajectory_odom.png / _axes_odom.png per run: the same in the odom frame

Bags without the chosen ground truth are skipped.
"""
import argparse
import contextlib
import csv
import io
import math
import os
import re
import shlex
import time
import sys

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy import stats

MAP, ODOM, IMU = '/ekf_planar/map_pose', '/ekf_planar/odom', '/imu/data'
SONAR_GT, SIM_GT = '/pose_gt_sonar', '/pose_gt_sim'
OLD_GT, OLD_REF = '/pose_topic_gt', '/pose_ref'  # older bags: either truth, and the sonar one
GT = SONAR_GT  # the ground truth scored against; set from --params / --truth-topic in main()
ROOT = os.environ.get('PIXI_PROJECT_ROOT', os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PARAMS = os.path.join(ROOT, 'src', 'kalman_filter', 'config', 'ekf_planar', 'ekf_sim_5sonar.yaml')
TF_STATIC = '/tf_static'
RUN = '/run_in_progress'
DIAG = ('/ekf_planar/sonar_diagnostics', '/ekf_planar/sonar_diag')  # current name, and the name in older bags
MOVING_SPEED = 0.05  # [m/s] ground-truth speed that counts as moving
TAIL = 2.0  # [s] evaluated after the motion ends (bags without /run_in_progress)
TRUTH_GAP = 0.2  # [s] EKF samples farther than this from any ground-truth sample are not scored
LATE = 10.0  # [s] the late window, at the end of each run, of hdg late; set from --late in main()
TELEPORT_SPEED = 1.5  # [m/s] a ground-truth jump faster than this is a reset, not motion after a gap
SONAR_GAP = 0.5  # [s] trajectory plot: EKF stretches this long after the last used sonar update are highlighted
TRUTH_COLOUR, EKF_COLOUR, NO_SONAR_COLOUR = '#2a78d6', '#eb6834', '#4a3aa7'
# errors.png: one colour per run, solid then dashed (told apart with colour blindness too)
RUN_COLOURS = ('#2a78d6', '#eb6834', '#4a3aa7', '#1baf7a')
RUN_STYLES = ('-', '--')

# (key, column title, format) for the per-run table and the group summary, in order
METRICS = [
    ('rmse_x', 'RMSE x', '.3f'), ('rmse_y', 'RMSE y', '.3f'), ('rmse_xy', 'RMSE xy', '.3f'),
    ('var_x', 'var x', '.4f'), ('var_y', 'var y', '.4f'),
    ('max_x', 'max x', '.3f'), ('max_y', 'max y', '.3f'), ('final', 'final', '.3f'),
    ('rmse_z', 'RMSE z', '.3f'), ('max_z', 'max z', '.3f'),
    ('hdg_rmse', 'hdg RMSE', '.2f'), ('hdg_late', 'hdg late', '.2f'), ('truth_pct', 'truth %', '.0f'),
    ('n_sonar', 'N sonar', '.0f'), ('n_recover', 'N recover', '.0f'), ('n_imu', 'N imu', '.0f'), ('sonar_pct', 'sonar %', '.1f'),
    ('ce', 'CE', '.5f'),
]
# the pose metrics, repeated for the odom frame (keys odom_*)
POSE_KEYS = ('rmse_x', 'rmse_y', 'rmse_xy', 'var_x', 'var_y', 'max_x', 'max_y', 'final', 'rmse_z', 'max_z',
             'hdg_rmse', 'hdg_late')
ODOM_METRICS = [('odom_' + k, t, f) for k, t, f in METRICS if k in POSE_KEYS]
# the pose against Gazebo's, when the ground truth is another one (keys gz_*)
GZ_METRICS = [('gz_rmse_x', 'RMSE x', '.3f'), ('gz_rmse_y', 'RMSE y', '.3f'), ('gz_rmse_xy', 'RMSE xy', '.3f'),
              ('gz_max_x', 'max x', '.3f'), ('gz_max_y', 'max y', '.3f'), ('gz_final', 'final', '.3f'),
              ('gz_rmse_z', 'RMSE z', '.3f'), ('gz_max_z', 'max z', '.3f'),
              ('gz_hdg_rmse', 'hdg RMSE', '.2f'), ('gz_hdg_late', 'hdg late', '.2f'), ('gz_truth_pct', 'truth %', '.0f')]
# the paired comparison: (key, title, format)
PAIRED_METRICS = [
    ('rmse_x', 'RMSE x', '.3f'), ('rmse_y', 'RMSE y', '.3f'), ('rmse_xy', 'RMSE xy', '.3f'),
    ('final', 'final', '.3f'), ('rmse_z', 'RMSE z', '.3f'),
    ('hdg_rmse', 'hdg RMSE', '.2f'), ('hdg_late', 'hdg late', '.2f'),
    ('gz_rmse_xy', 'gz RMSE xy', '.3f'), ('gz_final', 'gz final', '.3f'), ('gz_rmse_z', 'gz RMSE z', '.3f'),
    ('gz_hdg_rmse', 'gz hdg RMSE', '.2f'), ('gz_hdg_late', 'gz hdg late', '.2f'),
    ('ref_rmse_xy', 'ref RMSE xy', '.3f'), ('ref_hdg_rmse', 'ref hdg', '.2f'),
]
# the reference check: the sonar ground truth against Gazebo's
REF_METRICS = [('ref_rmse_x', 'ref RMSE x', '.3f'), ('ref_rmse_y', 'ref RMSE y', '.3f'),
               ('ref_rmse_xy', 'ref RMSE xy', '.3f'), ('ref_hdg_rmse', 'ref hdg', '.2f'),
               ('ref_rmse_z', 'ref RMSE z', '.3f'), ('ref_cover_pct', 'ref cover %', '.0f')]
AXES = {'map': ('x, across [m]', 'y, along [m]'), 'odom': ('x, ahead of start [m]', 'y, left of start [m]')}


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


def pose_row(m):
    """One pose message as (t, x, y, heading, std x, std y, std heading, z, std z)."""
    p = m.pose.pose
    c = m.pose.covariance  # 6x6 over (x, y, z, roll, pitch, yaw), row-major
    return (stamp(m.header), p.position.x, p.position.y, yaw(p.orientation),
            math.sqrt(max(c[0], 0.0)), math.sqrt(max(c[7], 0.0)), math.sqrt(max(c[35], 0.0)),
            p.position.z, math.sqrt(max(c[14], 0.0)))


def read(path):
    """One bag: EKF pose in map and in odom, the ground truths ({topic: rows}), IMU (header time),
    sonar diagnostics (receive time) and map -> odom as (x, y, yaw, z); odom is empty and
    map -> odom None without them. Then the run signal as (receive time, true / false), and the
    EKF's (receive time, header time) pairs to convert one time into the other."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    truth_topics = (SONAR_GT, SIM_GT, OLD_GT, OLD_REF)
    wanted = [t for t in (MAP, ODOM, *truth_topics, IMU, TF_STATIC, RUN, *DIAG) if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    ekf, odom, imu, diag = [], [], [], []
    truths = {t: [] for t in truth_topics}
    static = {}
    signals, clock = [], []
    while reader.has_next():
        topic, data, recv = reader.read_next()
        m = deserialize_message(data, get_message(types[topic]))
        if topic in (MAP, ODOM):
            clock.append((recv * 1e-9, stamp(m.header)))
        if topic == RUN:
            signals.append((recv * 1e-9, m.data))
        elif topic == MAP:
            ekf.append(pose_row(m))
            map_frame = m.header.frame_id
        elif topic == ODOM:
            odom.append(pose_row(m))
            odom_frame = m.header.frame_id
        elif topic in truths:
            p = m.pose.pose
            from_sonars = m.child_frame_id == 'base_link_ref'
            # older bags' sonar reference had no down sonar and published z = 0 exactly
            z = float('nan') if from_sonars and p.position.z == 0.0 else p.position.z
            if topic == OLD_GT:  # older bags: the sonar reference or Gazebo's, told apart by the frame
                topic = SONAR_GT + '_old' if from_sonars else SIM_GT + '_old'
                truths.setdefault(topic, [])
            truths[topic].append((stamp(m.header), p.position.x, p.position.y, yaw(p.orientation), recv * 1e-9, z))
        elif topic == IMU:
            imu.append((stamp(m.header), *level(m)))
        elif topic == TF_STATIC:
            for t in m.transforms:
                static[t.header.frame_id, t.child_frame_id] = (
                    t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation),
                    t.transform.translation.z)
        else:
            # [sonar, range, predicted, y, S, y^2/S, used, recovered]; older bags have no recovered
            diag.append((recv * 1e-9, m.data[0], m.data[6], m.data[7] if len(m.data) > 7 else float('nan')))
    map_to_odom = None
    if MAP not in types:  # older bag: /ekf_planar/odom is the map-frame pose
        ekf, odom = odom, []
    elif odom:
        map_to_odom = static.get((map_frame, odom_frame))
        if map_to_odom is None:
            print(f'{path}: no static TF {map_frame} -> {odom_frame}, odom frame not scored', file=sys.stderr)
            odom = []
    as_array = lambda rows, cols: np.array(sorted(rows)) if rows else np.empty((0, cols))
    # older names, used only where the bag lacks the current one
    for current in (SONAR_GT, SIM_GT):
        for old in (current + '_old', OLD_REF if current == SONAR_GT else None):
            if not truths[current] and truths.get(old):
                truths[current] = truths[old]
    truths = {t: as_array(truths[t], 6) for t in (SONAR_GT, SIM_GT)}
    return (as_array(ekf, 9), as_array(odom, 9), truths, as_array(imu, 3), as_array(diag, 4), map_to_odom,
            sorted(signals), as_array(clock, 2))


def into_frame(xy, frame):
    """Map-frame positions (N x 2) expressed in the frame at (x, y, yaw, ...) of the map."""
    x, y, psi = frame[:3]
    c, s = math.cos(psi), math.sin(psi)
    return (np.asarray(xy, dtype=float) - (x, y)) @ np.array([[c, -s], [s, c]])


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


def signalled_runs(signals):
    """[start, end] receive times of the runs on /run_in_progress; end is None without a false."""
    runs = []
    for t, running in signals:
        is_open = bool(runs) and runs[-1][1] is None
        if running and not is_open:
            runs.append([t, None])
        elif not running and is_open:
            runs[-1][1] = t
    return runs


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


def score(est, truth, tm, tend, used_t):
    """Errors of one run's estimate against the ground truth, both in the same frame, over the
    window tm .. tend (None if no sample has ground truth). used_t: times of the used sonar updates.
    The metrics use only the samples with ground truth. The series for the plots keep every EKF
    sample, with NaN for the truth and the error where there is none."""
    es = est[(est[:, 0] >= tm) & (est[:, 0] <= tend)]
    covered = near_truth(es[:, 0], truth[:, 0])
    truth_pct = 100.0 * covered.mean() if len(es) else 0.0
    if not covered.any():
        return None
    gx = np.interp(es[:, 0], truth[:, 0], truth[:, 1])
    gy = np.interp(es[:, 0], truth[:, 0], truth[:, 2])
    gpsi = np.interp(es[:, 0], truth[:, 0], np.unwrap(truth[:, 3]))
    for series in (gx, gy, gpsi):
        series[~covered] = np.nan
    ex, ey = es[:, 1] - gx, es[:, 2] - gy
    exy = np.hypot(ex, ey)
    eh = np.degrees(wrap(es[:, 3] - gpsi))
    psi = np.degrees(np.unwrap(es[:, 3]))
    # z has gaps of its own: only the samples near a true z are scored, nan elsewhere
    known = truth[np.isfinite(truth[:, 5])]
    gz = np.full(len(es), np.nan)
    if len(known):
        near = near_truth(es[:, 0], known[:, 0])
        gz[near] = np.interp(es[near, 0], known[:, 0], known[:, 5])
    ez = es[:, 7] - gz
    ez_known = ez[np.isfinite(ez)]
    # for the trajectory plot: EKF samples more than SONAR_GAP after the last used sonar update
    last = np.searchsorted(used_t, es[:, 0], side='right') - 1
    no_sonar = (last < 0) | (es[:, 0] - used_t[np.maximum(last, 0)] > SONAR_GAP) if len(used_t) else np.ones(len(es), bool)
    in_window = (truth[:, 0] >= tm) & (truth[:, 0] <= tend)
    sx, sy, sxy, sh = (v[covered] for v in (ex, ey, exy, eh))  # the scored samples
    sh_late = eh[covered & (es[:, 0] >= tend - LATE)]
    return dict(rmse_x=np.sqrt(np.mean(sx ** 2)), rmse_y=np.sqrt(np.mean(sy ** 2)),
                rmse_xy=np.sqrt(np.mean(sxy ** 2)),
                var_x=np.var(sx), var_y=np.var(sy),
                max_x=np.abs(sx).max(), max_y=np.abs(sy).max(), final=sxy[-1],
                hdg_rmse=np.sqrt(np.mean(sh ** 2)),
                hdg_late=np.sqrt(np.mean(sh_late ** 2)) if len(sh_late) else np.nan, truth_pct=truth_pct,
                rmse_z=np.sqrt(np.mean(ez_known ** 2)) if len(ez_known) else np.nan,
                max_z=np.abs(ez_known).max() if len(ez_known) else np.nan,
                gz=gz, ekf_z=es[:, 7], ez=ez, sig_z=es[:, 8],
                t=es[:, 0] - tm, ex=ex, ey=ey, eh=eh,
                ekf_xy=es[:, 1:3], gt_t=truth[in_window, 0], gt_xy=truth[in_window, 1:3], no_sonar=no_sonar,
                gx=gx, gy=gy, ex_psi=psi, g_psi=psi - eh,  # truth heading on the EKF's turn count
                sig=es[:, 4:7] * np.array([1.0, 1.0, 180 / np.pi]))  # std of x, y [m] and heading [deg]


def analyse_bag(path, min_moving, split=True):
    """Metrics for every run in one bag that is at least min_moving s long (a list of dicts)."""
    ekf, odom, truths, imu, diag, map_to_odom, signals, clock = read(path)
    name = os.path.basename(os.path.normpath(path))
    seed = os.path.basename(os.path.dirname(os.path.normpath(path)))  # batch-sim / replay-ekf: <seed>/<bag>
    gt = truths[GT]
    if len(gt) == 0:
        print(f'{name}: no {GT}, skipped', file=sys.stderr)
        return []
    if map_to_odom is not None:  # the ground truth in the odom frame
        gt_odom = gt.copy()
        gt_odom[:, 1:3] = into_frame(gt[:, 1:3], map_to_odom)
        gt_odom[:, 3] -= map_to_odom[2]
        gt_odom[:, 5] -= map_to_odom[3]
    # one window per run: (run number, data from t0, start tm, end tend, data up to t1)
    windows = []
    cuts = split_runs(gt, ekf) if split else [(gt[0, 0], np.inf)]
    if signals:
        previous_end = imu[0, 0] if len(imu) else gt[0, 0]
        for k, (on, off) in enumerate(signalled_runs(signals)):
            tm = np.interp(on, clock[:, 0], clock[:, 1])
            if off is None:
                print(f'{name} run {k + 1}: no false on {RUN}, evaluated to the end of the bag', file=sys.stderr)
                tend = clock[-1, 1]
            else:
                tend = np.interp(off, clock[:, 0], clock[:, 1])
            # the still start: since the previous run, or the reset-run after it
            t0 = max([previous_end] + [c for c, _ in cuts if c <= tm])
            previous_end = tend
            if tend - tm < min_moving:
                print(f'{name} run {k + 1}: only {tend - tm:.1f} s long (aborted?), skipped', file=sys.stderr)
                continue
            windows.append((k + 1, t0, tm, tend, tend + TRUTH_GAP))
    else:
        print(f'{name}: no {RUN}, runs found from the motion', file=sys.stderr)
        for k, (t0, t1) in enumerate(cuts):
            g = gt[(gt[:, 0] >= t0) & (gt[:, 0] < t1)]
            if len(g) < 50:
                continue
            moving = np.where(truth_speed(g) > MOVING_SPEED)[0]
            if len(moving) == 0:
                continue
            tm, tend = g[moving[0], 0], g[moving[-1], 0] + TAIL
            if tend - TAIL - tm < min_moving:
                print(f'{name} run {k + 1}: only {tend - TAIL - tm:.1f} s of motion (aborted?), skipped', file=sys.stderr)
                continue
            windows.append((k + 1, t0, tm, tend, t1))

    runs = []
    for number, t0, tm, tend, t1 in windows:
        in_run = (gt[:, 0] >= min(t0, tm)) & (gt[:, 0] < t1)
        g = gt[in_run]
        e = ekf[(ekf[:, 0] >= t0) & (ekf[:, 0] < t1)]
        if len(g) < 50 or len(e) < 50:
            if signals:
                print(f'{name} run {number}: too little ground truth or EKF output, skipped', file=sys.stderr)
            continue

        # sonar diagnostics have no header: window them in receive time, via the ground truth's receive times
        r0, r1 = np.interp([tm, tend], g[:, 0], g[:, 4])
        d = diag[(diag[:, 0] >= r0) & (diag[:, 0] <= r1)]
        used_t = np.interp(d[d[:, 2] > 0.5, 0], g[:, 4], g[:, 0])  # receive time -> header time

        r = score(e, g, tm, tend, used_t)
        if r is None:
            continue
        n_sonar = int((d[:, 2] > 0.5).sum())
        n_recover = int((d[:, 3] > 0.5).sum()) if len(d) and not np.isnan(d[:, 3]).all() else (0 if not len(d) else float('nan'))
        n_imu = int(((imu[:, 0] >= tm) & (imu[:, 0] <= tend)).sum())
        still = imu[(imu[:, 0] > t0 + 0.5) & (imu[:, 0] < tm - 0.2)]
        r.update(bag=name, seed=seed, run=number, run_s=tend - tm,
                 n_sonar=n_sonar, n_recover=n_recover, n_imu=n_imu,
                 sonar_pct=100.0 * n_sonar / max(n_sonar + n_imu, 1),
                 bias_ax=still[:, 1].mean() if len(still) > 20 else float('nan'),
                 bias_ay=still[:, 2].mean() if len(still) > 20 else float('nan'),
                 ce=0.5 * (r['rmse_x'] + r['rmse_y']) / n_sonar if n_sonar else float('nan'))

        r.update(reference_check(truths[SONAR_GT], truths[SIM_GT], tm, tend))

        # the pose against Gazebo's, without the error of the chosen ground truth (and over the whole window)
        gz = None
        if GT != SIM_GT and len(truths[SIM_GT]):
            sim = truths[SIM_GT]
            gz = score(e, sim[(sim[:, 0] >= min(t0, tm)) & (sim[:, 0] < t1)], tm, tend, used_t)
        r.update({key: gz[key[len('gz_'):]] if gz else float('nan') for key, _, _ in GZ_METRICS})

        r['odom'] = None
        if map_to_odom is not None:
            o = odom[(odom[:, 0] >= t0) & (odom[:, 0] < t1)]
            r['odom'] = score(o, gt_odom[in_run], tm, tend, used_t)
        r.update({key: r['odom'][key[len('odom_'):]] if r['odom'] else float('nan') for key, _, _ in ODOM_METRICS})
        r['map_to_odom'] = map_to_odom
        runs.append(r)
    return runs


def reference_check(sonar, sim, tm, tend):
    """The sonar ground truth scored against Gazebo's over tm .. tend (the REF_METRICS, nan
    without both), and how much of the window it covers."""
    nan = {key: float('nan') for key, _, _ in REF_METRICS}
    if len(sonar) == 0 or len(sim) == 0:
        return nan
    # the sonar ground truth as an estimate: (t, x, y, heading, no stds, z, no std)
    as_estimate = np.column_stack([sonar[:, 0:4], np.zeros((len(sonar), 3)), sonar[:, 5], np.zeros(len(sonar))])
    r = score(as_estimate, sim, tm, tend, np.empty(0))
    if r is None:
        return nan
    in_window = sim[(sim[:, 0] >= tm) & (sim[:, 0] <= tend), 0]
    cover = 100.0 * near_truth(in_window, sonar[:, 0]).mean() if len(in_window) else float('nan')
    return dict(ref_rmse_x=r['rmse_x'], ref_rmse_y=r['rmse_y'], ref_rmse_xy=r['rmse_xy'],
                ref_hdg_rmse=r['hdg_rmse'], ref_rmse_z=r['rmse_z'], ref_cover_pct=cover)


def default_truth(params):
    """truth_topic from an EKF parameters yaml (any node's ros__parameters); SONAR_GT without one."""
    def find(node):
        if isinstance(node, dict):
            if isinstance(node.get('ros__parameters'), dict) and 'truth_topic' in node['ros__parameters']:
                return node['ros__parameters']['truth_topic']
            return next((t for t in map(find, node.values()) if t), None)
        return None
    try:
        with open(params) as f:
            return find(yaml.safe_load(f)) or SONAR_GT
    except OSError:
        print(f'{params}: not found, scoring against {SONAR_GT}', file=sys.stderr)
        return SONAR_GT


def mean_ci(values):
    """Mean and 95 % CI half-width (Student's t, M - 1 dof); half-width nan for fewer than 2 values."""
    v = np.asarray(values, dtype=float)
    v = v[~np.isnan(v)]
    if len(v) < 2:
        return (v.mean() if len(v) else float('nan')), float('nan')
    return v.mean(), stats.t.ppf(0.975, len(v) - 1) * v.std(ddof=1) / math.sqrt(len(v))


def paired(results, labels):
    """Every later group against the first, run by run with the same seed folder and run number:
    one dict per (group, metric). Empty with fewer than 2 groups or 2 pairs."""
    if len(labels) < 2:
        return []
    by_key = {lbl: {(r['seed'], r['run']): r for l, r in results if l == lbl and r['seed'].isdigit()}
              for lbl in labels}
    first = labels[0]
    rows = []
    for other in labels[1:]:
        keys = sorted(set(by_key[first]) & set(by_key[other]), key=lambda k: (int(k[0]), k[1]))
        for key, title, fmt in PAIRED_METRICS:
            a = np.array([by_key[first][k][key] for k in keys], dtype=float)
            b = np.array([by_key[other][k][key] for k in keys], dtype=float)
            ok = np.isfinite(a) & np.isfinite(b)
            a, b = a[ok], b[ok]
            if len(a) < 2:
                continue
            d = b - a
            mean, half = mean_ci(d)
            p = stats.ttest_rel(b, a).pvalue if np.any(d != d[0]) else (1.0 if d[0] == 0 else 0.0)
            rows.append(dict(first=first, other=other, metric=key, title=title, fmt=fmt, pairs=len(d),
                             unpaired=len(by_key[first]) + len(by_key[other]) - 2 * len(keys),
                             mean_first=a.mean(), mean_other=b.mean(), diff=mean, ci_half=half,
                             ci_lo=mean - half, ci_hi=mean + half, p=p, lower=int((d < 0).sum())))
    return rows


def plot_axes(r, label, path, frame):
    """x, y, heading and z over time: truth vs EKF (left), error with the EKF's +-2 sigma (right)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    rows = [(AXES[frame][0], r['gx'], r['ekf_xy'][:, 0], r['ex'], r['sig'][:, 0]),
            (AXES[frame][1], r['gy'], r['ekf_xy'][:, 1], r['ey'], r['sig'][:, 1]),
            ('heading [deg]', r['g_psi'], r['ex_psi'], r['eh'], r['sig'][:, 2]),
            ('z, up [m]', r['gz'], r['ekf_z'], r['ez'], r['sig_z'])]
    fig, ax = plt.subplots(4, 2, figsize=(13, 11), sharex=True)
    t = r['t']
    for i, (name, truth, est, err, sig) in enumerate(rows):
        a, b = ax[i, 0], ax[i, 1]
        a.plot(t, truth, color=TRUTH_COLOUR, lw=1.2, label='ground truth')
        a.plot(t, est, color=EKF_COLOUR, lw=1.2, label='EKF')
        a.set_ylabel(name)
        b.fill_between(t, -2 * sig, 2 * sig, color=EKF_COLOUR, alpha=0.2, label='EKF ±2σ')
        b.plot(t, err, color=EKF_COLOUR, lw=1.2, label='error (EKF − truth)')
        b.axhline(0, color='k', lw=0.5)
        b.set_ylabel(name.replace('[', 'error ['))
        scored = np.isfinite(err) & (sig > 0)
        inside = f'{100.0 * np.mean(np.abs(err[scored]) <= 2 * sig[scored]):.0f} % of the time' if scored.any() else 'not scored'
        b.text(0.01, 0.95, f'within ±2σ: {inside} (≈95 % if the EKF is honest)',
               transform=b.transAxes, va='top', fontsize=8)
        for c in (a, b):  # shade stretches without sonar updates
            c.fill_between(t, 0, 1, where=r['no_sonar'], transform=c.get_xaxis_transform(),
                           color=NO_SONAR_COLOUR, alpha=0.12, lw=0, label=f'no sonar update > {SONAR_GAP:g} s')
            c.grid(alpha=0.3)
    ax[0, 0].legend(fontsize=8, loc='best')
    ax[0, 1].legend(fontsize=8, loc='lower left')
    for c in ax[3]:
        c.set_xlabel('time since motion start [s]')
    fig.suptitle(f"{label}: {r['bag']} run {r['run']}, {frame} frame   RMSE x {r['rmse_x']:.3f}  y {r['rmse_y']:.3f} m, "
                 f"heading {r['hdg_rmse']:.2f} deg", fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def pool_view(r, pool, frame):
    """The pool walls as a closed line, and the lower and upper corner of a trajectory plot."""
    width, length = pool
    walls = np.array([(0, 0), (width, 0), (width, length), (0, length), (0, 0)], dtype=float)
    if frame == 'odom':
        walls = into_frame(walls, r['map_to_odom'])
    # zoom on the run (1 m margin), but show any wall within 3 m of it (the walls the sonars see)
    pts = np.vstack([r['gt_xy'], r['ekf_xy']])
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    wall_lo, wall_hi = walls.min(axis=0), walls.max(axis=0)
    return (walls, np.where(lo - wall_lo < 3.0, wall_lo - 0.5, lo - 1.0),
            np.where(wall_hi - hi < 3.0, wall_hi + 0.5, hi + 1.0))


def plot_trajectory(r, label, path, pool, frame):
    """Top-down pool view of one run: ground truth, EKF, and EKF stretches without sonar updates."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    gt, ekf = r['gt_xy'], r['ekf_xy']
    fig, ax = plt.subplots(figsize=(7, 7))
    walls, view_lo, view_hi = pool_view(r, pool, frame)
    ax.plot(walls[:, 0], walls[:, 1], color='0.3', lw=3, label='pool walls')
    # a NaN wherever the truth has a gap, so that no line is drawn across it
    gt_line = np.insert(gt, np.where(np.diff(r['gt_t']) > TRUTH_GAP)[0] + 1, np.nan, axis=0)
    ax.plot(gt_line[:, 0], gt_line[:, 1], color=TRUTH_COLOUR, lw=1.5, label='ground truth')
    ax.plot(ekf[:, 0], ekf[:, 1], color=EKF_COLOUR, lw=1.5, label='EKF')
    gap = np.where(r['no_sonar'][:, None], ekf, np.nan)  # NaN breaks the line outside the gaps
    ax.plot(gap[:, 0], gap[:, 1], color=NO_SONAR_COLOUR, lw=3, alpha=0.7,
            label=f'EKF, no sonar update for > {SONAR_GAP:g} s')
    ax.plot(*gt[0], 'o', color='tab:green', ms=9, label='start')
    ax.plot(*gt[-1], 's', color=TRUTH_COLOUR, ms=8, label='end (truth)')
    ax.plot(*ekf[-1], 's', color=EKF_COLOUR, ms=8, label='end (EKF)')

    ax.set_xlim(view_lo[0], view_hi[0])
    ax.set_ylim(view_lo[1], view_hi[1])
    ax.set_aspect('equal')
    ax.set_xlabel(AXES[frame][0])
    ax.set_ylabel(AXES[frame][1])
    ax.set_title(f"{label}: {r['bag']} run {r['run']}, {frame} frame\n"
                 f"RMSE x {r['rmse_x']:.3f}  y {r['rmse_y']:.3f}  xy {r['rmse_xy']:.3f} m, final {r['final']:.3f} m",
                 fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc='upper left', bbox_to_anchor=(1.02, 1.0))  # outside, so it never hides the path
    fig.savefig(path, dpi=110, bbox_inches='tight')
    plt.close(fig)


class Tee:
    """A text stream that also writes everything into a second one."""

    def __init__(self, stream, copy):
        self.stream, self.copy = stream, copy

    def write(self, text):
        self.copy.write(text)
        return self.stream.write(text)

    def flush(self):
        self.stream.flush()


def main():
    global GT, LATE
    parser =argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bags', nargs='*', help='bag folders, all in one group')
    parser.add_argument('-g', '--group', nargs='+', action='append', default=[], metavar=('LABEL', 'BAG'),
                        help='a labelled group of bags (the trials of one setting); repeatable')
    parser.add_argument('--pool', nargs=2, type=float, default=[15.0, 25.0], metavar=('WIDTH', 'LENGTH'),
                        help='pool size for the trajectory plot walls [m] (default 15 25, the sim pool)')
    parser.add_argument('--min-moving', type=float, default=5.0, metavar='S',
                        help='skip runs shorter than this [s] (default 5)')
    parser.add_argument('--paper', action='store_true',
                        help='also save IEEE column-width PDF figures in paper/')
    parser.add_argument('--one-run-per-bag', action='store_true',
                        help=f'bags without {RUN} only: do not split them into runs')
    parser.add_argument('--params', default=PARAMS, metavar='YAML',
                        help='EKF parameters yaml whose truth_topic picks the ground truth '
                             '(default: ekf_sim_5sonar.yaml)')
    parser.add_argument('--truth-topic', metavar='TOPIC',
                        help=f'ground truth to score against, instead of the yaml\'s: {SONAR_GT} or {SIM_GT}')
    parser.add_argument('--late', type=float, default=LATE, metavar='S',
                        help=f'hdg late: the heading RMSE over the last S seconds of each run (default {LATE:g})')
    args = parser.parse_args()
    GT =args.truth_topic or default_truth(args.params)
    LATE = args.late
    if GT not in (SONAR_GT, SIM_GT):
        parser.error(f'the ground truth must be {SONAR_GT} or {SIM_GT}, not {GT}')

    printed = io.StringIO()  # everything shown in the terminal, saved next to the graphs
    with contextlib.redirect_stdout(Tee(sys.stdout, printed)), contextlib.redirect_stderr(Tee(sys.stderr, printed)):
        out_dir = analyse(args, parser)
    with open(os.path.join(out_dir, 'report.txt'), 'w') as f:
        f.write(f"analyze-ekf {shlex.join(sys.argv[1:])}\n\n{printed.getvalue()}")


def analyse(args, parser):
    """Score the bags, print the report and save the CSVs and plots; returns the output folder."""
    groups = [(g[0], g[1:]) for g in args.group]
    if args.bags:
        groups.insert(0, ('runs', args.bags))
    if not groups or any(not bags for _, bags in groups):
        parser.error('give bag folders, or -g LABEL BAG [BAG ...] with at least one bag each')

    results = []  # (group label, run dict)
    for label, bags in groups:
        for bag in bags:
            results += [(label, r) for r in analyse_bag(bag, args.min_moving, not args.one_run_per_bag)]
    if not results:
        sys.exit('no runs with ground truth found')

    print(f'ground truth: {GT}\n')
    has_odom = any(r['odom'] for _, r in results)
    has_ref = any(not math.isnan(r['ref_rmse_xy']) for _, r in results)
    has_gz = any(not math.isnan(r['gz_hdg_rmse']) for _, r in results)
    gz_name = f'map frame vs {SIM_GT}'
    tables = ([(f'map frame vs {GT}', METRICS)] + ([(f'odom frame vs {GT}', ODOM_METRICS)] if has_odom else [])
              + ([(gz_name, GZ_METRICS)] if has_gz else [])
              + ([(f'reference check ({SONAR_GT} vs {SIM_GT})', REF_METRICS)] if has_ref else []))

    # ---- per group: mean ± 95 % CI (also for the summary CSV) ----
    labels = [label for label, _ in groups if any(l == label for l, _ in results)]
    summary, rows = [], {}
    for key, title, fmt in [m for _, metrics in tables for m in metrics]:
        cells = []
        for lbl in labels:
            values = [r[key] for l, r in results if l == lbl]
            mean, half = mean_ci(values)
            known = [v for v in values if not np.isnan(v)]
            median, low, high = (np.median(known), min(known), max(known)) if known else (np.nan,) * 3
            summary.append(dict(group=lbl, metric=key, runs=len(known), median=median, min=low, max=high,
                                mean=mean, ci_half=half, ci_lo=mean - half, ci_hi=mean + half))
            cells.append(f'{mean:{fmt}}' + ('' if math.isnan(half) else f' ± {half:{fmt}} [{mean - half:{fmt}}, {mean + half:{fmt}}]'))
        rows[key] = (title, cells)

    if len(results) == 1:
        # one run: a short vertical report (a group summary would only repeat it)
        _, r = results[0]
        print(f"{r['bag']} run {r['run']}: {r['run_s']:.1f} s evaluated")
        units = dict(rmse_x='m', rmse_y='m', rmse_xy='m', var_x='m^2', var_y='m^2', max_x='m', max_y='m',
                     final='m', hdg_rmse='deg', hdg_late=f'deg, last {LATE:g} s', ce='m per sonar update', truth_pct='% of EKF samples scored', sonar_pct='% of measurements')
        if has_odom:
            print(f"  {'':<10}{'map':>12}{'odom':>12}")
        for key, title, fmt in METRICS:
            odom = ''
            if has_odom:
                odom = f"{r['odom_' + key]:>12{fmt}}" if key in POSE_KEYS else ' ' * 12
            print(f'  {title:<10}{r[key]:>12{fmt}}{odom}  {units.get(key, "")}')
        print(f"  {'IMU bias':<10}  ax {r['bias_ax']:+.4f}  ay {r['bias_ay']:+.4f}  m/s^2 (mean over the still start)")
        if has_gz:
            print(f'  {gz_name}:')
            for key, title, fmt in GZ_METRICS:
                unit = 'deg' if 'hdg' in key else '%' if 'pct' in key else 'm'
                print(f"  {title:<12}{r[key]:>10{fmt}}  {unit}" + (f', last {LATE:g} s' if key.endswith('late') else ''))
        if has_ref:
            print(f'  reference check ({SONAR_GT} vs {SIM_GT}):')
            for key, title, fmt in REF_METRICS:
                print(f"  {title:<12}{r[key]:>10{fmt}}  {'% of the run' if key == 'ref_cover_pct' else 'deg' if 'hdg' in key else 'm'}")
    else:
        # ---- per run ----
        gw = max(8, max(len(l) for l, _ in results) + 2)  # group column fits the longest label
        for name, metrics in tables:
            print(f'{name}:')
            print(f"{'group':<{gw}}{'bag':<36}{'run':>4}{'run s':>9}" + ''.join(f'{t:>12}' for _, t, _ in metrics))
            for label, r in results:
                print(f"{label:<{gw}}{r['bag']:<36}{r['run']:>4}{r['run_s']:>9.1f}"
                      + ''.join(f'{r[k]:>12{f}}' for k, _, f in metrics))
            print()
        print(f'(m, deg; hdg late over the last {LATE:g} s of each run; CE in m per sonar update; '
              'still-start accel bias per run is in the runs CSV)')

        # ---- per group ----
        titles = [lbl + f" (M={sum(l == lbl for l, _ in results)})" for lbl in labels]
        cw = 2 + max(len(c) for c in titles + [c for _, cells in rows.values() for c in cells])  # column fits the widest cell
        for name, metrics in tables:
            print()
            print(f'{name:<12}' + ''.join(f'{t:>{cw}}' for t in titles))
            for key, _, _ in metrics:
                title, cells = rows[key]
                print(f'{title:<12}' + ''.join(f'{c:>{cw}}' for c in cells))
        if any(sum(l == lbl for l, _ in results) < 2 for lbl in labels):
            print('(no CI for a group with fewer than 2 runs)')

    # ---- paired: every later group against the first, by seed ----
    pairs = paired(results, labels)
    for other in labels[1:]:
        rows_o = [row for row in pairs if row['other'] == other]
        if not rows_o:
            continue
        first = rows_o[0]['first']
        print(f"\npaired by seed: {other} - {first} (M={max(row['pairs'] for row in rows_o)} pairs"
              + (f", {rows_o[0]['unpaired']} runs without a partner" if rows_o[0]['unpaired'] else '') + ')')
        cells = [(f"{row['mean_first']:{row['fmt']}}", f"{row['mean_other']:{row['fmt']}}",
                  f"{row['diff']:+{row['fmt']}} ± {row['ci_half']:{row['fmt']}} "
                  f"[{row['ci_lo']:+{row['fmt']}}, {row['ci_hi']:+{row['fmt']}}]") for row in rows_o]
        w = [max(len(first), max(len(c[0]) for c in cells)) + 2, max(len(other), max(len(c[1]) for c in cells)) + 2,
             max(len('other - first'), max(len(c[2]) for c in cells)) + 2]
        print(f"{'':<12}{first:>{w[0]}}{other:>{w[1]}}{'other - first':>{w[2]}}{'p':>9}{'lower':>9}")
        for row, c in zip(rows_o, cells):
            print(f"{row['title']:<12}{c[0]:>{w[0]}}{c[1]:>{w[1]}}{c[2]:>{w[2]}}{row['p']:>9.3g}"
                  f"{row['lower']:>5}/{row['pairs']:<3}")
    if pairs:
        print(f'(other - first: mean per-pair difference, 95 % CI; p: paired t-test; '
              f'lower: pairs where the other group is lower; gz: heading vs {SIM_GT}; '
              f'ref: {SONAR_GT} vs {SIM_GT}; the rest vs {GT})')

    # ---- outputs, always: kf_runs/analysis/<time of the analysis>/ ----
    root = os.environ.get('PIXI_PROJECT_ROOT', os.getcwd())
    out_dir = os.path.join(root, 'kf_runs', 'analysis', time.strftime('%Y_%m_%d_%H_%M_%S'))
    group_dirs = {lbl: os.path.join(out_dir, re.sub(r'[^A-Za-z0-9_.-]+', '_', lbl)) for lbl in labels}  # label as a safe folder name

    # per group: runs.csv, summary.csv
    run_keys = ['bag', 'seed', 'run', 'run_s'] + [k for _, metrics in tables for k, _, _ in metrics] + ['bias_ax', 'bias_ay']
    for lbl, group_dir in group_dirs.items():
        os.makedirs(group_dir, exist_ok=True)
        with open(os.path.join(group_dir, 'runs.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(run_keys)
            for label, r in results:
                if label == lbl:
                    w.writerow([r[k] for k in run_keys])
        with open(os.path.join(group_dir, 'summary.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=['metric', 'runs', 'mean', 'ci_half', 'ci_lo', 'ci_hi', 'median', 'min', 'max'])
            w.writeheader()
            for row in summary:
                if row['group'] == lbl:
                    w.writerow({key: row[key] for key in w.fieldnames})

    if pairs:
        with open(os.path.join(out_dir, 'paired.csv'), 'w', newline='') as f:
            fields = ['first', 'other', 'metric', 'pairs', 'mean_first', 'mean_other', 'diff', 'ci_half',
                      'ci_lo', 'ci_hi', 'p', 'lower']
            w = csv.DictWriter(f, fieldnames=fields, extrasaction='ignore')
            w.writeheader()
            w.writerows(pairs)

    # per frame: the run's metrics and samples as seen in that frame
    views = {'map': [(label, r) for label, r in results]}
    if has_odom:
        views['odom'] = [(label, {**r, **r['odom']}) for label, r in results if r['odom']]

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for frame, runs in views.items():
        suffix = '' if frame == 'map' else '_' + frame
        # per run, in its group folder: trajectory and per-axis plots
        for label, r in runs:
            # batch-sim / replay-ekf bags of one second share a name: put the seed first
            seed = f"seed{r['seed']}_" if str(r.get('seed', '')).isdigit() else ''
            base = os.path.join(group_dirs[label], f"{seed}{r['bag']}_run{r['run']}")
            plot_trajectory(r, label, f'{base}_trajectory{suffix}.png', args.pool, frame)
            plot_axes(r, label, f'{base}_axes{suffix}.png', frame)

        # every run overlaid: errors.png / errors_odom.png
        fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
        # a colour and line style per run; too many runs to tell apart: per group
        per_run = len(results) <= len(RUN_COLOURS) * len(RUN_STYLES)
        for label, r in runs:
            if per_run:  # by the run's place in results, so it looks the same in both frames
                i = next(i for i, (_, m) in enumerate(results) if (m['bag'], m['run']) == (r['bag'], r['run']))
                name = (f'{label}: ' if len(labels) > 1 else '') + f"{r['bag']} run {r['run']}"
            else:
                i = labels.index(label)
                name = f"{label} ({sum(l == label for l, _ in runs)} runs)"
            style = dict(color=RUN_COLOURS[i % len(RUN_COLOURS)],
                         ls=RUN_STYLES[i // len(RUN_COLOURS) % len(RUN_STYLES)])
            for a, key in zip(ax, ('ex', 'ey', 'eh', 'ez')):
                a.plot(r['t'], r[key], lw=1, alpha=0.85, label=name, **style)
        for a, ylabel in zip(ax, [f'{AXES[frame][0][:-4]} error [m]', f'{AXES[frame][1][:-4]} error [m]', 'heading error [deg]', 'z error [m]']):
            a.set_ylabel(ylabel)
            a.axhline(0, color='k', lw=0.5)
            a.grid(alpha=0.3)
        ax[0].set_title(f'{frame} frame')
        ax[3].set_xlabel('time since motion start [s]')
        handles = dict((h.get_label(), h) for h in ax[0].lines if not h.get_label().startswith('_'))
        legend = fig.legend(handles.values(), handles.keys(), fontsize=8, ncol=2, loc='lower center')
        for h in legend.legend_handles:
            h.set_linewidth(2.5)
        rows_used = (len(handles) + 1) // 2
        fig.tight_layout(rect=(0, (0.2 * rows_used + 0.1) / 11, 1, 1))  # room below for the legend
        fig.savefig(os.path.join(out_dir, f'errors{suffix}.png'), dpi=110)
        plt.close(fig)

    if args.paper:
        import paper_plots
        print('\npaper figures (paper/*.pdf), runs numbered as:')
        print(paper_plots.save_all(out_dir, results, views, labels, args.pool))

    print(f"\nsaved in {out_dir}/: errors.png, and per group ({', '.join(os.path.basename(d) + '/' for d in group_dirs.values())}) "
          f"runs.csv, summary.csv and each run's _trajectory.png / _axes.png"
          + (', and the odom-frame plots (*_odom.png)' if has_odom else '')
          + (', paired.csv' if pairs else '')
          + '; this output is in report.txt')
    return out_dir

if __name__ == '__main__':
    main()
