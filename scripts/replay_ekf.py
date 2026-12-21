#!/usr/bin/env python3
"""Run the planar EKF again on recorded sim bags, with other filter settings, so that conditions
that differ only in the filter see exactly the same run: the same trajectory, sensor readings,
dropouts and ground truths.

  pixi run replay-ekf --name ekf --from kf_runs/batch_rosbags/ekf_sim_2026_12_20_18_46_09 -j 4
  pixi run replay-ekf --name dead_reckoning --from kf_runs/batch_rosbags/ekf_sim_2026_12_20_18_46_09 --dead-reckoning -j 4
  pixi run replay-ekf --name no_recovery --from kf_runs/batch_rosbags/ekf_sim_2026_12_20_18_46_09 --ekf gate_reset_count:=0

Two live batch-sim batches with the same seeds are only nearly paired: the sim is separate
processes, so message timing differs between launches, and with it which sonar readings drop
out and when the water disturbances are applied. A replay feeds every condition the same
recorded inputs instead. Replay the baseline too (no --ekf), so every condition you compare
goes through the same replay.

Each bag of the source batch (<seed>/ekf_sim_*/) is played into a fresh
ekf_planar_sim.launch.py with reference:=false and its recorder. Played: the recorded /clock (so
the EKF runs on the same sim time), the IMUs, every /sonar/* topic, both ground truths and
/run_in_progress. Not played: the old EKF's output (/ekf_planar/*) and /tf, /tf_static, which
the new EKF publishes itself. The player starts paused and is resumed once the recorder (and the
EKF, for the IMU and clock) are subscribed to every played topic. A new bag with fewer than 98 %
of any played topic's messages is replayed once more, then marked FAILED. The new bag has the same topics as a live one, so analyze-ekf
reads it unchanged, and its parent folder is the seed, so analyze-ekf pairs it with the same
seed in other conditions.

  --from DIR     source batch folder (kf_runs/batch_rosbags/<name>_<date>, or a replay folder)
  --ekf ARG      launch argument for ekf_planar_sim.launch.py, e.g. gate_reset_count:=0; repeatable
  --dead-reckoning  the EKF ignores the horizontal sonars (the same as --ekf use_sonar:=false)
  --rate R       playback speed (default 1, as recorded). Faster is quicker but can drop messages:
                 check N imu / N sonar in runs.csv against a rate 1 replay
  -j, --jobs N   replays at a time, each in its own ROS domain (98, 99, ...)
  --truth-topic  ground truth the analysis scores against (default: the EKF yaml's)

Output, in kf_runs/replay_rosbags/<name>_<date>/:
  <seed>/ekf_sim_*/   the new bag
  <seed>/*.log        what the EKF launch and the player printed
  manifest.csv        seed, source bag, new bag, status and notes; batch.txt has the command and commit
and the analysis of all good replays in kf_runs/analysis/<date>/.
"""
import argparse
import concurrent.futures
import csv
import glob
import os
import queue
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import yaml

import batch_sim
from batch_sim import ROOT, git_state, start, stop, wait_for_log

FIRST_DOMAIN = 98  # ROS_DOMAIN_ID of the first job: apart from batch-sim's (78, ...) and your own sim
NOT_PLAYED = r'^/(ekf_planar/.*|tf|tf_static)$'
TAIL_WAIT = 3      # [s] recorded after the player ends
ATTEMPTS = 2       # a replay whose bag misses messages is done again this many times in all
COMPLETE = 0.98    # every played topic must reach this share of its message count in the source bag
EKF_INPUTS = ('/imu/data', '/clock')  # played topics the EKF must also be subscribed to before the start

# Runs in the job's environment: waits until every played topic has its subscribers (the recorder,
# and for EKF_INPUTS the EKF too), then resumes the paused player. argv: timeout, then topic=count ...
RESUME_WHEN_READY = r'''
import sys, time
import rclpy
from rosbag2_interfaces.srv import Resume
rclpy.init()
node = rclpy.create_node('replay_starter')
timeout = float(sys.argv[1])
wanted = dict(a.rsplit('=', 1) for a in sys.argv[2:])
end = time.time() + timeout
while True:
    missing = [t for t, n in wanted.items() if node.count_subscribers(t) < int(n)]
    if not missing:
        break
    if time.time() > end:
        sys.exit('not subscribed in time: ' + ' '.join(missing))
    rclpy.spin_once(node, timeout_sec=0.2)
client = node.create_client(Resume, '/rosbag2_player/resume')
if not client.wait_for_service(timeout_sec=max(end - time.time(), 5.0)):
    sys.exit('no /rosbag2_player/resume service')
future = client.call_async(Resume.Request())
rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
sys.exit(0 if future.done() else 'resume did not answer')
'''


def job_env(job, tmp):
    """The environment of one job: apart from the other jobs and from a sim you have open."""
    folder = os.path.join(tmp, str(job))
    os.makedirs(folder)
    return dict(os.environ, ROS_DOMAIN_ID=str(FIRST_DOMAIN + job), GZ_PARTITION=f'uwr_replay_{job}',
                TMPDIR=folder, PYTHONUNBUFFERED='1')


def stop_all():
    """Stop everything still running when the replays are stopped: players first, then the EKF
    launches, so the bags close."""
    batch_sim.stopping.set()
    for sig in (signal.SIGINT, signal.SIGTERM):  # a second Ctrl+C must not cut the clean-up short
        signal.signal(sig, signal.SIG_IGN)
    with batch_sim.running_lock:
        procs = list(batch_sim.running)
    for part, timeout in (('play', 5), ('ekf_planar_sim.launch.py', 30)):
        layer = [p for p in procs if part in p.args]
        if layer:
            with concurrent.futures.ThreadPoolExecutor(len(layer)) as pool:
                list(pool.map(lambda p: stop(p, timeout), layer))


def message_counts(bag):
    """{topic: message count} from a bag's metadata.yaml."""
    with open(os.path.join(bag, 'metadata.yaml')) as f:
        info = yaml.safe_load(f)['rosbag2_bagfile_information']
    return {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}


def one_replay(source, folder, ekf_args, rate, env):
    """Replay one bag into folder; returns (new bag path, notes). Raises if the new bag misses messages."""
    os.makedirs(folder)
    logs = {name: os.path.join(folder, name + '.log') for name in ('ekf', 'play', 'start')}
    played = {t: n for t, n in message_counts(source).items() if n and not re.match(NOT_PLAYED, t)}
    ekf_process = None
    try:
        ekf_process = start(['ros2', 'launch', 'kalman_filter', 'ekf_planar_sim.launch.py', 'reference:=false',
                             f'bag_dir:={folder}', *ekf_args], logs['ekf'], env)
        wait_for_log(logs['ekf'], 'recording to', ekf_process)
        wait_for_log(logs['ekf'], 'EKF started', ekf_process)
        # paused until the recorder (and the EKF) are subscribed to every played topic, so nothing is missed
        player = start(['ros2', 'bag', 'play', source, '--exclude-regex', NOT_PLAYED, '--start-paused',
                        '--rate', str(rate), '--disable-keyboard-controls'], logs['play'], env)
        try:
            wanted = [f'{t}={2 if t in EKF_INPUTS else 1}' for t in played]
            starter = start([sys.executable, '-c', RESUME_WHEN_READY, str(batch_sim.READY_TIMEOUT), *wanted],
                            logs['start'], env)
            if starter.wait() != 0:
                raise RuntimeError('the player was not started (see start.log)')
            if player.wait() != 0:
                raise RuntimeError('the player failed (see play.log)')
        finally:
            stop(player, 5)
        time.sleep(TAIL_WAIT)
    finally:
        stop(ekf_process)

    bags = [d for d in os.listdir(folder) if d.startswith('ekf_sim_')
            and os.path.exists(os.path.join(folder, d, 'metadata.yaml'))]
    if len(bags) != 1:
        raise RuntimeError('no closed bag')
    recorded = message_counts(os.path.join(folder, bags[0]))
    short = [f'{t} {recorded.get(t, 0)}/{n}' for t, n in played.items() if recorded.get(t, 0) < COMPLETE * n]
    if short:
        raise RuntimeError('the new bag misses messages: ' + ', '.join(short))
    with open(logs['ekf'], errors='replace') as f:
        ekf_log = f.read()
    notes = [f'{bias} not measured' for bias in ('gyro bias', 'accel bias', 'accel z bias')
             if f'{bias} not measured' in ekf_log]
    return os.path.join(folder, bags[0]), '; '.join(notes)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--name', required=True, help='name of this condition, e.g. dead_reckoning')
    parser.add_argument('--from', dest='source', required=True, metavar='DIR', help='source batch folder')
    parser.add_argument('--ekf', action='append', default=[], metavar='NAME:=VALUE')
    parser.add_argument('--dead-reckoning', action='store_true',
                        help='IMU only: the EKF ignores the horizontal sonars (--ekf use_sonar:=false)')
    parser.add_argument('--rate', type=float, default=1.0, help='playback speed (default 1)')
    parser.add_argument('-j', '--jobs', type=int, default=1, help='replays at the same time (default 1)')
    parser.add_argument('--truth-topic', choices=['/pose_gt_sonar', '/pose_gt_sim'],
                        help="ground truth for the analysis (default: the EKF yaml's truth_topic)")
    args = parser.parse_args()
    if not 1 <= args.jobs <= 20:
        parser.error('--jobs must be 1 to 20')
    if args.dead_reckoning:
        args.ekf.append('use_sonar:=false')

    # the source bags by seed (the folder each bag is in)
    sources = {}
    for bag in glob.glob(os.path.join(args.source, '*', 'ekf_sim_*', 'metadata.yaml')):
        seed = os.path.basename(os.path.dirname(os.path.dirname(bag)))
        sources[seed] = os.path.dirname(bag)
    if not sources:
        parser.error(f'no bags in {args.source}/<seed>/ekf_sim_*/')
    seeds = sorted(sources, key=lambda s: (not s.isdigit(), int(s) if s.isdigit() else 0, s))

    out = os.path.join(ROOT, 'kf_runs', 'replay_rosbags', f"{args.name}_{time.strftime('%Y_%m_%d_%H_%M_%S')}")
    os.makedirs(out)
    commit = git_state()
    with open(os.path.join(out, 'batch.txt'), 'w') as f:
        f.write(f'command: {" ".join(sys.argv)}\nsource: {os.path.abspath(args.source)}\ncommit: {commit}\n')
    if commit.endswith('changes'):
        print('note: uncommitted changes; commit before the replays you will report, so they can be repeated')
    print(f'{len(seeds)} bags from {args.source} replayed into {out}')

    signal.signal(signal.SIGTERM, lambda *_: sys.exit('stopped'))
    tmp = tempfile.mkdtemp(prefix='uwr_replay_')
    free = queue.Queue()
    for job in range(args.jobs):
        free.put(job_env(job, tmp))

    def run(seed):
        """One replay on a free job; returns (manifest row, bag or None, wall time)."""
        env = free.get()
        began = time.time()
        folder = os.path.join(out, seed)
        try:
            for attempt in range(1, ATTEMPTS + 1):
                try:
                    bag, notes = one_replay(sources[seed], folder, args.ekf, args.rate, env)
                    break
                except Exception as error:
                    if attempt == ATTEMPTS or batch_sim.stopping.is_set():
                        raise
                    print(f'seed {seed}: {error}; replaying it again', flush=True)
                    shutil.rmtree(folder, ignore_errors=True)
            if attempt > 1:
                notes = '; '.join(filter(None, [notes, f'attempt {attempt}']))
            return [seed, sources[seed], os.path.relpath(bag, out), 'ok', notes], bag, time.time() - began
        except Exception as error:  # one bad replay must not end the others
            return [seed, sources[seed], '', 'FAILED', str(error)], None, time.time() - began
        finally:
            free.put(env)

    good = {}
    with open(os.path.join(out, 'manifest.csv'), 'w', newline='') as f:
        manifest = csv.writer(f)
        manifest.writerow(['seed', 'source', 'bag', 'status', 'notes'])
        pool = concurrent.futures.ThreadPoolExecutor(args.jobs)
        try:
            futures = [pool.submit(run, seed) for seed in seeds]
            for done, future in enumerate(concurrent.futures.as_completed(futures), 1):
                row, bag, took = future.result()
                if bag:
                    good[row[0]] = bag
                manifest.writerow(row)
                f.flush()
                print(f'replay {done}/{len(seeds)} seed {row[0]}: {row[3]} {row[4]} ({took:.0f} s)', flush=True)
        finally:
            if sys.exc_info()[0]:  # stopped
                pool.shutdown(wait=False, cancel_futures=True)
                stop_all()
            pool.shutdown()
            shutil.rmtree(tmp, ignore_errors=True)

    if not good:
        sys.exit(f'every replay failed; see the logs in {out}')
    good = [good[seed] for seed in seeds if seed in good]
    print(f'\n{len(good)} of {len(seeds)} bags replayed; analysing\n', flush=True)
    truth = ['--truth-topic', args.truth_topic] if args.truth_topic else []
    code = subprocess.run([sys.executable, os.path.join(ROOT, 'scripts', 'analyze_ekf.py'),
                           '--one-run-per-bag', *truth, '-g', args.name, *good]).returncode
    print(f'\nTo compare conditions, paired by seed, in one report:\n  pixi run analyze-ekf '
          f'{" ".join(["--one-run-per-bag", *truth])} -g {args.name} {os.path.relpath(out, ROOT)}/*/ekf_sim_* '
          f'-g OTHER kf_runs/replay_rosbags/OTHER_*/*/ekf_sim_*')
    sys.exit(code)


if __name__ == '__main__':
    main()
