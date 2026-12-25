#!/usr/bin/env python3
"""Run the zig-zag sim many times, each with its own random seed, and record each run's bag.

  pixi run batch-sim --name baseline -n 30 --jobs 2
  pixi run batch-sim --name sideslip -n 30 --ekf use_no_sideslip:=true --driver yaw:=true
  pixi run batch-sim --name no_recovery -n 30 --ekf gate_reset_count:=0
  pixi run batch-sim --name imu_only -n 30 --imu-only

Every run is a fresh launch: headless Gazebo, the EKF, then the zig-zag driver,
recorded into its own bag with both ground truths, /pose_gt_sonar (the reference
sonars) and /pose_gt_sim (Gazebo), so one bag is exactly one run. Run k gets seed --first-seed + 10 k, for the sonar dropouts and
outliers, the water disturbances and Gazebo's sensor noise. The same seed in two
conditions gives both the same disturbances, so they can be compared run by run
(the timing, and so the exact readings, still differ a little).

  --robot NAME   5sonar (default) or 7sonar: the sim's config:=gazebo_<NAME>, the EKF's robot:=<NAME>
                 and the driver's config:=gazebo_<NAME>
  --ekf ARG      launch argument for ekf_planar_sim.launch.py, e.g. use_no_sideslip:=true; repeatable
  --driver ARG   parameter for zigzag_driver, e.g. yaw:=true; repeatable
  --imu-only     the baseline: the EKF ignores the horizontal sonars and only integrates
                 the IMU (the same as --ekf use_sonar:=false); --dead-reckoning, its old name,
                 still works. Same seeds, so it pairs with the other conditions run by run
                 (nearly: for conditions that change only the filter, replay one batch with
                 replay-ekf instead, which pairs exactly)

The other settings come from uwr_gazebo config/gazebo_<robot>.yaml and the EKF's
yaml (ekf_sim_<robot>.yaml). Do not change them (or the code) while a batch, or a set of conditions to
be compared, is running.

Output, in kf_runs/batch_rosbags/<name>_<date>/:
  <seed>/ekf_sim_*/   the bag of that run
  <seed>/*.log        what the sim, EKF and driver printed
  manifest.csv        seed, bag, status and notes per run; the settings are in batch.txt
Nothing is analysed: at the end the analyze-ekf command for the batch is printed. Its
--truth-topic picks the ground truth (default /pose_gt_sonar); with --driver yaw:=true use
/pose_gt_sim, as the sonar one has gaps on the 45 deg legs.

--jobs N runs N sims at a time. Each has its own ROS domain (78, 79, ...), Gazebo
partition and temporary folder, so they do not hear each other or a sim you have
open. About 1.5 minutes per run, so 30 runs take about 45 / N minutes if the
machine keeps up. An overloaded machine can drop sensor messages and change the
results: compare N imu and N sonar in runs.csv with a --jobs 1 batch, and use the
same --jobs for all conditions you compare. Do not run two batches at once.
"""
import argparse
import concurrent.futures
import csv
import os
import queue
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

import yaml

ROOT = os.environ.get('PIXI_PROJECT_ROOT', os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FIRST_DOMAIN = 78       # ROS_DOMAIN_ID of the first job; job j gets FIRST_DOMAIN + j
READY_TIMEOUT = 120     # [s] for the sim, and then for the EKF's bias measurement
DRIVER_TIMEOUT = 300    # [s] for the whole zig-zag run
ATTEMPTS = 2            # tries per seed: a run whose bag misses a needed topic is run again
NEEDED = ('/clock', '/imu/data', '/pose_gt_sim', '/pose_gt_sonar', '/run_in_progress')  # topics every bag must hold
TAIL_WAIT = 8           # [s] recorded after the driver stops (the analysis uses 2 s of sim time)


running = []                    # every launch and driver started, to stop them all on Ctrl+C
running_lock = threading.Lock()
stopping = threading.Event()


def job_env(job, tmp):
    """The environment of one job: apart from the other jobs and from your own sim."""
    folder = os.path.join(tmp, str(job))
    os.makedirs(folder)
    # TMPDIR: sim.launch.py writes the bridge's config to a fixed name in the temporary folder
    return dict(os.environ, ROS_DOMAIN_ID=str(FIRST_DOMAIN + job), GZ_PARTITION=f'uwr_batch_{job}',
                TMPDIR=folder, PYTHONUNBUFFERED='1')


def start(cmd, log, env):
    """Start a command in its own process group, writing its output to log."""
    with running_lock:
        if stopping.is_set():
            raise RuntimeError('stopped')
        running.append(subprocess.Popen(cmd, stdout=open(log, 'w'), stderr=subprocess.STDOUT, env=env,
                                        start_new_session=True))
        return running[-1]


def stop(proc, timeout=30):
    """Ctrl+C a launch's process group and wait; kill whatever is left of the group."""
    if proc is None:
        return
    for sig, wait in ((signal.SIGINT, timeout), (signal.SIGKILL, 5)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        end = time.time() + wait
        while time.time() < end:
            proc.poll()                      # reap, so the group can empty
            try:
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.2)


def stop_all():
    """Stop everything still running, when the batch is stopped. The jobs are stopped
    side by side; drivers first, then the EKFs, so the bags close while the sims run."""
    stopping.set()                               # no more launches
    for sig in (signal.SIGINT, signal.SIGTERM):  # a second Ctrl+C must not cut the clean-up short
        signal.signal(sig, signal.SIG_IGN)
    with running_lock:
        procs = list(running)
    for part, timeout in (('zigzag_driver', 5), ('ekf_planar_sim.launch.py', 30), ('sim.launch.py', 30)):
        layer = [p for p in procs if part in p.args]
        if layer:
            with concurrent.futures.ThreadPoolExecutor(len(layer)) as pool:
                list(pool.map(lambda p: stop(p, timeout), layer))


def wait_for_log(path, text, proc):
    """Wait until text appears in a log file."""
    end = time.time() + READY_TIMEOUT
    while time.time() < end:
        with open(path, errors='replace') as f:
            if text in f.read():
                return
        if proc.poll() is not None:
            break
        time.sleep(0.5)
    raise RuntimeError(f'no "{text}" in {os.path.basename(path)}')


def wait_for_imu(sim, env):
    """Wait until the sim publishes IMU data. `ros2 topic echo` gives up at once while
    the topic does not exist yet, so ask again until the time is up."""
    end = time.time() + READY_TIMEOUT
    while time.time() < end and sim.poll() is None:
        try:
            if subprocess.run(['ros2', 'topic', 'echo', '--once', '/imu/data'], env=env,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20).returncode == 0:
                return
        except subprocess.TimeoutExpired:
            pass
        time.sleep(1)
    raise RuntimeError('the sim published no IMU data (see sim.log)')


def one_run(folder, seed, robot, ekf_args, driver_args, env):
    """One sim run into folder; returns (bag path, notes)."""
    os.makedirs(folder)
    logs = {name: os.path.join(folder, name + '.log') for name in ('sim', 'ekf', 'driver')}
    sim_process = ekf_process = None
    try:
        # gazebo sim, headless; it publishes Gazebo's true pose on /pose_gt_sim
        sim_process = start(['ros2', 'launch', 'uwr_gazebo', 'sim.launch.py', 'gui:=false',
                             f'config:=gazebo_{robot}', f'seed:={seed}'], logs['sim'], env)
        wait_for_imu(sim_process, env)
        time.sleep(5)                        # let the spawned robot settle on the water
        
        # the EKF, the sonar ground truth (/pose_gt_sonar) and the bag recorder
        ekf_process = start(['ros2', 'launch', 'kalman_filter', 'ekf_planar_sim.launch.py',
                             f'robot:={robot}', f'bag_dir:={folder}', *ekf_args], logs['ekf'], env)
        wait_for_log(logs['ekf'], 'gyro bias', ekf_process)     # printed when the still window is over
        time.sleep(3)
        
        # driver
        driver_command = ['ros2', 'run', 'uwr_gazebo', 'zigzag_driver', '--ros-args',
                   '-p', 'use_sim_time:=true', '-p', f'seed:={seed}', '-p', f'config:=gazebo_{robot}']
        for arg in driver_args:
            driver_command += ['-p', arg]
        driver_process = start(driver_command, logs['driver'], env)
        try:
            if driver_process.wait(timeout=DRIVER_TIMEOUT) != 0:
                raise RuntimeError('the driver failed (see driver.log)')
        finally:
            stop(driver_process, 5)
        time.sleep(TAIL_WAIT)
    finally:
        stop(ekf_process)                            # first, so the bag is closed while the sim still runs
        stop(sim_process)

    bags = [d for d in os.listdir(folder) if d.startswith('ekf_sim_')
            and os.path.exists(os.path.join(folder, d, 'metadata.yaml'))]
    if len(bags) != 1:
        raise RuntimeError('no closed bag')
    # the recorder can start before it has found every publisher, and then never records them
    with open(os.path.join(folder, bags[0], 'metadata.yaml')) as f:
        info = yaml.safe_load(f)['rosbag2_bagfile_information']
    counts = {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}
    missing = [topic for topic in NEEDED if not counts.get(topic)]
    if missing:
        raise RuntimeError(f'the bag misses {", ".join(missing)}')
    with open(logs['driver'], errors='replace') as f:
        driver_log = f.read()
    with open(logs['ekf'], errors='replace') as f:
        ekf_log = f.read()
    notes = []
    if 'legs done' not in driver_log:        # kept: the driver steers by the truth, so this is the water's doing
        notes.append('driver did not finish all legs (see driver.log)')
    notes += [f'{bias} not measured' for bias in ('gyro bias', 'accel bias', 'accel z bias')
              if f'{bias} not measured' in ekf_log]
    return os.path.join(folder, bags[0]), '; '.join(notes)


def git_state():
    """The commit the batch runs on, and whether the working tree differs from it."""
    def git(*args):
        return subprocess.run(['git', '-C', ROOT, *args], capture_output=True, text=True).stdout.strip()
    return git('rev-parse', '--short', 'HEAD') + (' + uncommitted changes' if git('status', '--porcelain') else '')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--name', required=True, help='name of this condition, e.g. baseline')
    parser.add_argument('-n', '--runs', type=int, default=30, help='number of runs (default 30)')
    parser.add_argument('--first-seed', type=int, default=10, help='seed of the first run (default 10)')
    parser.add_argument('--robot', choices=('5sonar', '7sonar'), default='5sonar',
                        help='which robot: the sim, EKF and driver configs (default 5sonar)')
    parser.add_argument('--ekf', action='append', default=[], metavar='NAME:=VALUE')
    parser.add_argument('--driver', action='append', default=[], metavar='NAME:=VALUE')
    parser.add_argument('-j', '--jobs', type=int, default=1, help='sims run at the same time (default 1)')
    parser.add_argument('--imu-only', '--dead-reckoning', dest='imu_only', action='store_true',
                        help='IMU only: the EKF ignores the horizontal sonars (--ekf use_sonar:=false); '
                             '--dead-reckoning is its old name')
    args = parser.parse_args()
    if not 1 <= args.jobs <= 20:
        parser.error('--jobs must be 1 to 20')
    if args.imu_only:
        args.ekf.append('use_sonar:=false')

    batch = os.path.join(ROOT, 'kf_runs', 'batch_rosbags', f"{args.name}_{time.strftime('%Y_%m_%d_%H_%M_%S')}")
    os.makedirs(batch)
    commit = git_state()
    with open(os.path.join(batch, 'batch.txt'), 'w') as f:
        f.write(f'command: {" ".join(sys.argv)}\ncommit: {commit}\n')
    if commit.endswith('changes'):
        print('note: uncommitted changes; commit before the runs you will report, so they can be repeated')
    print(f'{args.runs} runs into {batch}')

    # kill the launches (they are in their own process groups) when this script is stopped
    signal.signal(signal.SIGTERM, lambda *_: sys.exit('stopped'))

    tmp = tempfile.mkdtemp(prefix='uwr_batch_')
    free = queue.Queue()                             # environments not in use by a run
    for job in range(args.jobs):
        free.put(job_env(job, tmp))

    def run(seed):
        """One run on a free job; returns (manifest row, bag or None, wall time)."""
        env = free.get()
        began = time.time()
        folder = os.path.join(batch, str(seed))
        try:
            for attempt in range(1, ATTEMPTS + 1):
                try:
                    bag, notes = one_run(folder, seed, args.robot, args.ekf, args.driver, env)
                    if attempt > 1:
                        notes = '; '.join(filter(None, [f'attempt {attempt}', notes]))
                    return [seed, os.path.relpath(bag, batch), 'ok', notes], bag, time.time() - began
                except Exception as error:           # one bad run must not end the batch
                    if attempt == ATTEMPTS or stopping.is_set():
                        return [seed, '', 'FAILED', str(error)], None, time.time() - began
                    print(f'seed {seed}: {error}; running it again', flush=True)
                    shutil.rmtree(folder, ignore_errors=True)
        finally:
            free.put(env)

    good = {}                                        # seed -> bag
    with open(os.path.join(batch, 'manifest.csv'), 'w', newline='') as f:
        manifest = csv.writer(f)
        manifest.writerow(['seed', 'bag', 'status', 'notes'])
        pool = concurrent.futures.ThreadPoolExecutor(args.jobs)
        try:                                         # spaced seeds: neighbouring ones share random streams
            futures = [pool.submit(run, args.first_seed + 10 * k) for k in range(args.runs)]
            for done, future in enumerate(concurrent.futures.as_completed(futures), 1):
                row, bag, took = future.result()
                if bag:
                    good[row[0]] = bag
                manifest.writerow(row)               # in the order the runs end
                f.flush()
                print(f'run {done}/{args.runs} seed {row[0]}: {row[2]} {row[3]} ({took:.0f} s)', flush=True)
        finally:
            if sys.exc_info()[0]:                    # the batch was stopped
                pool.shutdown(wait=False, cancel_futures=True)
                stop_all()
            pool.shutdown()
            shutil.rmtree(tmp, ignore_errors=True)
    good = [good[seed] for seed in sorted(good)]

    if not good:
        sys.exit(f'every run failed; see the logs in {batch}')
    print(f'\n{len(good)} of {args.runs} runs recorded in {os.path.relpath(batch, ROOT)}\n'
          f'Analyse them:\n  pixi run analyze-ekf --one-run-per-bag -g {args.name} {os.path.relpath(batch, ROOT)}/*/ekf_sim_*\n'
          f'Replay them with other filter settings (paired exactly by seed):\n'
          f'  pixi run replay-ekf --name NAME --from {os.path.relpath(batch, ROOT)} --ekf NAME:=VALUE')


if __name__ == '__main__':
    main()
