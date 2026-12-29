#!/usr/bin/env python3
"""Lap-time trials for a Lab 4 planner on levine_obs (needs the sim running).

Each run: stop the car, reset it to the start pose, start a FRESH planner node
(--exe, default gap_follow/reactive_node) with its launch file's PARAMS plus any
overrides, and time one standing-start
counter-clockwise lap. A run fails on any collision (/ego_racecar/collision,
latched) or on timeout. A fresh node per run keeps runs independent (the node
remembers its dead-reckoned path and recent LiDAR dots).

  python3 lap_trial.py --runs 3 max_speed=3.0 lateral_accel=5.0
  python3 lap_trial.py --exe gap_fill/gap_fill_node --runs 3

Prints one line per run and a summary; appends JSON lines to --log.
"""
import argparse
import importlib.util
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

WS = os.path.expanduser('~/sim_ws')
# Found from this file's real location, so any link name in sim_ws/src works
SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
PACKAGES_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))   # holds gap_follow, gap_fill, ...
START = (-12.0, 0.0, 0.0)
LINE_X = -12.0          # finish line: x = -12, crossed in +x ...
LINE_HALF_WIDTH = 2.0   # ... with |y| below this (the bottom hallway)
MIN_LAP_PATH = 40.0     # m driven before a crossing counts (lap is ~65 m)


def load_launch_params(path):
    spec = importlib.util.spec_from_file_location('launch_mod', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return dict(mod.PARAMS)


def default_launch(pkg):
    # A package next to gap_follow: use its source launch file (latest edits).
    # Anyone else's package: use the copy colcon installed.
    rel = os.path.join('launch', 'levine_obs_launch.py')
    source = os.path.join(PACKAGES_DIR, pkg, rel)
    if os.path.isfile(source):
        return source
    return os.path.join(WS, 'install', pkg, 'share', pkg, rel)


def parse_value(s):
    if s.lower() in ('true', 'false'):
        return s.lower() == 'true'
    try:
        return int(s) if s.lstrip('-').isdigit() else float(s)
    except ValueError:
        return s


class Watcher(Node):
    def __init__(self):
        super().__init__('lap_trial')
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(Odometry, '/ego_racecar/odom', self.on_odom, 10)
        self.create_subscription(Bool, '/ego_racecar/collision', self.on_collision, 10)
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_drive, 10)
        self.cmd_steer = self.cmd_speed = 0.0
        self.reset_state()

    def reset_state(self):
        self.x = self.y = None
        self.v = 0.0
        self.yaw = 0.0
        self.collided = False
        self.collision_at = None
        self.collision_t = None

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.x, self.y = p.x, p.y
        self.v = msg.twist.twist.linear.x
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_drive(self, msg):
        self.cmd_steer = msg.drive.steering_angle
        self.cmd_speed = msg.drive.speed

    def on_collision(self, msg):
        if msg.data and not self.collided:
            self.collided = True
            self.collision_at = (self.x, self.y)
            self.collision_t = time.monotonic()

    def stop_car(self):
        m = AckermannDriveStamped()
        m.drive.speed = 0.0
        m.drive.steering_angle = 0.0
        for _ in range(5):
            self.drive_pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)

    def reset_pose(self):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.pose.pose.position.x = START[0]
        m.pose.pose.position.y = START[1]
        m.pose.pose.orientation.z = math.sin(START[2] / 2)
        m.pose.pose.orientation.w = math.cos(START[2] / 2)
        for _ in range(3):
            self.pose_pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.05)


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)


def run_once(w, node_exe, param_file, timeout, quiet_node, trace=None):
    def at_start():
        return (w.x is not None and math.hypot(w.x - START[0], w.y - START[1]) < 0.2
                and abs(w.v) < 0.01)

    for _attempt in range(3):   # first call: DDS discovery can take a moment
        w.stop_car()
        w.reset_pose()
        spin_for(w, 0.5)
        w.reset_state()
        end = time.monotonic() + 1.5
        while time.monotonic() < end and not at_start():
            rclpy.spin_once(w, timeout_sec=0.01)
        if at_start():
            break
    else:
        return {'result': 'RESET_FAILED', 'lap': None, 'pos': (w.x, w.y)}

    out = subprocess.DEVNULL if quiet_node else None
    proc = subprocess.Popen([node_exe, '--ros-args', '--params-file', param_file,
                             '--log-level', 'warn'], stdout=out, stderr=out)
    t_launch = time.monotonic()
    t0 = None
    path = 0.0
    px, py = w.x, w.y
    reverse_time = 0.0
    sim_dist = 0.0   # integral of odom speed * wall dt (for the real-time factor)
    vmax = 0.0
    result = 'TIMEOUT'
    lap = None
    last_t = time.monotonic()
    try:
        while True:
            rclpy.spin_once(w, timeout_sec=0.005)
            now = time.monotonic()
            dt = now - last_t
            last_t = now
            if t0 is None:
                if abs(w.v) > 0.05:
                    t0 = now
                elif now - t_launch > 10.0:
                    result = 'NO_START'
                    break
                px, py = w.x, w.y
                continue
            step = math.hypot(w.x - px, w.y - py)
            if step > 1.0:   # teleport: someone reset the car
                result = 'EXTERNAL_RESET'
                break
            path += step
            sim_dist += abs(w.v) * dt
            vmax = max(vmax, w.v)
            if trace is not None:
                trace.append((round(now - t0, 3), round(w.x, 3), round(w.y, 3), round(w.v, 3),
                              round(w.cmd_steer, 3), round(w.cmd_speed, 2), round(w.yaw, 3)))
            if w.v < -0.05:
                reverse_time += dt
            if w.collided:
                result = 'CRASH'
                break
            if (path > MIN_LAP_PATH and px < LINE_X <= w.x
                    and abs(w.y) < LINE_HALF_WIDTH):
                # interpolate the crossing time inside this step
                frac = (LINE_X - px) / max(w.x - px, 1e-6)
                lap = (now - dt * (1 - frac)) - t0
                result = 'LAP'
                break
            px, py = w.x, w.y
            if now - t0 > timeout:
                break
    finally:
        died = proc.poll()   # the node exited by itself during the run (crash)?
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
        w.stop_car()
    rec = {'result': result, 'lap': lap, 'path': round(path, 1), 'vmax': round(vmax, 2),
           'reverse_s': round(reverse_time, 2),
           'rtf': round(path / sim_dist, 3) if sim_dist > 1 else None}
    if died is not None:
        rec['node_died'] = died
    if result == 'CRASH':
        rec['crash_at'] = [round(c, 2) for c in w.collision_at] if w.collision_at[0] is not None else None
        rec['t_crash'] = round(w.collision_t - t0, 2)
    if result != 'LAP':
        rec['end_at'] = (round(w.x, 2), round(w.y, 2))
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('overrides', nargs='*', help='name=value')
    ap.add_argument('--runs', type=int, default=3)
    ap.add_argument('--timeout', type=float, default=150.0)
    ap.add_argument('--exe', default='gap_follow/reactive_node',
                    help='package/executable to test, e.g. gap_fill/gap_fill_node')
    ap.add_argument('--launch', default=None,
                    help='launch file whose PARAMS to use (default: <package>/launch/levine_obs_launch.py)')
    ap.add_argument('--label', default='')
    ap.add_argument('--log', default=os.path.join(SCRIPT_DIR, 'lap_trials.jsonl'))
    ap.add_argument('--show-node', action='store_true')
    ap.add_argument('--stop-on-fail', action='store_true')
    ap.add_argument('--trace', help='write each run\'s (t, x, y, v, steer, cmd_speed, yaw) samples to <this>_<run>.csv')
    args = ap.parse_args()

    pkg, exe = args.exe.split('/', 1)
    node_exe = os.path.join(WS, 'install', pkg, 'lib', pkg, exe)
    launch = args.launch or default_launch(pkg)
    params = load_launch_params(launch)
    overrides = {}
    for o in args.overrides:
        k, v = o.split('=', 1)
        overrides[k] = parse_value(v)
    params.update(overrides)

    fd, param_file = tempfile.mkstemp(suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write('/**:\n  ros__parameters:\n')   # any node name
        for k, v in params.items():
            if isinstance(v, bool):
                vs = 'true' if v else 'false'
            elif isinstance(v, str):
                vs = json.dumps(v)
            elif isinstance(v, int):
                vs = str(v) if k in ('thread_exit_plans', 'beam_skip', 'blocked_plans', 'band_iterations', 'nudge_count') else f'{float(v)}'
            else:
                vs = repr(float(v))
            f.write(f'    {k}: {vs}\n')

    rclpy.init()
    w = Watcher()
    spin_for(w, 1.0)
    label = args.label or ' '.join(args.overrides) or 'baseline'
    print(f'== {label}', flush=True)
    recs = []
    for i in range(args.runs):
        trace = [] if args.trace else None
        rec = run_once(w, node_exe, param_file, args.timeout, not args.show_node, trace)
        if trace:
            with open(f'{args.trace}_{i + 1}.csv', 'w') as f:
                f.write('t,x,y,v,steer,cmd_speed,yaw\n' + '\n'.join(','.join(map(str, r)) for r in trace) + '\n')
        recs.append(rec)
        lap = f"{rec['lap']:.2f}s" if rec.get('lap') else '-'
        print(f"  run {i + 1}: {rec['result']:<8} lap={lap:<8} " +
              ' '.join(f'{k}={v}' for k, v in rec.items() if k not in ('result', 'lap')), flush=True)
        with open(args.log, 'a') as f:
            f.write(json.dumps({'label': label, 'overrides': overrides, 'run': i + 1, **rec}) + '\n')
        if args.stop_on_fail and rec['result'] != 'LAP':
            break
    laps = [r['lap'] for r in recs if r['result'] == 'LAP']
    ok = len(laps) == len(recs) == args.runs
    if laps:
        mean = sum(laps) / len(laps)
        print(f'  SUMMARY: {len(laps)}/{args.runs} clean, mean {mean:.2f}s, '
              f'min {min(laps):.2f}, max {max(laps):.2f}, spread {max(laps) - min(laps):.2f}'
              f"{'' if ok else '  (FAILURES)'}", flush=True)
    else:
        print(f'  SUMMARY: 0/{args.runs} clean', flush=True)
    os.unlink(param_file)
    w.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
