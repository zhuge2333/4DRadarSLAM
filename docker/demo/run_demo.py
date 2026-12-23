#!/usr/bin/env python3
"""Plays the authors' car park bag into 4DRadarSLAM, headless, and compares the errors with the paper."""
import json
import os
import shutil
import statistics
import subprocess
import sys
import tempfile
import time

import rosbag
import rospy
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from nodelet.srv import NodeletList
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

import evaluate

DATA = os.environ.get('DATA', '/data')
BAG = os.environ.get('BAG', os.path.join(DATA, 'cp_2022-02-26.bag'))
GT = os.environ.get('GT', os.path.join(DATA, 'gt_odom.txt'))
OUT = os.environ.get('OUT') or tempfile.mkdtemp(prefix='radarslam_')
RATE = os.environ.get('RATE', '1')      # upstream plays at 3x; with 3 CPUs that loses about 5 % of the frames
RUNS = int(os.environ.get('RUNS', '1'))
CONFIGS = os.environ.get('CONFIGS', 'FAST_APDGICP FAST_APDGICP+LC FAST_GICP FAST_GICP+LC').split()
LAUNCH_ARGS = os.environ.get('LAUNCH_ARGS', '').split()  # more launch arguments, e.g. dist_var:=0.86
EXPORT = '/home/zhuge/stamped_pose_graph_estimate.txt'   # path fixed in radar_graph_slam_nodelet.cpp
RADAR = '/radar_enhanced_pcl'
SKIP = 0.5                                               # rosbag play -s, as upstream

# cp sequence: t_rel [%], r_rel [deg/m], ATE [m]
PAPER = {'FAST_APDGICP': (3.56, 0.0369, 2.61), 'FAST_APDGICP+LC': (3.02, 0.0448, 2.35),
         'FAST_GICP': (4.13, 0.0552, 3.96), 'FAST_GICP+LC': (2.79, 0.0511, 2.54)}
LIMIT = {'FAST_APDGICP': (4.45, 0.0554, 3.92), 'FAST_APDGICP+LC': (3.78, 0.0672, 3.53)}


def count_frames():
    with rosbag.Bag(BAG) as bag:
        start = bag.get_start_time() + SKIP
        return sum(1 for _, _, stamp in bag.read_messages([RADAR]) if stamp.to_sec() >= start)


def wait_for(condition, timeout):
    end = time.time() + timeout
    while time.time() < end:
        if condition():
            return True
        time.sleep(0.5)
    return False


def nodelets_loaded():
    try:
        return len(rospy.ServiceProxy('/radarslam_nodelet_manager/list', NodeletList)().nodelets) == 3
    except rospy.ServiceException:
        return False


def run_once(config, index, frames):
    method, loop = config.replace('+LC', ''), config.endswith('+LC')
    name = os.path.join(OUT, '%s_%d' % (config.replace('+', '_'), index))
    if os.path.exists(EXPORT):
        os.remove(EXPORT)
    poses = []

    def on_odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        poses.append((msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    sub = rospy.Subscriber('/odom', Odometry, on_odom, queue_size=2000)
    counts = {'/filtered_points': 0, '/eagle_data/twist': 0}

    def counter(topic):
        def count(_):
            counts[topic] += 1
        return count

    extra = [rospy.Subscriber(t, kind, counter(t), queue_size=2000)
             for t, kind in (('/filtered_points', PointCloud2), ('/eagle_data/twist', TwistWithCovarianceStamped))]
    command = rospy.Publisher('/command', String, queue_size=5)
    with open(name + '.log', 'w') as log:
        slam = subprocess.Popen(['roslaunch', '--wait', os.environ['HEADLESS_LAUNCH'],
                                 'registration_method:=' + method,
                                 'enable_loop_closure:=' + str(loop).lower()] + LAUNCH_ARGS,
                                stdout=log, stderr=log)
        try:
            ready = wait_for(lambda: nodelets_loaded() and command.get_num_connections() > 0
                             and sub.get_num_connections() > 0, 60)
            if not ready:
                raise RuntimeError('nodelets did not start, see %s.log' % name)
            began = time.time()
            subprocess.run(['rosbag', 'play', '-q', '-s', str(SKIP), '--clock', '--rate=' + RATE, BAG,
                            '--topics', RADAR, '/barometer/filtered', '/vectornav/imu'],
                           stdout=log, stderr=log, check=True)
            played = time.time() - began
            last = -1
            while len(poses) != last:          # let the queues run empty
                last = len(poses)
                time.sleep(8)
            command.publish('output_aftmapped')
            if not wait_for(lambda: os.path.exists(EXPORT), 20):
                raise RuntimeError('no exported trajectory, see %s.log' % name)
            command.publish('time')
            time.sleep(3)
        finally:
            slam.terminate()
            slam.wait()
            for item in [sub] + extra:
                item.unregister()
            command.unregister()
    shutil.move(EXPORT, name + '_keyframes.txt')
    with open(name + '_odom.txt', 'w') as dense:
        dense.writelines(' '.join('%.9f' % v for v in p) + '\n' for p in poses)
    with open(name + '.log') as log:
        text = log.read()
    result = dict(config=config, run=index, frames=frames, odometry=len(poses), filtered=counts['/filtered_points'],
                  ego_velocity=counts['/eagle_data/twist'], play_s=round(played, 1),
                  loops=text.count('Add this ScanContext loop'),
                  se3=evaluate.rpg_errors(name + '_keyframes.txt', GT),
                  sim3=evaluate.rpg_errors(name + '_keyframes.txt', GT, 'sim3'),
                  keyframes_own=evaluate.own_errors(name + '_keyframes.txt', GT),
                  dense_own=evaluate.own_errors(name + '_odom.txt', GT))
    with open(name + '.json', 'w') as out:
        json.dump(result, out, indent=1)
    err = result['se3']
    print('[demo] %-16s run %d: %d/%d frames, %d loops, t_rel %.2f %%, r_rel %.4f deg/m, ATE %.2f m'
          % (config, index, len(poses), frames, result['loops'], err['t_rel'], err['r_rel'], err['ate']), flush=True)
    return result


def main():
    for path in (BAG, GT):
        if not os.path.exists(path):
            print('[demo] missing %s: run docker/fetch_data.sh and mount the folder at /data' % path)
            return 2
    os.makedirs(OUT, exist_ok=True)
    frames = count_frames()
    print('[demo] %d radar frames, playback rate %s, results in %s' % (frames, RATE, OUT), flush=True)
    core = subprocess.Popen(['roscore'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(4)
        rospy.set_param('/use_sim_time', True)
        rospy.init_node('radarslam_demo', disable_signals=True)
        results = [run_once(c, i, frames) for i in range(1, RUNS + 1) for c in CONFIGS]
    finally:
        core.terminate()
        core.wait()

    med = {}
    print('\n[demo] median of %d run(s): t_rel %% / r_rel deg/m / ATE m (paper)' % RUNS)
    for config in CONFIGS:
        runs = [r['se3'] for r in results if r['config'] == config]
        med[config] = [statistics.median(r[k] for r in runs) for k in ('t_rel', 'r_rel', 'ate')]
        paper = ' / '.join(str(v) for v in PAPER[config]) if config in PAPER else 'not in the paper table'
        print('[demo]   %-16s %.2f / %.4f / %.2f   (%s)' % (config, *med[config], paper))
    checks = {'A no frame lost': all(abs(r['odometry'] - r['frames']) <= 2 for r in results)}
    for key, config in (('B APDGICP', 'FAST_APDGICP'), ('C APDGICP + loop closure', 'FAST_APDGICP+LC')):
        checks[key] = config in med and all(v <= lim for v, lim in zip(med[config], LIMIT[config]))
    if {'FAST_APDGICP', 'FAST_APDGICP+LC', 'FAST_GICP'} <= set(med):
        apd, apd_lc, gicp = med['FAST_APDGICP'], med['FAST_APDGICP+LC'], med['FAST_GICP']
        checks['D relative claims'] = apd[0] < gicp[0] and apd[2] < gicp[2] and apd_lc[2] < apd[2]
    else:
        checks['D relative claims'] = False
    for key, value in checks.items():
        print('[demo] check %s: %s' % (key, 'ok' if value else 'FAIL'))
    print('[demo] RESULT: %s' % ('PASS' if all(checks.values()) else 'FAIL'))
    return 0 if all(checks.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
