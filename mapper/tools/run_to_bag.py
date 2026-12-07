#!/usr/bin/env python3
"""Converts a truck recording (runs/<run>.zip, RunRecorder.kt format 1) - or a session folder of the
relay's sensor stream (stream/<source>/<session>/events-*.jsonl, same line format, no frames) - into
a ROS 2 bag (mcap).

Topics (all stamped on the phone's sensor clock, s):
  /scan                    sensor_msgs/LaserScan   one D500 turn, frame 'laser', 0.5 deg bins
  /imu                     sensor_msgs/Imu         vehicle frame 'base_link' (x forward, y left, z up)
  /camera/image/compressed sensor_msgs/CompressedImage  JPEG frames, frame 'camera' (--frames)

Lidar angles follow brain-link.js lidarToScan: rel = -(a/100) deg + D500_ZERO_YAW (-90 deg), positive
to the left. Returns under 100 mm are the truck itself and dropped.

  python3 run_to_bag.py runs/run-X.zip bags/run-X [--frames]
"""
import argparse, gzip, json, math, shutil, sys, zipfile
from pathlib import Path

import rosbag2_py
from rclpy.serialization import serialize_message
from builtin_interfaces.msg import Time
from sensor_msgs.msg import LaserScan, Imu, CompressedImage

D500_ZERO_YAW = -math.pi / 2
D500_MIN_M = 0.10
D500_MAX_M = 12.0
BINS = 720


def stamp(t):
    s = math.floor(t)
    return Time(sec=int(s), nanosec=int((t - s) * 1e9))


def topic(writer, tid, name, typ):
    try:
        meta = rosbag2_py.TopicMetadata(id=tid, name=name, type=typ, serialization_format='cdr')
    except TypeError:  # older rosbag2_py without the id field
        meta = rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr')
    writer.create_topic(meta)


def scan_msg(m):
    a, d = m.get('a') or [], m.get('d') or []
    inten = m.get('i') or []
    n = min(len(a), len(d))
    if n == 0 or not math.isfinite(m.get('t') or float('nan')):
        return None
    dur = m['dur'] if (m.get('dur') or 0) > 0 else (60 / m['rpm'] if (m.get('rpm') or 0) > 0 else 0.1)
    inc = 2 * math.pi / BINS
    ranges = [math.inf] * BINS
    ints = [0.0] * BINS
    for k in range(n):
        dist = d[k] / 1000
        if not (dist >= D500_MIN_M):
            continue
        rel = -(a[k] / 100) * math.pi / 180 + D500_ZERO_YAW
        rel = math.atan2(math.sin(rel), math.cos(rel))
        b = int(round((rel + math.pi) / inc)) % BINS
        if dist < ranges[b]:
            ranges[b] = dist
            ints[b] = float(inten[k]) if k < len(inten) else 0.0
    msg = LaserScan()
    t_mid = m['t'] - dur / 2  # the turn's middle: the points span the last `dur` seconds before t
    msg.header.stamp = stamp(t_mid)
    msg.header.frame_id = 'laser'
    msg.angle_min = -math.pi
    msg.angle_max = math.pi - inc
    msg.angle_increment = inc
    msg.time_increment = 0.0
    msg.scan_time = float(dur)
    msg.range_min = D500_MIN_M
    msg.range_max = D500_MAX_M
    msg.ranges = ranges
    msg.intensities = ints
    return t_mid, msg


def imu_msg(d):
    t = d.get('t')
    g, acc = d.get('gyro'), d.get('accel')
    if not (isinstance(t, (int, float)) and g and acc):
        return None
    msg = Imu()
    msg.header.stamp = stamp(float(t))
    msg.header.frame_id = 'base_link'
    msg.orientation_covariance[0] = -1.0  # no orientation estimate
    try:  # JSON gives ints for round values; ROS wants floats
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (float(g[k]) for k in 'xyz')
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = (float(acc[k]) for k in 'xyz')
    except (KeyError, TypeError, ValueError):
        return None
    msg.angular_velocity_covariance[0] = msg.angular_velocity_covariance[4] = msg.angular_velocity_covariance[8] = 1e-4
    msg.linear_acceleration_covariance[0] = msg.linear_acceleration_covariance[4] = msg.linear_acceleration_covariance[8] = 1e-2
    return float(t), msg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('zip')
    ap.add_argument('out')
    ap.add_argument('--frames', action='store_true', help='include camera JPEGs')
    a = ap.parse_args()
    out = Path(a.out)
    if out.exists():
        shutil.rmtree(out)
    src = Path(a.zip)
    if src.is_dir():  # a stream session: events-0001.jsonl, events-0002.jsonl ... (maybe gzipped)
        z, root = None, ''
        files = sorted(src.glob('events-*.jsonl*'))
        def lines():
            for f in files:
                with (gzip.open(f) if f.suffix == '.gz' else open(f, 'rb')) as fh:
                    yield from fh
    else:
        z = zipfile.ZipFile(src)
        ev = next(n for n in z.namelist() if n.endswith('events.jsonl.gz'))
        root = ev.rsplit('/', 1)[0] + '/' if '/' in ev else ''
        def lines():
            yield from gzip.open(z.open(ev))

    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(out), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topic(w, 0, '/scan', 'sensor_msgs/msg/LaserScan')
    topic(w, 1, '/imu', 'sensor_msgs/msg/Imu')
    if a.frames:
        topic(w, 2, '/camera/image/compressed', 'sensor_msgs/msg/CompressedImage')

    # Some recordings stamp camera frames on another clock than the lidar/IMU (seen: ~16300 s off).
    # Map every stream onto the lidar's clock through the recorder's wall time (e['t'], ms): the
    # median offset per stream; streams within 1 s of the lidar's offset are left as they are.
    offs = {'lidar': [], 'frame': []}
    for line in lines():
        try:
            e = json.loads(line)
        except ValueError:  # a stream file's last line may still be being written
            continue
        m = e.get('m')
        if isinstance(m, dict) and m.get('type') == 'lidar' and isinstance(m.get('t'), (int, float)):
            offs['lidar'].append(m['t'] - e['t'] / 1000)
        elif e.get('k') == 'frame' and isinstance(e.get('ts'), (int, float)):
            offs['frame'].append(e['ts'] - e['t'] / 1000)
    med = {k: sorted(v)[len(v) // 2] for k, v in offs.items() if v}
    frame_shift = 0.0
    if 'lidar' in med and 'frame' in med and abs(med['frame'] - med['lidar']) > 1.0:
        frame_shift = med['lidar'] - med['frame']
        print(f'camera frames on another clock: shifting them by {frame_shift:+.3f} s', file=sys.stderr)

    counts = {'scan': 0, 'imu': 0, 'frame': 0, 'skipped': 0, 'frameShiftS': round(frame_shift, 3)}
    t0 = t1 = None
    last = {'/scan': -1e18, '/imu': -1e18, '/camera/image/compressed': -1e18}

    def put(name, t, msg):
        nonlocal t0, t1
        ns = int(t * 1e9)
        if ns <= last[name]:  # bag time must not run backwards per topic
            counts['skipped'] += 1
            return False
        last[name] = ns
        w.write(name, serialize_message(msg), ns)
        t0 = t if t0 is None else min(t0, t)
        t1 = t if t1 is None else max(t1, t)
        return True

    for line in lines():
        try:
            e = json.loads(line)
        except ValueError:
            continue
        m = e.get('m')
        if isinstance(m, dict):
            typ = m.get('type')
            if typ == 'lidar':
                r = scan_msg(m)
                if r and put('/scan', *r):
                    counts['scan'] += 1
            elif typ == 'imu':
                r = imu_msg(m.get('data') or {})
                if r and put('/imu', *r):
                    counts['imu'] += 1
        elif a.frames and z is not None and e.get('k') == 'frame' and isinstance(e.get('ts'), (int, float)):
            try:
                jpg = z.read(root + e['f'])
            except KeyError:
                continue
            ts = e['ts'] + frame_shift
            msg = CompressedImage()
            msg.header.stamp = stamp(ts)
            msg.header.frame_id = 'camera'
            msg.format = 'jpeg'
            msg.data = jpg
            if put('/camera/image/compressed', ts, msg):
                counts['frame'] += 1
    del w
    print(json.dumps({'bag': str(out), 'seconds': round((t1 or 0) - (t0 or 0), 1), **counts}))


if __name__ == '__main__':
    sys.exit(main())
