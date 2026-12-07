#!/usr/bin/env python3
"""Live server mapper: follows the relay's sensor stream and keeps a lasting RTAB-Map map per source.

  /stream/<source>/<session>/events-NNNN.jsonl   written by the relay (relay.py StreamStore), read-only here
  /work/maps/live-<source>.db                    one RTAB-Map database per source; every session is a
                                                 session in it, so the map builds up drive after drive
  /work/out/live/<source>/map.png, map.json      the current occupancy grid, refreshed every few seconds
  /work/live/state.json                          which sessions are done, how far the current one got

One session at a time, oldest first. Data is played on its own clock (/clock from the sensor stamps):
a backlog goes through at up to CATCHUP_RATE x, the newest data as it arrives. A session ends when a
newer one exists for its source, or when nothing new has come for END_IDLE_S. ICP odometry and
RTAB-Map are started per session and stopped (SIGINT: RTAB-Map saves the database) at its end.

Restarts itself when any file in mapper/live or the config changes, so it can be updated by copying
files into /work/mapper (run.sh starts it again).
"""
import json, math, os, signal, subprocess, sys, time
from pathlib import Path

sys.path.insert(0, '/work/mapper/tools')
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from std_srvs.srv import Empty
from run_to_bag import scan_msg, imu_msg, stamp

STREAM = Path(os.environ.get('STREAM_DIR', '/stream'))
WORK = Path('/work')
CFG = WORK / 'mapper/config/lidar2d.yaml'
# A test run (job container) uses its own tag so it can't touch the live mapper's state, maps or output
TAG = os.environ.get('LIVE_TAG', '')
STATE = WORK / f'live{TAG}/state.json'
OUT = WORK / f'out/live{TAG}'
EXIT_WHEN_IDLE = os.environ.get('LIVE_EXIT_IDLE') == '1'
LIB = '/opt/ros/jazzy/lib'
CATCHUP_RATE = 3.0      # backlog: up to this much faster than it was recorded
LIVE_LAG_S = 5.0        # within this of the newest data: play at its own pace
END_IDLE_S = 60.0       # nothing new for this long (and the relay's GAP_S is 30 s): session over
MAP_EVERY_S = 5.0
WATCH = [WORK / 'mapper/live', CFG, WORK / 'mapper/tools/run_to_bag.py']


def log(*a):
    print(time.strftime('%H:%M:%S'), *a, flush=True)


def code_stamp():
    t = 0.0
    for p in WATCH:
        for f in ([p] if p.is_file() else p.glob('*')):
            t = max(t, f.stat().st_mtime)
    return t


def load_state():
    try:
        return json.loads(STATE.read_text())
    except (OSError, ValueError):
        return {}


def save_state(st):
    STATE.parent.mkdir(parents=True, exist_ok=True)
    tmp = STATE.with_suffix('.tmp')
    tmp.write_text(json.dumps(st, indent=1))
    tmp.replace(STATE)


def sessions(source: Path):
    return sorted(d for d in source.iterdir() if d.is_dir())


def next_work(st):
    if not STREAM.is_dir():
        return None
    for src in sorted(d for d in STREAM.iterdir() if d.is_dir()):
        for sess in sessions(src):
            if not st.get(src.name, {}).get(sess.name, {}).get('done'):
                return src, sess
    return None


class Nodes:
    """icp_odometry + rtabmap + the lidar's static transform for one session."""

    def __init__(self, source: str, session: str):
        self.db = WORK / f'maps/live{TAG}-{source}.db'
        self.db.parent.mkdir(parents=True, exist_ok=True)
        logs = WORK / f'live{TAG}/logs'
        logs.mkdir(parents=True, exist_ok=True)
        base = logs / f'{source}-{session}'
        self.procs = []
        def run(name, args):
            f = open(f'{base}-{name}.log', 'ab')
            self.procs.append((name, subprocess.Popen(args, stdout=f, stderr=subprocess.STDOUT)))
        run('tf', [f'{LIB}/tf2_ros/static_transform_publisher', '--x', '0', '--y', '0', '--z', '0.11',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser', '--ros-args', '-p', 'use_sim_time:=true'])
        run('odom', [f'{LIB}/rtabmap_odom/icp_odometry', '--ros-args', '--params-file', str(CFG),
                     '-r', 'scan:=/scan', '-r', 'odom:=/odom'])
        run('rtabmap', [f'{LIB}/rtabmap_slam/rtabmap', '--ros-args', '--params-file', str(CFG),
                        '-p', f'database_path:={self.db}', '-r', 'scan:=/scan', '-r', 'odom:=/odom'])

    def alive(self, name):
        return any(n == name and p.poll() is None for n, p in self.procs)

    def stop(self):
        for _, p in self.procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        deadline = time.time() + 40
        for _, p in self.procs:
            try:
                p.wait(max(0.1, deadline - time.time()))
            except subprocess.TimeoutExpired:
                p.kill()


class Feeder(Node):
    def __init__(self):
        super().__init__('stream_feeder')
        self.clock = self.create_publisher(Clock, '/clock', 10)
        self.scan = self.create_publisher(LaserScan, '/scan', 50)
        self.imu = self.create_publisher(Imu, '/imu', 200)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(NavPath, '/mapPath', self.on_path, 10)
        self.reset_odom = self.create_client(Empty, '/reset_odom')
        self.grid = None
        self.path = None
        self.source = None
        self.last_map_write = 0.0

    def on_map(self, m):
        self.grid = m

    def on_path(self, m):
        self.path = m

    def write_map(self, force=False):
        if self.grid is None or self.source is None or (not force and time.time() - self.last_map_write < MAP_EVERY_S):
            return
        self.last_map_write = time.time()
        g = self.grid
        w, h = g.info.width, g.info.height
        if not w or not h:
            return
        import numpy as np
        from PIL import Image
        d = np.array(g.data, dtype=np.int16).reshape(h, w)
        img = np.full((h, w, 3), 205, np.uint8)            # unknown: grey
        img[d == 0] = 255                                   # free: white
        occ = d > 50
        img[occ] = 0                                        # occupied: black
        img[(d > 0) & (d <= 50)] = 230
        res, ox, oy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y
        pose = None
        if self.path and self.path.poses:
            for ps in self.path.poses:                      # path in red
                px = int((ps.pose.position.x - ox) / res); py = int((ps.pose.position.y - oy) / res)
                if 0 <= px < w and 0 <= py < h:
                    img[py, px] = (220, 40, 40)
            p = self.path.poses[-1].pose
            pose = {'x': p.position.x, 'y': p.position.y, 'theta': 2 * math.atan2(p.orientation.z, p.orientation.w)}
        out = OUT / self.source
        out.mkdir(parents=True, exist_ok=True)
        Image.fromarray(img[::-1]).save(out / 'map.tmp.png')   # row 0 = bottom in the grid
        (out / 'map.tmp.png').replace(out / 'map.png')
        meta = {'updated': time.time(), 'resolution': res, 'width': w, 'height': h,
                'origin': {'x': ox, 'y': oy}, 'pose': pose,
                'pathNodes': len(self.path.poses) if self.path else 0}
        (out / 'map.json').write_text(json.dumps(meta))


class TipGuard:
    """Keeps a fallen-over truck out of the map. From the IMU's gravity direction: more than
    TILT_DEG off upright for TIP_S counts as tipped (bumps and ramps are shorter or shallower);
    while tipped no scans go to mapping (the lidar sees floor and ceiling); upright again for
    RIGHTED_S and odometry restarts from zero, so RTAB-Map starts a new piece of the same map
    instead of bending the old one to fit wherever the truck was put back."""
    TILT_DEG, TIP_S, RIGHTED_S = 40.0, 0.3, 1.5

    def __init__(self):
        self.tipped = False
        self.since = None
        self.tips = 0
        self.cos = math.cos(math.radians(self.TILT_DEG))

    def imu(self, t, data):
        """Returns 'tipped', 'righted' or None."""
        a = data.get('accel') or {}
        try:
            ax, ay, az = float(a['x']), float(a['y']), float(a['z'])
        except (KeyError, TypeError, ValueError):
            return None
        n = math.sqrt(ax * ax + ay * ay + az * az)
        if n < 3:                       # free fall / being thrown about: no gravity reading
            return None
        off = az / n < self.cos
        if off != self.tipped:          # looks like the other state: for long enough?
            self.since = t if self.since is None else self.since
            if t - self.since >= (self.TIP_S if off else self.RIGHTED_S):
                self.tipped, self.since = off, None
                if off:
                    self.tips += 1
                return 'tipped' if off else 'righted'
        else:
            self.since = None
        return None


MIN_SCANS = 30          # a finished session with fewer lidar turns isn't worth a map session
                        # (a cockpit tab in the background ticks now and then)


def count_scans(sess: Path, limit: int) -> int:
    n = 0
    for f in sorted(sess.glob('events-*.jsonl')):
        with open(f, 'rb') as fh:
            for line in fh:
                if b'"type":"lidar"' in line[:80]:
                    n += 1
                    if n >= limit:
                        return n
    return n


def play_session(node: Feeder, st, src: Path, sess: Path, started_code: float):
    """Returns 'done', 'restart' (code changed) or 'stopped'."""
    s = st.setdefault(src.name, {}).setdefault(sess.name, {})
    newer = [d for d in sessions(src) if d.name > sess.name]
    if newer and not s.get('file') and count_scans(sess, MIN_SCANS) < MIN_SCANS:
        s.update(done=True, skipped='too few lidar turns')
        save_state(st)
        log(f'session {src.name}/{sess.name}: skipped (under {MIN_SCANS} lidar turns)')
        return 'done'
    file_name, offset = s.get('file'), s.get('offset', 0)
    log(f'session {src.name}/{sess.name} from {file_name or "start"} @ {offset}')
    nodes = Nodes(src.name, sess.name)
    node.source = src.name
    time.sleep(4)                       # let the nodes come up
    data_t0 = wall_t0 = None            # pacing anchor
    clock_t = -1e18                     # /clock only moves forward (messages arrive slightly out of
                                        # stamp order: a lidar turn is stamped mid-turn); a jump back
                                        # would make every node clear its transforms
    last_new = time.time()
    last_save = time.time()
    counts = {'scan': 0, 'imu': 0, 'held': 0}
    tip = TipGuard()
    result = 'done'
    try:
        while True:
            files = sorted(sess.glob('events-*.jsonl'))
            if file_name is None and files:
                file_name, offset = files[0].name, 0
            cur = sess / file_name if file_name else None
            progressed = False
            if cur and cur.exists():
                with open(cur, 'rb') as fh:
                    fh.seek(offset)
                    while True:
                        line = fh.readline()
                        if not line or not line.endswith(b'\n'):
                            break                   # end, or a line still being written
                        offset = fh.tell()
                        progressed = True
                        try:
                            e = json.loads(line)
                        except ValueError:
                            continue
                        m = e.get('m')
                        if not isinstance(m, dict):
                            continue
                        r = None
                        if m.get('type') == 'lidar':
                            r = scan_msg(m); kind = 'scan'
                        elif m.get('type') == 'imu':
                            r = imu_msg(m.get('data') or {}); kind = 'imu'
                        if not r:
                            continue
                        t, msg = r
                        if kind == 'imu':
                            ev = tip.imu(t, m.get('data') or {})
                            if ev == 'tipped':
                                log(f'  tipped over at {t:.1f} s: holding scans back')
                            elif ev == 'righted':
                                ok = node.reset_odom.service_is_ready()
                                if ok:
                                    node.reset_odom.call_async(Empty.Request())
                                log(f'  upright again at {t:.1f} s: ' + ('odometry restarted' if ok else '!! reset_odom not available'))
                        # Pace on the data's clock: catch-up at CATCHUP_RATE, live at its own pace
                        if data_t0 is None or t < data_t0:
                            data_t0, wall_t0 = t, time.time()
                        behind = time.time() - e['t'] / 1000      # how old this message is
                        rate = 1.0 if behind < LIVE_LAG_S else CATCHUP_RATE
                        due = wall_t0 + (t - data_t0) / rate
                        if due - time.time() > 0.5:               # re-anchor after a jump or rate change
                            data_t0, wall_t0, due = t, time.time(), time.time()
                        while time.time() < due:
                            rclpy.spin_once(node, timeout_sec=min(0.02, max(0, due - time.time())))
                        if t > clock_t:
                            clock_t = t
                            node.clock.publish(Clock(clock=stamp(t)))
                        if kind == 'scan' and tip.tipped:
                            counts['held'] += 1
                            continue
                        (node.scan if kind == 'scan' else node.imu).publish(msg)
                        counts[kind] += 1
                        if counts['scan'] % 50 == 0 and kind == 'scan':
                            rclpy.spin_once(node, timeout_sec=0)
                            node.write_map()
            if progressed:
                last_new = time.time()
            else:
                nxt = [f for f in files if file_name and f.name > file_name]
                if nxt:
                    file_name, offset = nxt[0].name, 0
                    continue
                newer = [d for d in sessions(src) if d.name > sess.name]
                if newer or time.time() - last_new > END_IDLE_S:
                    break
                rclpy.spin_once(node, timeout_sec=0.2)
                node.write_map()
            if time.time() - last_save > 10:
                s.update(file=file_name, offset=offset, scans=s.get('scans', 0))
                save_state(st)
                last_save = time.time()
                if code_stamp() != started_code:
                    result = 'restart'
                    break
                if not nodes.alive('rtabmap'):
                    log('!! rtabmap exited; see its log')
                    result = 'stopped'
                    break
    finally:
        # Let RTAB-Map take in the last scans, then save
        t_end = time.time() + 2
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.write_map(force=True)
        nodes.stop()
        s.update(file=file_name, offset=offset, scans=s.get('scans', 0) + counts['scan'])
        if result == 'done':
            s['done'] = True
        save_state(st)
        log(f'session {src.name}/{sess.name}: {result}, {counts["scan"]} scans, {counts["imu"]} imu'
            + (f', tipped over {tip.tips}x ({counts["held"]} scans held back)' if tip.tips else ''))
    return result


def run_requests():
    """One-off scripts in work/live/requests/*.sh, run once in this container (it is the one that sees
    the stream, read-only) - e.g. copying a session out for offline tests. Like the job runner:
    output in <script>.log, exit code in <script>.done."""
    req = WORK / f'live{TAG}/requests'
    if not req.is_dir():
        return
    for f in sorted(req.glob('*.sh')):
        done = f.with_name(f.name + '.done')
        if done.exists():
            continue
        log(f'request {f.name}')
        with open(f.with_name(f.name + '.log'), 'wb') as out:
            try:
                rc = subprocess.run(['bash', str(f)], stdout=out, stderr=subprocess.STDOUT, timeout=3600, cwd='/work').returncode
            except subprocess.TimeoutExpired:
                rc = 124
        done.write_text(f'{rc}\n')


def main():
    started_code = code_stamp()
    os.environ.setdefault('ROS_DOMAIN_ID', '0')
    rclpy.init()
    node = Feeder()
    log(f'live mapper up; stream {STREAM}')
    try:
        while True:
            if code_stamp() != started_code:
                log('code changed: restarting')
                return 0
            run_requests()
            st = load_state()
            w = next_work(st)
            if w is None:
                if EXIT_WHEN_IDLE:
                    log('nothing left to map: exiting')
                    return 0
                rclpy.spin_once(node, timeout_sec=5)
                continue
            if play_session(node, st, *w, started_code) == 'restart':
                log('code changed: restarting')
                return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
