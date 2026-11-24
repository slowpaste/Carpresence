"""Evidence-only audit of a phone recording; poses are estimates, not physical truth."""
import argparse, collections, gzip, hashlib, json, math, statistics, zipfile
from pathlib import Path


def audit(path):
    payload = path.read_bytes()
    with zipfile.ZipFile(path) as z:
        event_path = next(n for n in z.namelist() if n.endswith('/events.jsonl.gz'))
        raw = gzip.decompress(z.read(event_path))
    events = [json.loads(line) for line in raw.splitlines()]
    origin = events[0]['t']
    states = [(e['t'], e['m']['data']) for e in events if e.get('m', {}).get('type') == 'brain_state']
    telemetry = [(e['t'], e['m']['data']) for e in events if e.get('m', {}).get('type') == 'ble_telemetry']
    frames = [e for e in events if e.get('k') == 'frame']
    state_seconds = collections.Counter()
    for (t, s), (next_t, _) in zip(states, states[1:]):
        state_seconds[s['maneuverState']] += min(.5, (next_t-t)/1000)
    transitions, previous = [], None
    for t, s in states:
        key = (s['autonomyActive'], s['maneuverState'], s.get('navigationResult'), s['collisionCount'])
        if key != previous:
            transitions.append({'s': round((t-origin)/1000, 3), 'active': key[0], 'state': key[1],
                                'result': key[2], 'collisions': key[3]})
            previous = key
    windows = []
    for start, end in [(92, 95), (96, 98), (117.1, 118.6), (118.6, 120.5), (131.5, 134)]:
        selection = [(t, s) for t, s in states if start <= (t-origin)/1000 <= end]
        a, b = selection[0][1], selection[-1][1]
        pulses = [s['escPwmUs'] for t, s in telemetry if start <= (t-origin)/1000 <= end]
        windows.append({'startS': start, 'endS': end, 'states': dict(collections.Counter(s['maneuverState'] for t, s in selection)),
                        'estimatedTravelCm': round(math.hypot(b['pose']['x']-a['pose']['x'], b['pose']['y']-a['pose']['y'])*100, 2),
                        'estimatedSpeedMedian': statistics.median(s['pose']['v'] for t, s in selection),
                        'pitchPeakDeg': round(max(abs(s['attitude']['pitch']) for t, s in selection)*180/math.pi, 2),
                        'escMedianUs': statistics.median(pulses), 'escMinUs': min(pulses), 'escMaxUs': max(pulses),
                        'autonomyStates': dict(collections.Counter(s['autonomyActive'] for t, s in selection)),
                        'cameraFrames': [min(frames, key=lambda f: abs(f['t']-origin-sec*1000))['f'] for sec in (start, end)]})
    return {'recording': path.name, 'gitBlob': hashlib.sha1(b'blob '+str(len(payload)).encode()+b'\0'+payload).hexdigest(),
            'eventsSha256': hashlib.sha256(raw).hexdigest(), 'durationS': (events[-1]['t']-origin)/1000,
            'stateSeconds': {k: round(v, 2) for k, v in state_seconds.items()}, 'windows': windows, 'transitions': transitions,
            'limits': 'No physical pose truth or causal motor model. Stops do not prove floor misclassification. '
                      'This recording predates navigationDiagnostics, so exact replan causes are unavailable.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('zip', type=Path)
    parser.add_argument('--output', type=Path, default=Path('runs/threshold-recording-audit.json'))
    args = parser.parse_args()
    report = audit(args.zip)
    args.output.write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in report.items() if k != 'transitions'}, indent=2))
