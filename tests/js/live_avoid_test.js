// gjs -m tests/js/live_avoid_test.js  (run from the repo root)
import { avoid, pathBlocked, speedForRoom, surprises, toBody, LIVE } from '../../public/js/live-avoid.js';
import { freeDistance, BODY_HALF_LENGTH } from '../../public/js/proximity.js';
import { curvatureForSteering, DEFAULT_VEHICLE } from '../../public/js/navigation.js';
import { SPEC } from '../../public/js/vehicle-spec.js';

let fails = 0;
const check = (name, cond, extra = '') => { print(`${cond ? 'PASS' : 'FAIL'}  ${name} ${extra}`); if (!cond) fails++; };
const curvature = (s) => curvatureForSteering(s, DEFAULT_VEHICLE);
const base = { steer: 0, dir: 1, curvature, tau: 0.22 };

const straight = freeDistance([[0.3, 0]], 0, 1, 0.6, 0.02);
check('straight free distance to the bumper', Math.abs(straight - (0.3 - BODY_HALF_LENGTH - 0.02)) < 0.015, straight.toFixed(3));
// Rear-axle pivot: turning left swings the nose right of where a centre pivot would put it
const k = 1 / 0.16, th = k * 0.15, h = SPEC.wheelbaseM / 2;
const cx = -h + Math.sin(th) / k + h * Math.cos(th), cy = (1 - Math.cos(th)) / k + h * Math.sin(th);
check('a point under the body after a left arc blocks it', freeDistance([[cx, cy]], k, 1, 0.4) < 0.15);
check('mirrored turn is symmetric', freeDistance([[0.2, 0.06]], k, 1, 0.4) === freeDistance([[0.2, -0.06]], -k, 1, 0.4));

check('no points: no change, no limit', (() => { const r = avoid({ ...base, body: [], bodySurprise: [] }); return r.steer === 0 && r.vMax === Infinity; })());
const post = [[0.25, 0.02], [0.25, 0.035]];
const left = avoid({ ...base, body: post, bodySurprise: post });
check('post ahead, a little left: swerves', left.swerved && left.free > 0.2, `${left.steer.toFixed(2)} free ${left.free.toFixed(2)}`);
check('...to the right (+steer)', left.steer > 0);
const wall = avoid({ ...base, body: post, bodySurprise: [] });
check('the same points already in the plan: no swerve, only slower', !wall.swerved && wall.vMax < 0.6);
const ring = [];
for (let a = 0; a < 6.28; a += 0.05) ring.push([0.105 * Math.cos(a), 0.105 * Math.sin(a)]);
const boxed = avoid({ ...base, body: ring, bodySurprise: ring });
check('boxed in: stops', boxed.vMax <= LIVE.creep, boxed.vMax.toFixed(3));
check('speed grows with room', speedForRoom(0.1, 0.2) < speedForRoom(0.3, 0.2) && speedForRoom(0, 0.2) === 0);
check('stops within the room', [0.1, 0.2, 0.4].every((f) => speedForRoom(f, 0.2) * (0.2 + LIVE.reactS) <= f - LIVE.stopMargin + 1e-9));

const pts = []; const s = [];
for (let i = 0; i <= 50; i++) { pts.push({ x: i * 0.02, y: 0 }); s.push(i * 0.02); }
check('path blocked by a surprise on it', pathBlocked(pts, s, 0, [[0.4, 0.05]], 0.12));
check('not by one beside it', !pathBlocked(pts, s, 0, [[0.4, 0.2]], 0.12));
check('not by one already passed', !pathBlocked(pts, s, 30, [[0.2, 0]], 0.12));
check('surprises use the plan field', surprises([[0, 0], [1, 0]], { at: (x) => (x > 0.5 ? 0.3 : 0.01) }).length === 1);
const b = toBody([[1, 1.5]], { x: 1, y: 1, theta: Math.PI / 2 });
check('world to body', Math.abs(b[0][0] - 0.5) < 1e-9 && Math.abs(b[0][1]) < 1e-9);
print(fails ? `${fails} FAILED` : 'ALL PASS');
