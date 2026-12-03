// gjs -m tests/js/autonomy_test.js  (run from the repo root): partial paths, escape, short plan
import { planHybridAStar, ClearanceField, reachableFrom, nearestReachable, curvatureForSteering, DEFAULT_VEHICLE } from '../../public/js/navigation.js';
import { arcEnd, escapeArc } from '../../public/js/live-avoid.js';
import { shortPlan, PLAN_STEPS } from '../../public/js/short-plan.js';
import { SPEC } from '../../public/js/vehicle-spec.js';

let fails = 0;
const check = (name, cond, extra = '') => { print(`${cond ? 'PASS' : 'FAIL'}  ${name} ${extra}`); if (!cond) fails++; };

// 8×8 m grid at 5 cm; a closed 3×3 m room round the origin
const DIM = 160, RES = 0.05;
const field = new ClearanceField(DIM, RES);
field.build((i) => {
  const x = -4 + ((i % DIM) + 0.5) * RES, y = -4 + (((i / DIM) | 0) + 0.5) * RES;
  return Math.abs(Math.max(Math.abs(x), Math.abs(y)) - 1.5) < 0.05;
}, -4, -4);
const start = { x: 0, y: 0, theta: 0 };
const goal = { x: 2.6, y: 0.3 };
const vehicle = DEFAULT_VEHICLE;
check('unreachable goal, partial off: no plan', planHybridAStar(field, start, goal, { vehicle, budgetMs: 2000 }) === null);
const reach = reachableFrom(field, start, 0.08);
const near = nearestReachable(field, reach, goal, 0.08);
check('nearest reachable spot is inside the room, by the goal\'s wall', near && near.x < 1.45 && near.x > 1.2 && Math.abs(near.y - 0.3) < 0.15, near && `${near.x.toFixed(2)},${near.y.toFixed(2)}`);
check('cells outside the room are unreachable', reach[field.cellOf(2.6, 0.3)] === Infinity);
const plan = near && planHybridAStar(field, start, near, { vehicle, budgetMs: 2000, partial: true });
check('a path to it', Boolean(plan));
check('every point on it fits', plan && plan.segments.every((s) => s.pts.every((p) => field.at(p.x, p.y) > 0.06)));

const e = arcEnd({ x: 0, y: 0, theta: 0 }, 0, 0.1, 0.0495);
check('arcEnd straight', Math.abs(e.x - 0.1) < 1e-9 && Math.abs(e.y) < 1e-9);
const r = arcEnd({ x: 1, y: 2, theta: 0.5 }, 2, -0.1, 0.0495);
const b = arcEnd(r, 2, 0.1, 0.0495);
check('arcEnd there and back', Math.hypot(b.x - 1, b.y - 2) < 1e-9 && Math.abs(b.theta - 0.5) < 1e-9);

const curvature = (s) => curvatureForSteering(s, vehicle);
const wall = [];
for (let y = -0.3; y <= 0.3; y += 0.02) wall.push([0.12, y]);
const esc = escapeArc({ pose: start, body: wall, clearance: (x) => 0.12 - x, curvature, pivot: SPEC.wheelbaseM / 2 });
check('nose to a wall: backs out', esc && esc.dir === -1, esc && `steer ${esc.steer.toFixed(2)} ${esc.dist.toFixed(2)} m`);
const ring = [];
for (let a = 0; a < 6.28; a += 0.05) ring.push([0.105 * Math.cos(a), 0.105 * Math.sin(a)]);
check('boxed in: no way out', escapeArc({ pose: start, body: ring, clearance: () => 0.1, curvature, pivot: SPEC.wheelbaseM / 2 }) === null);

const pts = [];
const ss = [];
for (let i = 0; i <= 40; i++) { pts.push({ x: i * 0.025, y: 0, theta: 0 }); ss.push(i * 0.025); }
const mk = (o = {}) => ({ autonomyActive: true, maneuverState: 'FORWARD', lastCmdThrottle: 0.6, lastCmdSteering: 0, _steerEst: 0, pose: { x: 0, y: 0, theta: 0, v: 0.25 }, vehicle,
  navPlan: { segments: [{ dir: 1, pts, s: ss, length: 1 }] }, navSeg: 0, navIdx: 0, ...o });
const p = shortPlan(mk());
check('short plan: full length, ends at throttle 0', p.length === PLAN_STEPS && p[PLAN_STEPS - 1].throttle === 0 && p[0].throttle > 0.5, p.map((q) => q.throttle.toFixed(2)).join(' '));
check('short plan: throttle never rises', p.every((q, i) => !i || q.throttle <= p[i - 1].throttle));
check('short plan: straight path stays straight', p.every((q) => Math.abs(q.steering) < 0.05));
const off = shortPlan(mk({ pose: { x: 0, y: 0.04, theta: 0, v: 0.25 } }));
check('short plan: steers back to the path', off[3].steering * p[0].throttle !== 0 && Math.sign(curvature(off[3].steering)) === -1);
check('short plan: obstacle close ahead cuts the throttle', shortPlan(mk(), { body: [[0.14, 0]] }).every((q) => q.throttle === 0));
check('short plan: near the end of the path stops', shortPlan(mk({ navIdx: 39, pose: { x: 0.98, y: 0, theta: 0, v: 0.25 } })).every((q) => q.throttle === 0));
check('short plan: manoeuvres just stop', shortPlan(mk({ maneuverState: 'CUSP' })).every((q) => q.throttle === 0));
check('short plan: none when not driving', shortPlan(mk({ autonomyActive: false })) === null);
if (fails) throw new Error(`${fails} FAILED`);
