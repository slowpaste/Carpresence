// gjs -m tests/js/navigation_test.js  (run from the repo root)
import {
  ClearanceField, planHybridAStar, steeringForCurvature, curvatureForSteering,
  throttleForSpeed, maxSpeed, minTurnRadius, DEFAULT_VEHICLE,
} from '../../public/js/navigation.js';
import { mapThrottleToUs, CRAWL_MAX_DELTA_US } from '../../public/js/protocol.js';
import { SPEC, DERIVED } from '../../public/js/vehicle-spec.js';

let fails = 0;
const check = (name, cond, extra = '') => {
  print(`${cond ? 'PASS' : 'FAIL'}  ${name} ${extra}`);
  if (!cond) fails++;
};

// Vehicle helpers
const R = minTurnRadius();
// SCX30: 99 mm wheelbase, ±0.56 rad → 0.158 m
check('min turn radius = wheelbase / tan(max steer)', Math.abs(R - SPEC.wheelbaseM / Math.tan(SPEC.maxSteerRad)) < 1e-6 && Math.abs(R - 0.158) < 0.002, R.toFixed(4));
for (const cmd of [-1, -0.4, 0, 0.3, 0.9]) {
  const k = curvatureForSteering(cmd);
  check(`steer↔curvature round-trip ${cmd}`, Math.abs(steeringForCurvature(k) - cmd) < 1e-9);
}
check('+steering turns right (negative curvature)', curvatureForSteering(0.5) < 0);
for (const v of [0.03, 0.08, 0.15, 0.22]) {
  const t = throttleForSpeed(v, true);
  const us = mapThrottleToUs(Math.round(t * 1000), true);
  const vOut = ((us - 1500) / 500) * DEFAULT_VEHICLE.vMaxCrawl;
  check(`crawl throttle inverse v=${v}`, Math.abs(vOut - v) < 0.004, `t=${t.toFixed(3)} → ${vOut.toFixed(3)}`);
}
// One motor: 5000KV × 7.4 V / 131.58 on 35 mm tyres = 0.515 m/s; crawl mode caps the pulse at 45 %
check('crawl top speed = 45 % of no-load', Math.abs(maxSpeed(true) - (CRAWL_MAX_DELTA_US / 500) * DERIVED.noLoadSpeedMs) < 1e-6 && Math.abs(maxSpeed(true) - 0.232) < 0.002, maxSpeed(true).toFixed(3));

// Synthetic 6 m × 6 m map at 5 cm
const DIM = 120;
const RES = 0.05;
const occ = new Uint8Array(DIM * DIM);
const W = (x, y) => { const gx = Math.floor((x + 3) / RES); const gy = Math.floor((y + 3) / RES); if (gx >= 0 && gy >= 0 && gx < DIM && gy < DIM) occ[gy * DIM + gx] = 1; };
const box = (x0, y0, x1, y1) => { for (let x = x0; x <= x1; x += RES / 2) { W(x, y0); W(x, y1); } for (let y = y0; y <= y1; y += RES / 2) { W(x0, y); W(x1, y); } };
box(-2.5, -2.5, 2.5, 2.5);
// Narrow corridor (inner width 0.48 m) along y = -2.0 .. -1.52 from x = -1 to 1.5
for (let x = -1.0; x <= 1.5; x += RES / 2) W(x, -1.52);
// A rock
for (let a = 0; a < 2 * Math.PI; a += 0.05) for (let r = 0; r <= 0.25; r += 0.02) W(0.5 + r * Math.cos(a), 0.5 + r * Math.sin(a));

const field = new ClearanceField(DIM, RES).build((i) => occ[i] === 1, -3, -3);
const rReq = DEFAULT_VEHICLE.footprintRadius + 0.02;

function validate(name, plan, start, goal) {
  check(`${name}: found`, Boolean(plan));
  if (!plan) return;
  let minC = Infinity;
  let maxK = 0;
  let len = 0;
  let maxMotionError = 0;
  for (const seg of plan.segments) {
    for (const p of seg.pts) { minC = Math.min(minC, field.at(p.x, p.y)); maxK = Math.max(maxK, Math.abs(p.k)); }
    len += seg.length;
    for (let i = 1; i < seg.pts.length; i++) {
      const a = seg.pts[i-1], b = seg.pts[i];
      if (Math.abs(b.k) < 1e-6) {
        maxMotionError = Math.max(maxMotionError, Math.abs(-(b.x-a.x)*Math.sin(a.th)+(b.y-a.y)*Math.cos(a.th)), Math.abs(b.th-a.th));
      } else {
        const offset=DEFAULT_VEHICLE.referenceOffsetM;
        const rearDx=b.x-a.x-offset*(Math.cos(b.th)-Math.cos(a.th));
        const rearDy=b.y-a.y-offset*(Math.sin(b.th)-Math.sin(a.th));
        maxMotionError = Math.max(maxMotionError, Math.hypot(rearDx-(Math.sin(b.th)-Math.sin(a.th))/b.k,
          rearDy+(Math.cos(b.th)-Math.cos(a.th))/b.k));
      }
    }
  }
  const end = plan.segments.at(-1).pts.at(-1);
  check(`${name}: clearance ≥ footprint+margin`, minC >= rReq - 1e-6, `min ${minC.toFixed(3)}`);
  check(`${name}: curvature ≤ 1/Rmin`, maxK <= 1 / R + 1e-6, `max ${maxK.toFixed(2)} (limit ${(1 / R).toFixed(2)})`);
  check(`${name}: ends at goal`, Math.hypot(end.x - goal.x, end.y - goal.y) < 0.05, `${Math.hypot(end.x - goal.x, end.y - goal.y).toFixed(3)}`);
  check(`${name}: consecutive poses follow the planned steering arc`, maxMotionError < 0.0002, maxMotionError.toFixed(5));
  print(`      segments ${plan.segments.map((s) => `${s.dir > 0 ? 'F' : 'R'}${s.length.toFixed(2)}`).join(' ')} · len ${len.toFixed(2)} · ${plan.expansions} expansions`);
}

let t0 = Date.now();
let s = { x: -1.5, y: 0, theta: 0 }; let g = { x: 1.5, y: 0.5 };
let plan = planHybridAStar(field, s, g);
validate('open run around rock', plan, s, g); print(`      ${Date.now() - t0} ms`);

t0 = Date.now();
s = { x: 0.8, y: -1.76, theta: 0 }; g = { x: -0.3, y: -1.76 };
plan = planHybridAStar(field, s, g);
validate('goal behind in 0.48 m corridor', plan, s, g); print(`      ${Date.now() - t0} ms`);
check('corridor: uses reverse (cannot U-turn)', plan && plan.segments.some((sg) => sg.dir < 0));

t0 = Date.now();
s = { x: 0, y: 1.5, theta: 0 }; g = { x: -0.6, y: 1.5 };
plan = planHybridAStar(field, s, g);
validate('goal 0.6 m behind in open space', plan, s, g); print(`      ${Date.now() - t0} ms`);

t0 = Date.now();
s = { x: -2.2, y: -2.2, theta: Math.PI * 1.25 }; g = { x: -1.2, y: -1.0 };
plan = planHybridAStar(field, s, g);
validate('nose in corner', plan, s, g); print(`      ${Date.now() - t0} ms`);

s = { x: -1.0, y: 1.0, theta: 0 }; g = { x: -0.88, y: 1.055 };
plan = planHybridAStar(field, s, g, { stepM: 0.04, stateResM: 0.02, goalTol: 0.02 });
validate('short lateral correction with fine state resolution', plan, s, g);
if (plan) {
  const last = plan.segments[plan.segments.length - 1].pts.at(-1);
  check('fine correction ends within 2 cm', Math.hypot(last.x - g.x, last.y - g.y) <= 0.02);
}

const escapeField = new ClearanceField(80,0.05).build(i => i % 80 === 37,-2,-2);
const escapeStart = {x:0,y:0,theta:Math.PI/2};
const escapePlan = planHybridAStar(escapeField,escapeStart,{x:0.4,y:0.5});
check('escape can leave a quantized tight start', Boolean(escapePlan));
if (escapePlan) {
  let distance=0, escaped=true;
  for(const seg of escapePlan.segments) for(let i=0;i<seg.pts.length;i++) {
    const p=seg.pts[i]; if(i) distance+=Math.hypot(p.x-seg.pts[i-1].x,p.y-seg.pts[i-1].y);
    if(escapeField.at(p.x,p.y)<escapeField.at(0,0)-0.01001 || (distance>=0.35 && escapeField.at(p.x,p.y)<rReq))escaped=false;
  }
  check('escape does not move deeper or slide along the wall indefinitely',escaped);
}
const divided = new ClearanceField(80,0.05).build(i=>i%80===40,-2,-2);
check('heuristic fallback cannot cross a solid wall',!planHybridAStar(divided,{x:-0.5,y:0,theta:0},{x:0.5,y:0},{budgetMs:30,maxExpansions:2000}));

print(fails ? `${fails} FAILED` : 'ALL PASS');
