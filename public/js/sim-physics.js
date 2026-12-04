/**
 * Rigid-body vehicle physics for the synthetic world, on the official MuJoCo WASM build
 * (public/vendor/mujoco, Apache-2.0).
 *
 * The truck is a tangible multibody sitting in the world, built from the published SCX30 /
 * component specs in vehicle-spec.js (estimates are tagged there):
 *   chassis   free body (6 DOF); mass, CoM and inertia summed from the parts (stock chassis,
 *             brushless motor, ESC, LiPo, XIAO, sensors, Bluefox NX1 sideways at the windshield,
 *             D500 on the cab roof); box collision shapes for the skid, frame, bumpers, body
 *             shell, phone and lidar
 *   axles     two solid axles on 4-links, as on the real truck: heave + articulation joints with
 *             the two shocks' spring/damper and travel limits; diff pumpkin + tubes collide
 *   front     steering knuckles on the front axle, SX112 servo (position loop, torque-limited),
 *             Ackermann geometry
 *   wheels    cylinder tyres on spin hinges. Fixed 4WD with no differentials: the four spin
 *             joints are locked together by equality constraints and driven by one motor
 *             (5000KV on 2S through 131.58:1: no-load speed, current-limited torque), so the tyres scrub in turns and speed sags under load.
 * The world: walls and the partition (with the doorway) as boxes, each rock as the same
 * half-buried ellipsoid the simulated sensors ray-cast, and the floor bumps as a height field
 * sampled from SyntheticSCX30World.getBaseElevation(), plus exact rug/threshold/ramp prisms. So the wheels climb low rocks when they
 * can grip, the belly hangs up on taller ones, and nothing passes through walls.
 *
 * Conventions returned to the sim (vehicle body frame: x forward, y left, z up):
 *   pitch > 0 nose up, roll > 0 left side up, theta = yaw (CCW from +x)
 *   imu.accel = specific force (what a real accelerometer reads), imu.gyro = right-hand body rates
 */

import { SPEC, COMPONENTS, UNSPRUNG, DERIVED, IMU_POS, BODY } from './vehicle-spec.js';

import { prismVertices } from './sim-terrain.js';
import { TRAILER, TRAILER_BODY } from './trailer.js';

const VENDOR = new URL('../vendor/mujoco/', import.meta.url).href;
let mujocoPromise = null;

export function loadMujoco() {
  if (!mujocoPromise) {
    mujocoPromise = import(`${VENDOR}mujoco.js`).then((m) =>
      m.default({ locateFile: (p) => VENDOR + p, print: () => {}, printErr: (t) => console.warn('[mujoco]', t) })
    );
  }
  return mujocoPromise;
}

export const TRUCK = (() => {
  const S = SPEC, D = DERIVED;
  return {
    sprungMassKg: D.sprung.massKg,
    com: D.sprung.com,
    inertia: D.sprung.inertia,
    halfWheelbaseM: D.halfWheelbaseM,
    halfTrackM: D.halfTrackM,
    wheelRadiusM: D.wheelRadiusM,
    wheelHalfWidthM: S.tyreWidthM / 2,
    wheelMassKg: UNSPRUNG.wheelKg,
    axleMassKg: UNSPRUNG.axleKg,
    tyreFriction: S.tyreFriction,
    // Axle heave / articulation from two shocks per axle
    heaveStiffness: 2 * S.shockRateNPerM,
    rollStiffness: 2 * S.shockRateNPerM * (S.shockSpacingM / 2) ** 2,
    heaveTravelM: S.shockTravelM,
    articulationRad: S.shockTravelM / (S.shockSpacingM / 2),
    steerKp: 0.6,
    steerMaxRad: S.maxSteerRad,
    noLoadSpeedMs: D.noLoadSpeedMs,
    imuPos: IMU_POS,
    timestepS: 0.001,
  };
})();

const f = (x) => (+x).toFixed(6);

/**
 * The hitched trailer (trailer.js TRAILER_BODY): on the chassis at the hitch pin, free to swing
 * (yaw, to where it would hit the truck), pitch and roll over bumps; a rigid axle with two
 * free-rolling wheels, no springs. Its parts collide with the world, not with the truck.
 */
function trailerXml() {
  const B = TRAILER_BODY, b = B.bed, p = B.battery, w = B.wheel;
  const boxG = (n, q, mass) => `<geom name="${n}" class="trailer" type="box" pos="${f((q.x0 + q.x1) / 2)} 0 ${f((q.z0 + q.z1) / 2)}" size="${f((q.x1 - q.x0) / 2)} ${f(q.hw)} ${f((q.z1 - q.z0) / 2)}" mass="${f(mass)}"/>`;
  const wheel = (n, y) => `<body name="twheel${n}" pos="${f(w.x)} ${f(y)} ${f(w.z)}">
          <joint name="tspin${n}" type="hinge" axis="0 1 0" damping="0.000002"/>
          <geom name="twheel${n}" class="twheel" type="cylinder" size="${f(w.r)} ${f(w.hw)}" euler="1.5708 0 0" mass="${f(w.massKg)}"/>
        </body>`;
  return `<body name="trailer" pos="${f(TRAILER.hitchX)} 0 ${f(B.hitchZ)}">
        <joint name="tyaw" type="hinge" axis="0 0 1" range="-1.45 1.45" damping="0.0002"/>
        <joint name="tpitch" type="hinge" axis="0 1 0" range="-0.45 0.45" damping="0.0002"/>
        <joint name="troll" type="hinge" axis="1 0 0" range="-0.3 0.3" damping="0.0002"/>
        ${boxG('tbed', b, b.massKg)}
        ${boxG('tbattery', p, p.massKg)}
        <geom name="tpole" class="trailer" type="cylinder" pos="${f(B.pole.x)} ${f(B.pole.y)} ${f(B.pole.z1 / 2)}" size="${f(B.pole.r)} ${f(B.pole.z1 / 2)}" mass="0.002"/>
        ${wheel('L', w.y)}
        ${wheel('R', -w.y)}
      </body>`;
}

function buildXml(world, hf, { trailer = false } = {}) {
  const T = TRUCK;
  const S = world.dims.arenaHalf;
  const NY = world.dims.annexNorthY;
  const wallH = 0.5;
  const t = 0.05;
  const walls = [
    // name, cx, cy, hx, hy
    ['wall-w', -S - t, (NY - S) / 2, t, (NY + S) / 2 + t],
    ['wall-e', S + t, (NY - S) / 2, t, (NY + S) / 2 + t],
    ['wall-s', 0, -S - t, S + 2 * t, t],
    ['wall-n', 0, NY + t, S + 2 * t, t],
    ['part-w', (-S + world.dims.doorXMin) / 2, S, (world.dims.doorXMin + S) / 2, 0.04],
    ['part-e', (world.dims.doorXMax + S) / 2, S, (S - world.dims.doorXMax) / 2, 0.04],
  ];
  const wallXml = walls.map(([n, x, y, hx, hy]) =>
    `<geom name="${n}" class="static" type="box" pos="${f(x)} ${f(y)} ${f(wallH / 2)}" size="${f(hx)} ${f(hy)} ${f(wallH / 2)}"/>`).join('\n    ');
  const rockXml = world.obstacles.map((o) =>
    `<geom name="${o.id}" class="static" type="ellipsoid" pos="${f(o.x)} ${f(o.y)} 0" size="${f(o.radius * 0.9)} ${f(o.radius * 0.9)} ${f(o.height * 0.95)}"/>`).join('\n    ');
  const roomXml = (world.roomSolids || []).map((b) =>
    `<geom name="room-${b.id}" class="static" type="box" pos="${f((b.x0+b.x1)/2)} ${f((b.y0+b.y1)/2)} ${f((b.z0+b.z1)/2)}" size="${f((b.x1-b.x0)/2)} ${f((b.y1-b.y0)/2)} ${f((b.z1-b.z0)/2)}"/>`).join('\n    ');

  const terrainAssets = (world.terrainFixtures || []).map(p=>
    `<mesh name="fixture-${p.id}" vertex="${prismVertices(p).flat().map(f).join(' ')}"/>`).join('\n');
  const terrainXml = (world.terrainFixtures || []).map(p=>
    `<geom name="fixture-${p.id}" class="static" type="mesh" mesh="fixture-${p.id}" friction="${p.friction || .8} 0.005 0.0001"/>`).join('\n');
  const R = T.wheelRadiusM;
  const L = T.halfWheelbaseM;
  const W = T.halfTrackM;
  const g = 9.81;
  // Sprung weight on each axle from the CoM position; springref puts the static sag at q = 0
  const frontShare = 0.5 + T.com[0] / (2 * L);
  const loadF = T.sprungMassKg * g * frontShare;
  const loadR = T.sprungMassKg * g * (1 - frontShare);
  const zeta = SPEC.shockDampingRatio;
  const heaveDamp = (load) => 2 * zeta * Math.sqrt(T.heaveStiffness * load / g);
  const rollDamp = (load) => heaveDamp(load) * (SPEC.shockSpacingM / 2) ** 2;
  // Rotor inertia reflected through the gearbox, shared by the four (locked-together) wheels
  const DBG = globalThis.__physDbg || {};
  const armature = DBG.arm ?? 0.000005;

  const tyre = (n) => `<body name="tyre${n}">
            <joint name="spin${n}" type="hinge" axis="0 1 0" damping="0.00002" armature="${f(armature)}"/>
            <geom name="wheel${n}" class="wheel" type="cylinder" size="${f(R)} ${f(T.wheelHalfWidthM)}" euler="1.5708 0 0" mass="${f(DBG.wm ?? T.wheelMassKg)}"/>
          </body>`;
  const side = (n, y, front) => front
    ? `<body name="knuckle${n}" pos="0 ${f(y)} 0">
          <inertial pos="0 0 0" mass="0.002" diaginertia="1e-7 1e-7 1e-7"/>
          <joint name="steer${n}" type="hinge" axis="0 0 1" range="${-T.steerMaxRad} ${T.steerMaxRad}" damping="0.002" armature="0.00001"/>
          ${tyre(n)}
        </body>`
    : `<body name="hub${n}" pos="0 ${f(y)} 0">${tyre(n)}</body>`;
  // Solid axle on a 4-link: heave + articulation (roll) relative to the chassis, with the two
  // shocks as spring/damper on both, limited by shock travel. Diff pumpkin + tubes collide.
  const axle = (a, x, load, front) => `<body name="axle${a}" pos="${f(x)} 0 ${f(R)}">
        <inertial pos="0 0 0" mass="${f(T.axleMassKg)}" diaginertia="3e-6 3e-7 3e-6"/>
        <joint name="heave${a}" type="slide" axis="0 0 1" range="${-T.heaveTravelM} ${T.heaveTravelM}" stiffness="${f(T.heaveStiffness * (DBG.ks ?? 1))}" springref="${f(-load / (T.heaveStiffness * (DBG.ks ?? 1)))}" damping="${f(heaveDamp(load))}" solreflimit="0.005 1"/>
        <joint name="artic${a}" type="hinge" axis="1 0 0" range="${-T.articulationRad} ${T.articulationRad}" stiffness="${f(T.rollStiffness * (DBG.ks ?? 1))}" damping="${f(rollDamp(load))}" solreflimit="0.005 1"/>
        <geom name="pumpkin${a}" class="shell" type="sphere" pos="0 0 0" size="${f(SPEC.pumpkinRadiusM)}"/>
        <geom name="tube${a}" class="shell" type="capsule" fromto="0 ${f(-(W - 0.009))} 0 0 ${f(W - 0.009)} 0" size="0.0045"/>
        ${side(a + 'L', W, front)}
        ${side(a + 'R', -W, front)}
      </body>`;

  // Collision shell from the published body size and the mounted hardware
  const Lh = SPEC.lengthM / 2;
  const Wh = SPEC.widthM / 2;
  const comp = (name) => COMPONENTS.find((c) => c.name === name);
  const box = (n, c, s) => `<geom name="${n}" class="shell" type="box" pos="${f(c[0])} ${f(c[1])} ${f(c[2])}" size="${f(s[0] / 2)} ${f(s[1] / 2)} ${f(s[2] / 2)}"/>`;
  const phone = comp('Bluefox NX1');
  const d500 = comp('LDROBOT D500');
  const sk = SPEC.skidClearanceM;
  const [ix, iy, iz] = T.inertia;
  const [cx, cy, cz] = T.com;
  // Motor: velocity servo on the driveline tendon (velocity = sum of the four wheel rates).
  // ctrl = 4 × target wheel rate = duty × no-load rate (5000KV × 7.4 V / 131.58). The slope
  // kv is softer than the bare motor's back-EMF slope (η N² kt² / Rm ≈ 0.05 N·m per rad/s per
  // wheel, which is too stiff to integrate at 1 ms against ~1e-6 kg·m² wheels); it still
  // loses only ~3 % speed at the traction limit. Torque is capped at the current-limited stall
  // torque. Rotor inertia is NOT put on the wheel joints as armature: MuJoCo would react the
  // reflected N²·J on the chassis, ~N× more than the real stator reaction.
  const driveKv = DBG.kv ?? 0.004;
  const driveMax = DERIVED.stallWheelTorqueNm / 4;
  const ctrlMax = 4 * DERIVED.noLoadSpeedMs / R;
  return `<mujoco model="scx30-crawler">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="${T.timestepS}" integrator="implicitfast" cone="elliptic" impratio="5">
    <flag energy="disable"/>
  </option>
  <size memory="8M"/>
  <default>
    <geom solref="0.004 1" solimp="0.95 0.99 0.001" friction="0.8 0.005 0.0001"/>
    <default class="static"><geom contype="1" conaffinity="2"/></default>
    <default class="wheel"><geom contype="2" conaffinity="1" condim="3" friction="${T.tyreFriction} 0.005 0.0001"/></default>
    <default class="shell"><geom contype="2" conaffinity="1" condim="3" friction="0.5 0.005 0.0001" mass="0"/></default>
    <default class="trailer"><geom contype="2" conaffinity="1" condim="3" friction="0.5 0.005 0.0001"/></default>
    <default class="twheel"><geom contype="2" conaffinity="1" condim="3" friction="${T.tyreFriction} 0.005 0.0001"/></default>
  </default>
  <asset>
    ${terrainAssets}
    <hfield name="terrain" nrow="${hf.nrow}" ncol="${hf.ncol}" size="${f(hf.rx)} ${f(hf.ry)} ${f(hf.elev)} 0.02"/>
  </asset>
  <worldbody>
    ${globalThis.__physFlatFloor ? '<geom name="terrain" class="static" type="plane" size="0 0 1"/>' : `<geom name="terrain" class="static" type="hfield" hfield="terrain" pos="${f(hf.cx)} ${f(hf.cy)} 0"/>`}
    ${wallXml}
    ${rockXml}
    ${roomXml}
    ${terrainXml}
    <body name="chassis" pos="0 0 0.02">
      <freejoint name="root"/>
      <inertial pos="${f(cx)} ${f(cy)} ${f(cz)}" mass="${f(T.sprungMassKg)}" diaginertia="${f(ix)} ${f(iy)} ${f(iz)}"/>
      ${box('skid', [0, 0, sk + 0.004], [0.06, 0.028, 0.008])}
      ${box('frame', [0, 0, 0.032], [0.13, 0.036, 0.016])}
      ${box('bumperF', [Lh - 0.004, 0, 0.026], [0.008, 0.06, 0.014])}
      ${box('bumperR', [-Lh + 0.004, 0, 0.026], [0.008, 0.06, 0.014])}
      ${box('hood', BODY.hood.c, BODY.hood.s)}
      ${box('shell', BODY.cabin.c, BODY.cabin.s)}
      <geom name="phone" class="shell" type="box" pos="${f(phone.c[0])} 0 ${f(phone.c[2])}" size="${f(phone.s[0] / 2)} ${f(phone.s[1] / 2)} ${f(phone.s[2] / 2)}" euler="0 ${f(-phone.tiltRad * (DBG.tilt ?? 1))} 0"/>
      ${box('turret', d500.c, d500.s)}
      <site name="imu" pos="${f(DBG.imux ?? T.imuPos[0])} 0 ${f(DBG.imuz ?? T.imuPos[2])}"/>
      ${axle('F', L, loadF, true)}
      ${axle('R', -L, loadR, false)}
      ${trailer ? trailerXml() : ''}
    </body>
  </worldbody>
  <tendon>
    <fixed name="driveline"><joint joint="spinFL" coef="1"/><joint joint="spinFR" coef="1"/><joint joint="spinRL" coef="1"/><joint joint="spinRR" coef="1"/></fixed>
  </tendon>
  <equality>
    <!-- Locked diffs + fixed centre shaft: every wheel turns at the same rate -->
    <joint joint1="spinFR" joint2="spinFL" solref="0.003 1"/>
    <joint joint1="spinRL" joint2="spinFL" solref="0.003 1"/>
    <joint joint1="spinRR" joint2="spinFL" solref="0.003 1"/>
  </equality>
  <actuator>
    <!-- ESC duty → wheel-rate target; current-limited torque -->
    <velocity name="drive" tendon="driveline" kv="${f(driveKv)}" ctrlrange="${f(-ctrlMax)} ${f(ctrlMax)}" forcerange="${f(-driveMax)} ${f(driveMax)}"/>
    <!-- SX112 servo: stiff position loop, torque-limited -->
    <position name="steerFL" joint="steerFL" kp="${T.steerKp}" ctrlrange="${-T.steerMaxRad} ${T.steerMaxRad}" forcerange="${-SPEC.servoTorqueNm} ${SPEC.servoTorqueNm}"/>
    <position name="steerFR" joint="steerFR" kp="${T.steerKp}" ctrlrange="${-T.steerMaxRad} ${T.steerMaxRad}" forcerange="${-SPEC.servoTorqueNm} ${SPEC.servoTorqueNm}"/>
  </actuator>
  <sensor>
    <accelerometer name="acc" site="imu"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>`;
}

/** MuJoCo xmat (row-major 3×3) → [fwd(3), left(3), up(3)] column vectors. */
function colMajor(xm, o) {
  return [xm[o], xm[o + 3], xm[o + 6], xm[o + 1], xm[o + 4], xm[o + 7], xm[o + 2], xm[o + 5], xm[o + 8]];
}

export class VehiclePhysics {
  /** @param world SyntheticSCX30World (needs obstacles, getGroundElevation, dims) */
  static async create(world, opts = {}) {
    const mj = await loadMujoco();
    return new VehiclePhysics(mj, world, opts);
  }

  constructor(mj, world, { trailer = false } = {}) {
    this.mj = mj;
    this.hasTrailer = trailer;
    const S = world.dims.arenaHalf;
    const NY = world.dims.annexNorthY;
    const step = 0.025;
    const hf = { cx: 0, cy: (NY - S) / 2, rx: S + 0.1, ry: (NY + S) / 2 + 0.1 };
    hf.ncol = Math.round((2 * hf.rx) / step) + 1;
    hf.nrow = Math.round((2 * hf.ry) / step) + 1;
    const heights = new Float32Array(hf.nrow * hf.ncol);
    let hMax = 0;
    for (let r = 0; r < hf.nrow; r++) {
      const y = hf.cy - hf.ry + (r / (hf.nrow - 1)) * 2 * hf.ry;
      for (let c = 0; c < hf.ncol; c++) {
        const x = hf.cx - hf.rx + (c / (hf.ncol - 1)) * 2 * hf.rx;
        const h = (world.getBaseElevation || world.getGroundElevation).call(world,x,y);
        heights[r * hf.ncol + c] = h;
        if (h > hMax) hMax = h;
      }
    }
    hf.elev = Math.max(hMax, 1e-3);

    this.xml = buildXml(world, hf, { trailer });
    this.model = mj.MjModel.from_xml_string(this.xml);
    const hd = this.model.hfield_data;
    for (let i = 0; i < heights.length; i++) hd[i] = heights[i] / hf.elev;
    this.data = new mj.MjData(this.model);

    const m = this.model;
    const id = (type, name) => mj.mj_name2id(m, type, name);
    const OBJ_BODY = mj.mjtObj?.mjOBJ_BODY?.value ?? 1;
    const OBJ_JOINT = mj.mjtObj?.mjOBJ_JOINT?.value ?? 3;
    const OBJ_GEOM = mj.mjtObj?.mjOBJ_GEOM?.value ?? 5;
    const OBJ_ACT = mj.mjtObj?.mjOBJ_ACTUATOR?.value ?? 19;
    this.chassisId = id(OBJ_BODY, 'chassis');
    this.tyreIds = ['FL', 'FR', 'RL', 'RR'].map((n) => id(OBJ_BODY, `tyre${n}`));
    this.spinQ = ['FL', 'FR', 'RL', 'RR'].map((n) => m.jnt_qposadr[id(OBJ_JOINT, `spin${n}`)]);
    this.heaveQ = ['F', 'R'].map((a) => m.jnt_qposadr[id(OBJ_JOINT, `heave${a}`)]);
    this.articQ = ['F', 'R'].map((a) => m.jnt_qposadr[id(OBJ_JOINT, `artic${a}`)]);
    this.driveAct = [id(OBJ_ACT, 'drive')];
    this.steerAct = ['FL', 'FR'].map((n) => id(OBJ_ACT, `steer${n}`));
    // Geom classes for contact classification
    this.geomKind = new Int8Array(m.ngeom); // 0 terrain, 1 wall, 2 rock, 3 wheel, 4 shell
    this.rockTall = new Uint8Array(m.ngeom);
    for (let g = 0; g < m.ngeom; g++) {
      const body = m.geom_bodyid[g];
      if (body !== 0) {
        const nm = this._geomName(g);
        // 5: the trailer (its wheels on the floor aren't the truck's belly)
        this.geomKind[g] = nm && nm.startsWith('wheel') ? 3 : nm && /^t(bed|battery|pole|wheel)/.test(nm) ? 5 : 4;
      }
    }
    for (const o of world.obstacles) {
      const g = id(OBJ_GEOM, o.id);
      if (g >= 0) { this.geomKind[g] = 2; this.rockTall[g] = o.height > 0.12 ? 1 : 0; }
    }
    for (const n of ['wall-w', 'wall-e', 'wall-s', 'wall-n', 'part-w', 'part-e']) {
      const g = id(OBJ_GEOM, n);
      if (g >= 0) this.geomKind[g] = 1;
    }
    for (const b of world.roomSolids || []) {
      const g = id(OBJ_GEOM, `room-${b.id}`);
      if (g >= 0) this.geomKind[g] = 1;
    }
    if (trailer) {
      this.trailerId = id(OBJ_BODY, 'trailer');
      this.trailerYawQ = m.jnt_qposadr[id(OBJ_JOINT, 'tyaw')];
      this.trailerWheelIds = ['L', 'R'].map((n) => id(OBJ_BODY, `twheel${n}`));
    }
    this.lastContact = { wall: false, rock: false, belly: false, wheelsDown: 4 };
  }

  _geomName(g) {
    try {
      const OBJ_GEOM = this.mj.mjtObj?.mjOBJ_GEOM?.value ?? 5;
      return this.mj.mj_id2name(this.model, OBJ_GEOM, g);
    } catch {
      return null;
    }
  }

  /** Place the truck at (x, y, theta), wheels just above the surface, at rest. */
  reset(x, y, theta, groundZ = 0) {
    const mj = this.mj;
    mj.mj_resetData(this.model, this.data);
    this._imuAvg = null;
    const q = this.data.qpos;
    q[0] = x; q[1] = y; q[2] = groundZ + 0.004;
    q[3] = Math.cos(theta / 2); q[4] = 0; q[5] = 0; q[6] = Math.sin(theta / 2);
    mj.mj_forward(this.model, this.data);
    // Let the suspension settle onto the floor
    const ctrl = this.data.ctrl;
    for (const a of this.driveAct) ctrl[a] = 0;
    for (const a of this.steerAct) ctrl[a] = 0;
    for (let i = 0; i < 300; i++) mj.mj_step(this.model, this.data);
    this._time = 0;
  }

  /**
   * Advance by dt with a commanded ground speed (m/s, from the ESC ramp) and steering angle
   * (rad, sim convention: positive = right turn).
   */
  step(cmdSpeed, steerAngle, dt) {
    const mj = this.mj;
    const ctrl = this.data.ctrl;
    // ESC duty: the commanded speed as a fraction of the no-load speed (the speed then sags
    // under load, as on the real truck)
    const duty = Math.max(-1, Math.min(1, cmdSpeed / TRUCK.noLoadSpeedMs));
    for (const a of this.driveAct) ctrl[a] = (4 * duty * TRUCK.noLoadSpeedMs) / TRUCK.wheelRadiusM;
    // Ackermann: both front wheels aim at the same turn centre on the rear-axle line.
    // Hinge about +z: positive = left; sim steerAngle positive = right.
    const dl = -steerAngle;
    const Lwb = 2 * TRUCK.halfWheelbaseM;
    const Wt = TRUCK.halfTrackM;
    let left = dl, right = dl;
    if (Math.abs(dl) > 1e-4) {
      const Rc = Lwb / Math.tan(dl); // signed turn radius (positive = left)
      left = Math.atan(Lwb / (Rc - Wt));
      right = Math.atan(Lwb / (Rc + Wt));
    }
    ctrl[this.steerAct[0]] = left;
    ctrl[this.steerAct[1]] = right;
    const n = Math.max(1, Math.round(dt / TRUCK.timestepS));
    let wall = false, rock = false, belly = false, trailerHit = false;
    // A real IMU low-passes and decimates internally: average the 1 kHz sensor over the frame
    // (sampling one instant would alias tyre/contact vibration into the reading)
    const sum = this._imuSum || (this._imuSum = new Float64Array(6));
    sum.fill(0);
    const sd = this.data.sensordata;
    for (let i = 0; i < n; i++) {
      mj.mj_step(this.model, this.data);
      for (let k = 0; k < 6; k++) sum[k] += sd[k];
      if (i % 4 === 3 || i === n - 1) {
        const c = this._classifyContacts();
        wall ||= c.wall; rock ||= c.rock; belly ||= c.belly; trailerHit ||= Boolean(c.trailerHit);
      }
    }
    this.lastContact = { wall, rock, belly, trailerHit, wheelsDown: this._wheelsDown };
    this._imuAvg = Array.from(sum, (x) => x / n);
    return this.state();
  }

  _classifyContacts() {
    const d = this.data;
    const out = { wall: false, rock: false, belly: false };
    const ncon = d.ncon;
    let down = 0;
    const seen = [false, false, false, false];
    if (ncon > 0) {
      const cons = d.contact;
      for (let i = 0; i < ncon; i++) {
        const c = cons.get(i);
        if (!c) continue;
        let g1 = c.geom1, g2 = c.geom2;
        if (this.geomKind[g1] >= 3) [g1, g2] = [g2, g1]; // g1 = world, g2 = vehicle
        const kw = this.geomKind[g1];
        const kv = this.geomKind[g2];
        const nz = Math.abs(c.frame[2]);
        if (kv === 3) {
          const wi = this._wheelIndexOfGeom(g2);
          if (wi >= 0 && !seen[wi]) { seen[wi] = true; down++; }
          if (kw === 1) out.wall = true;
          else if (kw === 2 && this.rockTall[g1] && nz < 0.6) out.rock = true;
        } else if (kv === 5) {
          // the trailer: only a wall or rock against it counts as hitting something
          if (kw === 1 || kw === 2) out.trailerHit = true;
        } else if (kv === 4) {
          if (kw === 1) out.wall = true;
          else if (kw === 2) { out.rock = true; out.belly = true; }
          else if (kw === 0) out.belly = true;
        }
        c.delete?.();
      }
      cons.delete?.();
    }
    this._wheelsDown = down;
    return out;
  }

  _wheelIndexOfGeom(g) {
    const body = this.model.geom_bodyid[g];
    return this.tyreIds.indexOf(body);
  }

  /** Pose, velocities, per-wheel positions and noise-free IMU, in sim conventions. */
  state() {
    const d = this.data;
    const b = this.chassisId;
    const xm = d.xmat;
    const o = 9 * b;
    const fx = xm[o], fy = xm[o + 3], fz = xm[o + 6];   // body x axis in world
    const ly = xm[o + 7];                               // z of body y axis
    const qv = d.qvel;
    const q = d.qpos;
    const vWorld = [qv[0], qv[1], qv[2]];
    const wl = [qv[3], qv[4], qv[5]]; // body-frame angular velocity
    // world yaw rate = (R · w_local).z
    const yawRate = xm[o + 6] * wl[0] + xm[o + 7] * wl[1] + xm[o + 8] * wl[2];
    const sd = this._imuAvg || d.sensordata;
    const xp = d.xpos;
    const wheels = this.tyreIds.map((tb, i) => ({
      x: xp[3 * tb], y: xp[3 * tb + 1], z: xp[3 * tb + 2], spin: q[this.spinQ[i]],
      // wheel travel relative to the chassis (+ = bump): axle heave plus articulation
      susp: q[this.heaveQ[i >> 1]] + (i & 1 ? -1 : 1) * TRUCK.halfTrackM * q[this.articQ[i >> 1]],
      R: colMajor(xm, 9 * tb), // full tyre orientation (axle = local y), includes spin, steer, tilt
    }));
    return {
      x: q[0],
      y: q[1],
      z: q[2],
      theta: Math.atan2(fy, fx),
      pitch: Math.asin(Math.max(-1, Math.min(1, fz))),
      roll: Math.asin(Math.max(-1, Math.min(1, ly))),
      v: vWorld[0] * fx + vWorld[1] * fy + vWorld[2] * fz,
      omega: yawRate,
      rollRate: wl[0],
      pitchRate: -wl[1],
      accel: { x: sd[0], y: sd[1], z: sd[2] },
      gyro: { x: sd[3], y: sd[4], z: sd[5] },
      wheels,
      R: colMajor(xm, o), // chassis rotation: columns forward, left, up (world)
      contact: this.lastContact,
      // The trailer: its frame at the hitch pin; phi = truck heading − trailer heading
      trailer: this.hasTrailer ? {
        x: xp[3 * this.trailerId], y: xp[3 * this.trailerId + 1], z: xp[3 * this.trailerId + 2],
        R: colMajor(xm, 9 * this.trailerId), phi: -q[this.trailerYawQ],
        wheels: this.trailerWheelIds.map((tb) => ({ x: xp[3 * tb], y: xp[3 * tb + 1], z: xp[3 * tb + 2], R: colMajor(xm, 9 * tb) })),
      } : null,
    };
  }
}
