/**
 * Rigid-body vehicle physics for the synthetic world, on the official MuJoCo WASM build
 * (public/vendor/mujoco, Apache-2.0).
 *
 * The truck is a tangible multibody sitting in the world, not a kinematic pose:
 *   chassis   free body (6 DOF), mass/inertia with the phone + D500 high up, box/cylinder
 *             collision shapes for the belly skid, bumpers, shell, phone and lidar turret
 *   corners   slide joint (suspension: spring + damper, ±12 mm travel, soft limit = bump stop)
 *   front     steering hinge (position servo, like the RC servo)
 *   wheels    cylinder geoms on spin hinges. Drivetrain as on the real truck: fixed 4WD with
 *             no differentials. All four spin joints are locked together by equality
 *             constraints and driven by one velocity-servo motor with a torque limit, so in a
 *             turn the tyres scrub. Steering knuckles have Ackermann geometry.
 * The world: walls and the partition (with the doorway) as boxes, each rock as the same
 * half-buried ellipsoid the simulated sensors ray-cast, and the floor bumps as a height field
 * sampled from SyntheticSCX30World.getGroundElevation(). So the wheels climb low rocks when they
 * can grip, the belly hangs up on taller ones, and nothing passes through walls.
 *
 * Conventions returned to the sim (vehicle body frame: x forward, y left, z up):
 *   pitch > 0 nose up, roll > 0 left side up, theta = yaw (CCW from +x)
 *   imu.accel = specific force (what a real accelerometer reads), imu.gyro = right-hand body rates
 */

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

export const TRUCK = {
  chassisMassKg: 0.37,
  cgHeightM: 0.07,
  chassisInertia: [0.0008, 0.0014, 0.0018], // roll, pitch, yaw (kg·m²)
  halfWheelbaseM: 0.0575,
  halfTrackM: 0.044,
  wheelRadiusM: 0.0275,
  wheelHalfWidthM: 0.011,
  wheelMassKg: 0.025,
  tyreFriction: 1.1,
  springNPerM: 110,
  damperNsPerM: 2.6,
  travelM: 0.012,
  wheelTorqueNm: 0.06,   // per wheel, at the axle (geared crawler motor stall torque / 4)
  driveKv: 0.004,        // velocity servo gain (N·m per rad/s of wheel-speed error)
  steerKp: 0.6,
  steerMaxRad: 0.6,
  imuAboveGroundM: 0.12, // phone IMU
  timestepS: 0.001,
};

const f = (x) => (+x).toFixed(5);

function buildXml(world, hf) {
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

  const R = T.wheelRadiusM;
  const springref = -(T.chassisMassKg / 4) * 9.81 / T.springNPerM; // static sag sits at q = 0
  const corner = (name, lx, ly, front) => {
    const tyre = `<body name="tyre${name}">
            <joint name="spin${name}" type="hinge" axis="0 1 0" damping="0.00002" armature="0.000005"/>
            <geom name="wheel${name}" class="wheel" type="cylinder" size="${f(R)} ${f(T.wheelHalfWidthM)}" euler="1.5708 0 0" mass="${f(T.wheelMassKg)}"/>
          </body>`;
    const inner = front
      ? `<body name="knuckle${name}">
          <inertial pos="0 0 0" mass="0.004" diaginertia="2e-7 2e-7 2e-7"/>
          <joint name="steer${name}" type="hinge" axis="0 0 1" range="${-T.steerMaxRad} ${T.steerMaxRad}" damping="0.003" armature="0.00001"/>
          ${tyre}
        </body>`
      : tyre;
    return `<body name="corner${name}" pos="${f(lx)} ${f(ly)} ${f(R)}">
        <inertial pos="0 0 0" mass="0.006" diaginertia="2e-7 2e-7 2e-7"/>
        <joint name="susp${name}" type="slide" axis="0 0 1" range="${-T.travelM} ${T.travelM}" stiffness="${T.springNPerM}" springref="${f(springref)}" damping="${T.damperNsPerM}" solreflimit="0.006 1"/>
        ${inner}
      </body>`;
  };
  const L = T.halfWheelbaseM;
  const W = T.halfTrackM;
  const [ix, iy, iz] = T.chassisInertia;

  return `<mujoco model="scx-crawler">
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
  </default>
  <asset>
    <hfield name="terrain" nrow="${hf.nrow}" ncol="${hf.ncol}" size="${f(hf.rx)} ${f(hf.ry)} ${f(hf.elev)} 0.02"/>
  </asset>
  <worldbody>
    ${globalThis.__physFlatFloor ? '<geom name="terrain" class="static" type="plane" size="0 0 1"/>' : `<geom name="terrain" class="static" type="hfield" hfield="terrain" pos="${f(hf.cx)} ${f(hf.cy)} 0"/>`}
    ${wallXml}
    ${rockXml}
    <body name="chassis" pos="0 0 0.02">
      <freejoint name="root"/>
      <inertial pos="0 0 ${f(T.cgHeightM)}" mass="${T.chassisMassKg}" diaginertia="${ix} ${iy} ${iz}"/>
      <geom name="skid" class="shell" type="box" pos="0 0 0.048" size="0.05 0.022 0.016"/>
      <geom name="frame" class="shell" type="box" pos="0 0 0.06" size="0.085 0.03 0.014"/>
      <geom name="bumperF" class="shell" type="box" pos="0.094 0 0.052" size="0.008 0.045 0.012"/>
      <geom name="bumperR" class="shell" type="box" pos="-0.094 0 0.052" size="0.008 0.045 0.012"/>
      <geom name="shell" class="shell" type="box" pos="0 0 0.088" size="0.1 0.056 0.016"/>
      <geom name="phone" class="shell" type="box" pos="0.0 0 0.118" size="0.075 0.038 0.014"/>
      <geom name="turret" class="shell" type="cylinder" pos="0 0 0.142" size="0.026 0.01"/>
      <site name="imu" pos="0 0 ${f(T.imuAboveGroundM)}"/>
      ${corner('FL', L, W, true)}
      ${corner('FR', L, -W, true)}
      ${corner('RL', -L, W, false)}
      ${corner('RR', -L, -W, false)}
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
    <!-- One motor: velocity servo on the driveline (speed = sum of the 4 wheel rates); the same
         torque reaches every wheel, limited to the per-wheel stall torque -->
    <velocity name="drive" tendon="driveline" kv="${T.driveKv}" forcerange="${-T.wheelTorqueNm} ${T.wheelTorqueNm}" ctrlrange="-240 240"/>
    <position name="steerFL" joint="steerFL" kp="${T.steerKp}" ctrlrange="${-T.steerMaxRad} ${T.steerMaxRad}"/>
    <position name="steerFR" joint="steerFR" kp="${T.steerKp}" ctrlrange="${-T.steerMaxRad} ${T.steerMaxRad}"/>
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
  static async create(world) {
    const mj = await loadMujoco();
    return new VehiclePhysics(mj, world);
  }

  constructor(mj, world) {
    this.mj = mj;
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
        const h = world.getGroundElevation(x, y);
        heights[r * hf.ncol + c] = h;
        if (h > hMax) hMax = h;
      }
    }
    hf.elev = Math.max(hMax, 1e-3);

    this.xml = buildXml(world, hf);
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
    this.suspQ = ['FL', 'FR', 'RL', 'RR'].map((n) => m.jnt_qposadr[id(OBJ_JOINT, `susp${n}`)]);
    this.driveAct = [id(OBJ_ACT, 'drive')];
    this.steerAct = ['FL', 'FR'].map((n) => id(OBJ_ACT, `steer${n}`));
    // Geom classes for contact classification
    this.geomKind = new Int8Array(m.ngeom); // 0 terrain, 1 wall, 2 rock, 3 wheel, 4 shell
    this.rockTall = new Uint8Array(m.ngeom);
    for (let g = 0; g < m.ngeom; g++) {
      const body = m.geom_bodyid[g];
      if (body !== 0) {
        const nm = this._geomName(g);
        this.geomKind[g] = nm && nm.startsWith('wheel') ? 3 : 4;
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
    const w = cmdSpeed / TRUCK.wheelRadiusM;
    for (const a of this.driveAct) ctrl[a] = 4 * w; // driveline tendon speed = sum of 4 wheel rates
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
    let wall = false, rock = false, belly = false;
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
        wall ||= c.wall; rock ||= c.rock; belly ||= c.belly;
      }
    }
    this.lastContact = { wall, rock, belly, wheelsDown: this._wheelsDown };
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
      x: xp[3 * tb], y: xp[3 * tb + 1], z: xp[3 * tb + 2], spin: q[this.spinQ[i]], susp: q[this.suspQ[i]],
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
    };
  }
}
