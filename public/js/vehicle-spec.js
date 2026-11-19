/**
 * The truck as built: Axial SCX30 + GOUPRC 1621 5000KV brushless + GP-M32 ESC + Bluefox NX1 +
 * LDROBOT D500 + VL53L5CX 8x8 + 4× TOF400C + XIAO ESP32-C6. Pure data + derived quantities,
 * no DOM. Used by the MuJoCo model (sim-physics.js), the renderer and kinematic fallback
 * (sim-world.js) and the planner's vehicle model (navigation.js).
 *
 * Every number is tagged:
 *   [pub]  published by the manufacturer / retailer listings
 *   [est]  estimate (not published); replace with a measurement when the truck exists.
 *          The ones that matter most: component masses (kitchen scale), track width and
 *          tyre diameter (calipers), spring rate, motor winding resistance.
 *
 * Body frame: x forward, y left, z up; origin on the ground under the midpoint of the
 * wheelbase with the truck at rest (so z = height above the floor).
 */

export const SPEC = {
  /* ---- Axial SCX30 chassis ------------------------------------------------------------ */
  wheelbaseM: 0.099,        // [pub] 3.88" (99 mm), Axial listings for Bronco / K10 / JLU
  lengthM: 0.162,           // [pub] Bronco 162 mm (K10 161, JLU 152)
  widthM: 0.072,            // [pub] Bronco 72 mm (K10 77, JLU 70), measured over the tyres
  bodyHeightM: 0.071,       // [pub] Bronco 71 mm (K10 75)
  tyreDiameterM: 0.035,     // [pub] K10 FAQ: stock tyres "approximately 35 mm tall" (0.7" wheels)
  tyreWidthM: 0.013,        // [est]
  stockMassKg: 0.141,       // [pub, one retailer] RTR without the add-ons below
  finalDriveRatio: 131.58,  // [pub] motor turns per wheel turn (11T pinion / 30T spur)
  shockLengthM: 0.0215,     // [pub] Bronco "damped 21.5 mm shocks" (K10: 25 mm)
  shockTravelM: 0.006,      // [est] at the wheel
  shockSpacingM: 0.044,     // [est] lateral distance between the two shocks of an axle
  shockRateNPerM: 200,      // [est] per shock, stiffened so the phone + D500 don't sit the body on its bump stops
  shockDampingRatio: 0.5,   // [est]
  pumpkinRadiusM: 0.0085,   // [est] diff housing; ~9 mm under-axle clearance on stock tyres
  skidClearanceM: 0.020,    // [est] transmission skid plate above the floor
  maxSteerRad: 0.56,        // [est] servo end-points (1150..1850 µs), unchanged from before
  tyreFriction: 1.0,        // [est] soft crawler rubber on wood / laminate

  /* ---- Drivetrain: fixed 4WD, locked axles, no centre diff ---------------------------- */
  batteryV: 7.4,            // [pub] 2S LiPo nominal (8.4 V full)
  motorKv: 5000,            // [pub] GOUPRC 1621 5000KV, rpm per volt
  currentLimitA: 15,        // [est] what a micro 2S pack sustains (GP-M32 is rated 30 A)
  drivetrainEfficiency: 0.65, // [est] plastic micro gearbox + worm-free axles

  /* ---- Steering servo ----------------------------------------------------------------- */
  servoSecPer60: 0.073,     // [pub] Spektrum SX112 at 6 V
  servoTorqueNm: 0.05,      // [pub] 7.1 oz-in at 6 V (listings disagree; lower bound)

  /* ---- Mounted hardware --------------------------------------------------------------- */
  phone: { massKg: 0.106, sizeM: [0.0125, 0.049, 0.100] }, // [pub] Bluefox NX1: 100 × 49 × 12.5 mm, 106 g
  cameraHfovDeg: 68,        // [est] NX1 front camera, landscape
  cameraAspect: 1.6,        // operator video frame (640 × 400)
  d500: { massKg: 0.045, sizeM: [0.054, 0.046, 0.035] },   // [pub] LDROBOT D500 / STL-19P: 54 × 46.3 × 35 mm, 45 g
};

// Body moulding (SUV-style, Bronco/JLU-like) within the published 162 × 72 × 71 mm. [est] split:
// a low hood over the front axle, the cabin behind the windshield line, both hollow shells whose
// lower edge clears the 35 mm tyres.
const BODY_BOTTOM_Z = 0.040;                       // [est] fender line, clears the tyres at full bump
const HOOD_TOP_Z = 0.054;                           // [est] hood / cowl
const WINDSHIELD_X = 0.030;                         // [est] cabin front
const BOX = (x0, x1, z0, z1, w = SPEC.widthM - 0.002) => ({ c: [(x0 + x1) / 2, 0, (z0 + z1) / 2], s: [x1 - x0, w, z1 - z0] });
export const BODY = {
  hood: BOX(WINDSHIELD_X, SPEC.lengthM / 2, BODY_BOTTOM_Z, HOOD_TOP_Z),
  cabin: BOX(-SPEC.lengthM / 2, WINDSHIELD_X, BODY_BOTTOM_Z, SPEC.bodyHeightM),
};

// Mount layout (body frame, metres). The phone stands sideways (landscape) on the cowl, leaning
// on the windshield line; the D500 sits on the cabin roof on a printed standoff that puts its
// scan plane ~7 mm above the phone's top edge, so the phone does not shadow the forward sector.
const PHONE_X = WINDSHIELD_X + SPEC.phone.sizeM[0] / 2 + 0.001;
const PHONE_BOTTOM_Z = HOOD_TOP_Z;
const PHONE_TOP_Z = PHONE_BOTTOM_Z + SPEC.phone.sizeM[1]; // landscape: 49 mm tall
const D500_BASE_Z = PHONE_TOP_Z + 0.007 - 0.025;    // [est] roof (71 mm) + ~14 mm standoff
// The phone's screen faces forward (people in the room see the operator) and its front (selfie)
// camera looks out. Sideways, that lens sits at one end of the phone, at mid-height. The phone
// leans back so the horizon falls two thirds of the way down the frame:
//   tan(tilt) = (1/3) · tan(vertical half-FOV),  vertical half-FOV from 68° HFOV at 16:10.
const PHONE_TILT_RAD = Math.atan(Math.tan(((SPEC.cameraHfovDeg / 2) * Math.PI) / 180) / SPEC.cameraAspect / 3); // ≈ 8.0°
export const LAYOUT = {
  phoneCentre: [PHONE_X, 0, (PHONE_BOTTOM_Z + PHONE_TOP_Z) / 2],
  phoneTiltRad: PHONE_TILT_RAD,                     // leaning back (top toward the rear)
  // Front camera: on the screen face, 8 mm in from the left end of the sideways phone [est]
  camera: [PHONE_X + SPEC.phone.sizeM[0] / 2, SPEC.phone.sizeM[2] / 2 - 0.008, (PHONE_BOTTOM_Z + PHONE_TOP_Z) / 2],
  cameraPitchUpRad: PHONE_TILT_RAD,
  // 8x8 breakout on the hood in front of the phone, centred, angled down at the floor ahead
  tof8x8: [PHONE_X + SPEC.phone.sizeM[0] / 2 + 0.006, 0, HOOD_TOP_Z + 0.008],
  tof8x8PitchDownRad: 0.21,
  d500Centre: [-0.012, 0, D500_BASE_Z + SPEC.d500.sizeM[2] / 2],
  d500ScanZ: D500_BASE_Z + 0.025,                   // [est] optical window in the rotating head
};
LAYOUT.tof8x8Z = LAYOUT.tof8x8[2];

/**
 * Mass breakdown (sprung). Boxes: centre [x, y, z] and full size [x, y, z] in metres.
 * The stock 141 g is split into what stays (frame, links, shell) and what was replaced
 * (stock brushed motor + 2-in-1 ESC, ~17 g) or is unsprung (axles + wheels, below).
 * The stock truck is bottom-heavy: the body is a thin hollow moulding (~4.5 g modelled), and
 * almost all of the truck's own mass is in the frame, skid, gearbox, battery, axles and wheels.
 */
export const COMPONENTS = [
  // name                                  kg     centre                 size                   tag
  { name: 'frame, links, skid, gearbox',  kg: 0.054, c: [0.000, 0, 0.024], s: [0.120, 0.035, 0.018] }, // [est] share of 141 g
  { name: 'body hood',                    kg: 0.0015, ...BODY.hood, hollow: true },  // [est] thin moulding
  { name: 'body cabin',                   kg: 0.003, ...BODY.cabin, hollow: true }, // [est] thin moulding
  { name: 'GOUPRC 1621 motor + alu trans', kg: 0.030, c: [0.008, 0, 0.032], s: [0.040, 0.026, 0.024] }, // [est]
  { name: 'GP-M32 30A ESC',               kg: 0.006, c: [-0.030, 0, 0.040], s: [0.025, 0.018, 0.008] }, // [est]
  { name: '2S LiPo',                      kg: 0.012, c: [0.000, 0, 0.036], s: [0.040, 0.020, 0.012] }, // [est] 160–300 mAh
  { name: 'XIAO ESP32-C6 + wiring',       kg: 0.006, c: [-0.050, 0, 0.050], s: [0.021, 0.018, 0.008] }, // [est]
  { name: '4× TOF400C (VL53L1X)',         kg: 0.006, c: [0.000, 0, 0.040], s: [0.150, 0.060, 0.010] }, // [est] one per side
  { name: 'VL53L5CX 8x8 breakout',        kg: 0.003, c: LAYOUT.tof8x8, s: [0.004, 0.020, 0.015] }, // [est]
  { name: 'phone cradle (printed)',       kg: 0.006, c: [PHONE_X, 0, PHONE_BOTTOM_Z - 0.002], s: [0.020, 0.060, 0.004] }, // [est]
  { name: 'lidar standoff (printed)',     kg: 0.005, c: [-0.012, 0, (SPEC.bodyHeightM + D500_BASE_Z) / 2], s: [0.040, 0.040, D500_BASE_Z - SPEC.bodyHeightM] }, // [est]
  // Phone sideways (landscape) at the windshield: 12.5 mm thick (x), 100 mm wide (y), 49 mm tall (z)
  { name: 'Bluefox NX1', kg: SPEC.phone.massKg, c: LAYOUT.phoneCentre, s: [SPEC.phone.sizeM[0], SPEC.phone.sizeM[2], SPEC.phone.sizeM[1]], tiltRad: PHONE_TILT_RAD },
  { name: 'LDROBOT D500', kg: SPEC.d500.massKg, c: LAYOUT.d500Centre, s: SPEC.d500.sizeM },
];

export const UNSPRUNG = {
  axleKg: 0.01375, // [est] each: housing, diff, shafts, links share, (front) knuckles
  wheelKg: 0.005,  // [est] each: plastic 0.7" wheel + tyre + foam (brass wheels: ~12 g)
};

/** Mass, centre of mass and diagonal inertia about the CoM of a list of boxes. */
export function massProperties(parts) {
  let m = 0;
  const c = [0, 0, 0];
  for (const p of parts) {
    m += p.kg;
    for (let k = 0; k < 3; k++) c[k] += p.kg * p.c[k];
  }
  for (let k = 0; k < 3; k++) c[k] /= m;
  const I = [0, 0, 0];
  for (const p of parts) {
    const [a, b, h] = p.s;
    // solid box: m(b²+h²)/12; thin-walled shell: roughly m(b²+h²)/6 (mass sits on the faces)
    const div = p.hollow ? 6 : 12;
    const own = [(b * b + h * h) / div, (a * a + h * h) / div, (a * a + b * b) / div];
    const d = [p.c[0] - c[0], p.c[1] - c[1], p.c[2] - c[2]];
    const par = [d[1] * d[1] + d[2] * d[2], d[0] * d[0] + d[2] * d[2], d[0] * d[0] + d[1] * d[1]];
    for (let k = 0; k < 3; k++) I[k] += p.kg * (own[k] + par[k]);
  }
  return { massKg: m, com: c, inertia: I };
}

/** Quantities derived from the spec, used by the physics model and the planner. */
export function derive(spec = SPEC) {
  const S = spec;
  const sprung = massProperties(COMPONENTS);
  const unsprungKg = 2 * UNSPRUNG.axleKg + 4 * UNSPRUNG.wheelKg;
  const wheelRadiusM = S.tyreDiameterM / 2;
  const trackM = S.widthM - S.tyreWidthM; // tyre centre to tyre centre
  // DC motor through the gearbox: motor constant (V·s/rad = N·m/A)
  const kt = 60 / (2 * Math.PI * S.motorKv);
  const N = S.finalDriveRatio;
  const wheelNoLoadRadS = S.batteryV / kt / N;
  const noLoadSpeedMs = wheelNoLoadRadS * wheelRadiusM;
  const totalKg = sprung.massKg + unsprungKg;
  const cgZ = (sprung.massKg * sprung.com[2] + unsprungKg * wheelRadiusM) / totalKg;
  return {
    sprung,
    unsprungKg,
    totalKg,
    cgZ,
    wheelRadiusM,
    trackM,
    halfTrackM: trackM / 2,
    halfWheelbaseM: S.wheelbaseM / 2,
    motorKt: kt,
    noLoadSpeedMs,
    // Total wheel torque (all four) the current limit allows, and the traction it can use
    stallWheelTorqueNm: S.drivetrainEfficiency * N * kt * S.currentLimitA,
    tractionWheelTorqueNm: totalKg * 9.81 * S.tyreFriction * wheelRadiusM,
    // Static rollover: tan(angle) = half track / CG height
    tipOverDeg: (Math.atan2(trackM / 2, cgZ) * 180) / Math.PI,
    minTurnRadiusM: S.wheelbaseM / Math.tan(S.maxSteerRad),
  };
}

export const DERIVED = derive();

/** Phone IMU position in the body frame [est]: mid-phone (NX1 IMU location not published). */
export const IMU_POS = LAYOUT.phoneCentre;
