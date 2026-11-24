/**
 * The truck as built: Axial SCX30 + GOUPRC 1621 5000KV brushless + GP-M32 ESC + Bluefox NX1 +
 * LDROBOT D500 + VL53L7CX 8x8 + 3× TOF400C + XIAO ESP32-C6. Pure data + derived quantities,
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
  cameraHfovDeg: 54,        // [est] NX1 main camera across its short side (the phone lies along the truck)
  tof8FovDeg: 60,          // VL53L7CX square FoV used by the firmware; live packets override it
  cameraAspect: 1.6,        // operator video frame (640 × 400)
  d500: { massKg: 0.045, sizeM: [0.054, 0.046, 0.035] },   // [pub] LDROBOT D500 / STL-19P: 54 × 46.3 × 35 mm, 45 g
};

// Body moulding (SUV-style, Bronco/JLU-like) within the published 162 × 72 × 71 mm. [est] split:
// a low hood over the front axle, the cabin behind the windshield line, both hollow shells whose
// lower edge clears the 35 mm tyres.
const BODY_BOTTOM_Z = 0.040;                       // [est] fender line, clears the tyres at full bump
const HOOD_TOP_Z = 0.054;                           // [est] hood / cowl
const WINDSHIELD_X = 0.030;                         // [est] cabin front
// The body's tail ends ~1 cm short of the 162 mm overall length: the rear ToF sits on the spare-tyre
// holder (in place of the spare) and sticks out past it [measured]. lengthM stays the overall length.
export const BODY_REAR_X = -SPEC.lengthM / 2 + 0.010;
const BOX = (x0, x1, z0, z1, w = SPEC.widthM - 0.002) => ({ c: [(x0 + x1) / 2, 0, (z0 + z1) / 2], s: [x1 - x0, w, z1 - z0] });
export const BODY = {
  hood: BOX(WINDSHIELD_X, SPEC.lengthM / 2, BODY_BOTTOM_Z, HOOD_TOP_Z),
  cabin: BOX(BODY_REAR_X, WINDSHIELD_X, BODY_BOTTOM_Z, SPEC.bodyHeightM),
};

// Mount layout (body frame, metres). The phone lies flat on the cabin roof, screen up, its top
// end overhanging the windshield so the main (rear) camera looks straight down at a small 45°
// mirror on the hood, which shows it the view ahead. The D500 sits directly on the rear half of
// the phone (the screen's bottom half), so its scan plane is just above the phone.
const ROOF_Z = SPEC.bodyHeightM;
const PHONE_FRONT_X = WINDSHIELD_X + 0.022;           // [est] overhang that puts the lens over the hood
const PHONE_X = PHONE_FRONT_X - SPEC.phone.sizeM[2] / 2;
const PHONE_TOP_Z = ROOF_Z + SPEC.phone.sizeM[0];   // flat: 12.5 mm thick
const LENS_X = PHONE_FRONT_X - 0.010;               // [est] main camera 10 mm in from the top end
const MIRROR_Z = HOOD_TOP_Z + 0.006;                // [est] mirror centre on the hood, under the lens
const D500_BASE_Z = PHONE_TOP_Z;
const PHONE_TILT_RAD = 0;
export const LAYOUT = {
  phoneCentre: [PHONE_X, 0, ROOF_Z + SPEC.phone.sizeM[0] / 2],
  phoneTiltRad: PHONE_TILT_RAD,
  lens: [LENS_X, 0, ROOF_Z],                        // looking down
  mirror: [LENS_X, 0, MIRROR_Z],
  // Driving camera: a camera module on a ribbon cable pointing straight ahead (no hood mirror any
  // more). Position and angles are estimates until calibrate.html measures them (camera-model.js
  // uses CAMERA_CAL below, or a calibration saved in the browser, before these)
  camera: [0.029, 0, 0.070],                        // [est] ~1" behind the front axle, 2.75" up
  cameraPitchUpRad: 0,
  // VL53L7CX 8x8 on the hood front, centred. Height and tilt from the cockpit's floor calibration
  // on the truck (2026-11-23: 44 mm + 9 mm trim, pitch trim -6.9°), so the alignment trims are 0
  tof8x8: [0.079, 0, 0.053],
  tof8x8PitchDownRad: (6.9 * Math.PI) / 180,
  d500Centre: [-0.029, 0, 0.1025],                  // [measured] ~0.9" ahead of the rear axle; top 4.75" up
  d500ScanZ: 0.110,                                 // [est] optical window, ~10 mm under the top
  // Perimeter ToFs [measured with a ruler, 2026-11-21]: x forward / y left from the wheelbase
  // midpoint, z = lens height, yawRad = where it points (CCW from straight ahead). Sides: 1.75"
  // behind the front tyre's contact, 3" apart, turned 30° forward from straight out; rear 3.1"
  // behind the midpoint. All eyeballed level. The front one (D8) was replaced by the 8x8.
  tofs: {
    left: { x: 0.005, y: 0.038, z: 0.038, yawRad: (60 * Math.PI) / 180 },
    right: { x: 0.005, y: -0.038, z: 0.038, yawRad: (-60 * Math.PI) / 180 },
    rear: { x: -0.079, y: 0, z: 0.038, yawRad: Math.PI },
  },
};

// Camera calibration from calibrate.html ("Copy for vehicle-spec.js"): intrinsics at the stream's
// frame size, OpenCV distortion and the measured mount. null = use the estimates above.
// Measured 2026-11-23 with calibrate.html on the truck (copied from the phone, where it was saved):
// ~50° across, the camera rolled ~1.7° and turned ~1.4° left, about level (remounted since the
// 2026-11-21 calibration: rolled ~6°, pitched ~4° down). Lens position x / z: the estimates above.
export const CAMERA_CAL = {
  "source": "calibrate.html 2026-11-23",
  "w": 640,
  "h": 400,
  "K": {
    "fx": 683.292,
    "fy": 683.979,
    "cx": 323.196,
    "cy": 219.209
  },
  "dist": {
    "k1": 0.22055,
    "k2": -0.651167,
    "k3": 0,
    "p1": 0.00865627,
    "p2": 0.00215126
  },
  "mount": {
    "x": 0.029,
    "y": -0.002,
    "z": 0.07,
    "pitchUpRad": -0.00198515,
    "rollRad": 0.0295475,
    "yawRad": 0.024131
  }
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
  { name: '3× TOF400C (VL53L1X)',         kg: 0.0045, c: [-0.020, 0, 0.039], s: [0.090, 0.080, 0.010] }, // [est] left, right, rear
  { name: 'VL53L7CX 8x8 breakout',        kg: 0.003, c: LAYOUT.tof8x8, s: [0.004, 0.020, 0.015] }, // [est]
  { name: 'hood mirror + bracket',        kg: 0.002, c: LAYOUT.mirror, s: [0.014, 0.016, 0.010] }, // [est]
  // Phone flat on the roof: 100 mm long (x), 49 mm wide (y), 12.5 mm thick (z)
  { name: 'Bluefox NX1', kg: SPEC.phone.massKg, c: LAYOUT.phoneCentre, s: [SPEC.phone.sizeM[2], SPEC.phone.sizeM[1], SPEC.phone.sizeM[0]] },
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
