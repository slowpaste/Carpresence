// Measures accepted paint against a held-out render of actual scene surfaces and RGB.
// The painter sees estimated SLAM poses and simulated range/camera data, never truth labels/depth.
const { chromium } = require('playwright');
const fs = require('node:fs');
(async () => {
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const oraclePose = process.argv.includes('--oracle-pose');
    const meshGeometry = process.argv.includes('--mesh-geometry');
    const realSensors = process.argv.includes('--real-sensors');
    const result = await page.evaluate(
      async ({ oraclePose, meshGeometry, realSensors }) => {
        const { SyntheticSCX30World, SIM_TRUTH_VERSION, CAM_FOV_H_DEG } = await import('/js/sim-world.js');
        const { MonocularIMUVSLAM } = await import('/js/vslam.js');
        const { SplatCapture, cameraPose, cameraIntrinsics } = await import('/js/splat-capture.js');
        const { setCameraCalOverride, simCameraCal, distortToPixel } = await import('/js/camera-model.js');
        const { perturbScans, reseed, realisticD500, rand } = await import('/js/bench-common.js');
        const { MotionHistory, prepareD500 } = await import('/js/lidar-prep.js');
        setCameraCalOverride(simCameraCal());
        reseed(20261123);
        const sim = new SyntheticSCX30World(),
          slam = new MonocularIMUVSLAM(),
          capture = new SplatCapture();
        if (meshGeometry) sim.sensorGeometry = 'mesh';
        slam.sensorConfig.nx1Camera = false;
        slam.sensorConfig.frontTof8x8 = true;
        slam.reset({ x: sim.vehicle.x, y: sim.vehicle.y, theta: sim.vehicle.theta });
        slam.colorCloud = capture;
        const image = document.createElement('canvas'),
          truth = document.createElement('canvas'),
          map = document.createElement('canvas');
        image.width = truth.width = 640;
        image.height = truth.height = 400;
        map.width = 800;
        map.height = 600;
        const ic = image.getContext('2d', { willReadFrequently: true }),
          tc = truth.getContext('2d', { willReadFrequently: true }),
          mc = map.getContext('2d');
        const K = {fx:320/Math.tan(CAM_FOV_H_DEG*Math.PI/360),fy:320/Math.tan(CAM_FOV_H_DEG*Math.PI/360),
            cx:319.5,cy:199.5,k1:0,k2:0,k3:0,p1:0,p2:0},
          events = [],
          paintTimes = [],
          depthErrors = [],
          colourErrors = [];
        const original = capture.points.add.bind(capture.points);
        capture.points.add = (anchor, lx, ly, z, r, g, b, w) => {
          events.push({ anchor, lx, ly, z, r, g, b });
          original(anchor, lx, ly, z, r, g, b, w);
        };
        let accepted = 0,
          visible = 0,
          offscreen = 0,
          samples = 0,
          poseError2 = 0,
          wp = 0;
        const { MAPPING_ROUTE: route } = await import('/js/bench-common.js');
        const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);
        const DT = realSensors ? 1 / 30 : 0.05,
          history = new MotionHistory(),
          poses = [];
        let nextLidar = 0,
          nextDepth = 0,
          nextPerimeter = 0;
        for (let frame = 0; frame < Math.round(50 / DT); frame++) {
          const t = frame * DT,
            v = sim.vehicle,
            [gx, gy] = route[Math.min(wp, route.length - 1)];
          if (Math.hypot(gx - v.x, gy - v.y) < 0.18 && wp < route.length - 1) wp++;
          const turn = Math.atan2(
            Math.sin(Math.atan2(gy - v.y, gx - v.x) - v.theta),
            Math.cos(Math.atan2(gy - v.y, gx - v.x) - v.theta),
          );
          const step = sim.step(1500 + 0.65 * 225, 1500 + Math.max(-1, Math.min(1, -turn * 1.8)) * 350, DT, {
            crawlMode: true,
          });
          let d500Scan = null,
            d500Partial = false;
          if (realSensors) {
            poses.push({ t, x: v.x, y: v.y, z: v.z, theta: v.theta, pitch: v.pitch, roll: v.roll, R: v.R?.slice() });
            while (poses.length > 2 && t - poses[0].t > 0.5) poses.shift();
            if (t >= nextLidar) {
              nextLidar += 0.1;
              d500Scan = realisticD500(sim, poses, t, { n: 450, rand });
            }
          } else d500Scan = frame % 2 === 0 ? sim.sampleD500Lidar360(90) : null;
          const tofZones = t >= nextDepth ? sim.sampleToFGrid8x8() : null;
          if (tofZones) nextDepth += 0.2;
          const perimeterToF = !realSensors || t >= nextPerimeter ? sim.samplePerimeterToF3() : null;
          if (perimeterToF) nextPerimeter += 0.05;
          perturbScans(d500Scan, perimeterToF, tofZones, true);
          if (realSensors && d500Scan) {
            const prep = prepareD500(d500Scan, history, { tScan: d500Scan.t, tRef: t, typicalCount: d500Scan.count });
            d500Scan = prep.rays;
            d500Partial = prep.partial;
          }
          slam.processFrame(image, step.imu, { v: step.vehicle.v * 1.12, omega: step.vehicle.omega }, DT, {
            d500Scan,
            d500Partial,
            tofZones,
            perimeterToF,
          });
          history.push(t, step.imu.gyro.z, slam.pose.v);
          poseError2 += (slam.pose.x - v.x) ** 2 + (slam.pose.y - v.y) ** 2;
          samples++;
          if (frame % (realSensors ? 3 : 2)) continue;
          sim.renderOnboardCamera(ic, 640, 400);
          events.length = 0;
          let paintingState = slam;
          if (oraclePose) {
            // Diagnostic positive control only: remove pose/attitude error to measure sensor/render mismatch.
            const neutral = { x: 0, y: 0, z: 0, pitchUpRad: 0, yawRad: 0, rollRad: 0 };
            const old = cameraPose(slam.pose, slam.attitude, neutral),
              actual = cameraPose(v, { pitch: v.pitch, roll: v.roll }, neutral),
              scan = [];
            for (let i = 0; i < slam.lastScanWorld.length; i += 5) {
              const d = slam.lastScanWorld.slice(i, i + 3).map((x, k) => x - old.C[k]);
              const x = dot(d, old.fwd),
                y = -dot(d, old.right),
                z = -dot(d, old.down);
              scan.push(
                ...actual.C.map((a, k) => a + x * actual.fwd[k] - y * actual.right[k] - z * actual.down[k]),
                slam.lastScanWorld[i + 3],
                slam.lastScanWorld[i + 4],
              );
            }
            paintingState = Object.create(slam);
            paintingState.pose = { ...v };
            paintingState.attitude = { pitch: v.pitch, roll: v.roll };
            paintingState.lastScanWorld = scan;
          }
          const start = performance.now();
          capture.update(image, paintingState, { t, frameId: frame, scanFresh: true });
          paintTimes.push(performance.now() - start);
          const rgb = ic.getImageData(0, 0, 640, 400).data;
          // Ground-truth render occurs only after all paint decisions for this image.
          sim.renderOnboardCamera(tc, 640, 400, { groundTruth: true });
          const labels = tc.getImageData(0, 0, 640, 400).data;
          const camera = cameraPose(v, { pitch: v.pitch, roll: v.roll });
          for (const e of events) {
            accepted++;
            const a = capture._anchors[e.anchor].pose,
              c = Math.cos(a.theta),
              s = Math.sin(a.theta);
            const p = [a.x + e.lx * c - e.ly * s, a.y + e.lx * s + e.ly * c, e.z],
              d = p.map((x, k) => x - camera.C[k]),
              z = dot(d, camera.fwd);
            const uv = distortToPixel(dot(d, camera.right) / z, dot(d, camera.down) / z, K),
              u = Math.round(uv[0]),
              vv = Math.round(uv[1]);
            if (z <= 0 || u < 1 || u >= 639 || vv < 1 || vv >= 399) {
              offscreen++;
              continue;
            }
            const i = (vv * 640 + u) * 4,
              depth = (labels[i + 1] * 256 + labels[i + 2]) / 1000;
            if (labels[i] > 5 && labels[i] < 250) continue;
            const error = Math.abs(z - depth);
            depthErrors.push(error);
            if (error <= 0.04 + 0.02 * z) {
              visible++;
              colourErrors.push((Math.abs(e.r - rgb[i]) + Math.abs(e.g - rgb[i + 1]) + Math.abs(e.b - rgb[i + 2])) / 3);
            }
          }
          if (frame % 100 === 0) await new Promise((r) => setTimeout(r, 0));
        }
        const quantile = (a, p) =>
          a.slice().sort((a, b) => a - b)[Math.min(a.length - 1, Math.floor(a.length * p))] || 0;
        const average = (a) => a.reduce((s, x) => s + x, 0) / Math.max(1, a.length);
        const renderTimes = {};
        const shots = {};
        slam.setMap3DMode(true);
        slam.setMapViewMode('manual');
        for (const enabled of [false, true]) {
          const times = [];
          for (let i = 0; i < 35; i++) {
            const start = performance.now();
            slam.renderTopDownMap(mc, 800, 600, { layers: { camColour: enabled, scan: false, trajectory: true } });
            if (i > 4) times.push(performance.now() - start);
          }
          const key = enabled ? 'painted' : 'height';
          renderTimes[key] = { meanMs: average(times), p95Ms: quantile(times, 0.95) };
          shots[key] = map.toDataURL('image/png');
        }
        return {
          truthVersion: SIM_TRUTH_VERSION,
          scoringVersion: 'pixel-centres-v3',
          oraclePose,
          meshGeometry,
          realSensors,
          accepted,
          visible,
          visibilityPrecision: visible / Math.max(1, accepted - offscreen),
          offscreen,
          paintedCells: capture.points.n,
          floorCells: capture.summary().floorCells,
          poseRmseCm: 100 * Math.sqrt(poseError2 / samples),
          depthMedianCm: 100 * quantile(depthErrors, 0.5),
          colourMeanAbsoluteError: average(colourErrors),
          colourP95Error: quantile(colourErrors, 0.95),
          painting: { meanMs: average(paintTimes), p95Ms: quantile(paintTimes, 0.95) },
          renderTimes,
          shots,
        };
      },
      { oraclePose, meshGeometry, realSensors },
    );
    const suffix = (oraclePose ? '-oracle' : '') + (meshGeometry ? '-mesh' : '') + (realSensors ? '-real-sensors' : '');
    fs.mkdirSync('runs', { recursive: true });
    for (const [name, url] of Object.entries(result.shots))
      fs.writeFileSync(`runs/painting-quality${suffix}-${name}.png`, Buffer.from(url.split(',')[1], 'base64'));
    delete result.shots;
    fs.writeFileSync(`runs/painting-quality${suffix}.json`, JSON.stringify(result, null, 2));
    console.log(JSON.stringify(result, null, 2));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
