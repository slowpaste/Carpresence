// Normal runs receive ordinary camera/range/IMU input. Oracle tilt is explicitly diagnostic.
// Legacy replay deliberately presents each decoded image as a new image on every control tick.
const { chromium } = require('playwright');
const fs = require('node:fs');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const result = await page.evaluate(async () => {
      const { SyntheticSCX30World, CAM_HEIGHT, CAM_PITCH_DOWN, CAM_OFFSET_Y, CAM_FOV_H_DEG } = await import(
        '/js/sim-world.js'
      );
      const { LAYOUT } = await import('/js/vehicle-spec.js');
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const { SimSensorStream } = await import('/js/sim-sensors.js');
      const { MAPPING_ROUTE } = await import('/js/bench-common.js');
      const { setCameraCalOverride, simCameraCal, CAMERA_MODEL_VERSION } = await import('/js/camera-model.js');
      setCameraCalOverride(simCameraCal());
      const results = [];
      for (const [mode, hz, projection, fusion = 'confidence'] of [
        ['legacy', 30, 'fixed'],
        ['fresh', 30, 'fixed'],
        ['fresh', 30, 'calibrated'],
        ['fresh', 30, 'calibrated', 'legacy-median'],
        ['fresh', 30, 'calibrated-oracle-tilt'],
        ['fresh', 60, 'calibrated'],
      ]) {
        const sim = new SyntheticSCX30World(),
          s = new MonocularIMUVSLAM(),
          sensors = new SimSensorStream(sim);
        sim.sensorGeometry = 'mesh';
        s.sensorConfig.nx1Camera = true;
        s.sensorConfig.frontTof8x8 = false;
        s.sensorConfig.tof400c3x = false;
        s.reset({ x: sim.vehicle.x, y: sim.vehicle.y, theta: sim.vehicle.theta });
        if (fusion === 'legacy-median') {
          // Exact former fusion rule, benchmark only; all other inputs are identical.
          s._estimateVisualVelocity = samples => {
            const velocities = samples.map(s => s.velocity).sort((a,b) => a-b);
            return { accepted: velocities.length >= 4, inliers: velocities.length,
              reason: velocities.length >= 4 ? 'accepted' : 'few-tracks',
              velocity: velocities[velocities.length >> 1], measurementVariance: .035 };
          };
        }
        if (projection === 'calibrated-oracle-tilt') {
          // Scorer-only diagnostic: isolate attitude-estimation error. Never a production input.
          const take = s.visualFrames.take.bind(s.visualFrames);
          s.visualFrames.take = (...args) => {
            args[6] = { pitch: sim.vehicle.pitch, roll: sim.vehicle.roll };
            return take(...args);
          };
        }
        if (projection === 'fixed') {
          // Previous fixed-pinhole projection, retained only as a paired benchmark control.
          s.fx = s.w / 2 / Math.tan((CAM_FOV_H_DEG * Math.PI) / 360);
          s.fy = s.fx;
          s.cx = s.w / 2;
          s.cy = s.h / 2;
          s._projectPixelToGround = (u, v) => {
            const x = (u - s.cx) / s.fx,
              y = (v - s.cy) / s.fy,
              c = Math.cos(CAM_PITCH_DOWN),
              ss = Math.sin(CAM_PITCH_DOWN);
            const up = -ss - y * c,
              forward = c - y * ss;
            if (up >= -0.045) return null;
            const t = CAM_HEIGHT / -up,
              fwd = t * forward,
              left = -t * x;
            return fwd < 0.08 || fwd > 2.6 ? null : { fwd: LAYOUT.camera[0] + fwd, left: CAM_OFFSET_Y + left };
          };
        }
        const source = document.createElement('canvas'),
          image = document.createElement('canvas');
        source.width = image.width = 320;
        source.height = image.height = 200;
        const render = source.getContext('2d', { willReadFrequently: true }),
          copy = image.getContext('2d');
        const queue = [],
          seen = new Set();
        let nextCamera = 0,
          seq = 0,
          wp = 0,
          latest = null,
          error2 = 0,
          vError2 = 0,
          steps = 0,
          visualCorrections = 0;
        const motionDecisions = {};
        const dt = 1 / hz,
          times = [];
        for (let i = 0; i < 20 * hz; i++) {
          const t = i * dt,
            v = sim.vehicle,
            [gx, gy] = MAPPING_ROUTE[Math.min(wp, MAPPING_ROUTE.length - 1)];
          if (Math.hypot(gx - v.x, gy - v.y) < 0.18) wp++;
          const turn = Math.atan2(
            Math.sin(Math.atan2(gy - v.y, gx - v.x) - v.theta),
            Math.cos(Math.atan2(gy - v.y, gx - v.x) - v.theta),
          );
          const step = sim.step(1500 + 0.65 * 225, 1500 + Math.max(-1, Math.min(1, -turn * 1.8)) * 350, dt, {
            crawlMode: true,
          });
          if (t + 1e-8 >= nextCamera) {
            nextCamera += 1 / 15;
            seq++;
            if (seq % 17 !== 0 && !(t >= 7 && t < 8)) {
              sim.renderOnboardCamera(render, 320, 200);
              queue.push({
                at: t + 0.05 + (seq % 3) * 0.008,
                seq,
                timeMs: step.imu.t * 1000,
                rgb: render.getImageData(0, 0, 320, 200),
              });
            }
          }
          while (queue.length && queue[0].at <= t) {
            latest = queue.shift();
            copy.putImageData(latest.rgb, 0, 0);
          }
          if (latest) seen.add(latest.seq);
          const range = sensors.sample(t, s.sensorConfig),
            start = performance.now();
          s.processFrame(
            latest ? image : null,
            step.imu,
            { v: v.v * 1.12, omega: v.omega },
            dt,
            range,
            mode === 'fresh' && latest
              ? { id: latest.seq, clock: 'sensor', timeMs: latest.timeMs, ageMs: step.imu.t * 1000 - latest.timeMs }
              : null,
          );
          times.push(performance.now() - start);
          sensors.observe(t, step.imu.gyro.z, s.pose.v);
          error2 += (s.pose.x - v.x) ** 2 + (s.pose.y - v.y) ** 2;
          vError2 += (s.pose.v - v.v) ** 2;
          steps++;
          if (s.inlierFlowCount >= 4) visualCorrections++;
          if (s._cameraFresh) {
            const reason = s.visualMotion?.reason || 'missing';
            motionDecisions[reason] = (motionDecisions[reason] || 0) + 1;
          }
          if (i % 90 === 0) await new Promise((r) => setTimeout(r, 0));
        }
        times.sort((a, b) => a - b);
        results.push({
          mode,
          projection,
          fusion,
          controlHz: hz,
          cameraHz: 15,
          uniqueObservedImages: seen.size,
          visual: { ...s.visualFrames.stats },
          visualCorrections,
          motionDecisions,
          poseRmseCm: 100 * Math.sqrt(error2 / steps),
          velocityRmseCms: 100 * Math.sqrt(vError2 / steps),
          processMeanMs: times.reduce((a, b) => a + b, 0) / times.length,
          processP95Ms: times[Math.floor(times.length * 0.95)],
          range: sensors.stats,
          mapped: s.rangeStats,
        });
        sim.gl?.getExtension('WEBGL_lose_context')?.loseContext();
      }
      return {
        cameraModelVersion: CAMERA_MODEL_VERSION,
        note: '15 Hz rendered camera; 50–66 ms delay, dropped frames and a one-second outage. Same 30 Hz trajectory for paired modes; 60 Hz is a cadence sensitivity check. Camera VO is enabled; lidar only for measured range. Oracle tilt injects known attitude for diagnosis only, never production.',
        results,
      };
    });
    fs.mkdirSync('runs', { recursive: true });
    fs.writeFileSync('runs/camera-cadence.json', JSON.stringify(result, null, 2));
    for (const r of result.results.filter((r) => r.mode === 'fresh')) {
      assert.equal(r.visual.frames, r.uniqueObservedImages, 'each observed camera image is processed exactly once');
      assert(r.visual.reseeded >= 2, 'the outage must reseed rather than become a huge motion');
      assert.equal(Object.values(r.motionDecisions).reduce((a,b) => a+b, 0), r.visual.frames,
        'each fresh observation has one confidence decision');
    }
    const paired = result.results.filter(r => r.mode === 'fresh' && r.controlHz === 30 && r.projection === 'calibrated');
    const confidence = paired.find(r => r.fusion === 'confidence'), baseline = paired.find(r => r.fusion === 'legacy-median');
    assert(confidence.visualCorrections > 100, 'confidence must retain useful visual observations');
    assert(confidence.velocityRmseCms < baseline.velocityRmseCms * .8, 'paired replay must improve velocity accuracy');
    assert(confidence.poseRmseCm < baseline.poseRmseCm + .2, 'velocity gains must preserve paired position accuracy');
    console.log(JSON.stringify(result, null, 2));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
