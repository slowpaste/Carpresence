// Known physical points projected with independent matrices and lens equations.
const { chromium } = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({ channel: 'chrome', headless: true });
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const result = await page.evaluate(async () => {
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const { setCameraCalOverride, cameraPose: sharedPose } = await import('/js/camera-model.js');
      const { cameraPose: capturePose } = await import('/js/splat-capture.js');
      const cal = {
        w: 640,
        h: 400,
        K: { fx: 500, fy: 510, cx: 321, cy: 198 },
        dist: { k1: -0.08, k2: 0.01, k3: 0, p1: 0.001, p2: -0.002 },
        mount: { x: 0.07, y: 0.015, z: 0.18, pitchUpRad: -0.14, rollRad: 0.05, yawRad: 0.08 },
      };
      setCameraCalOverride(cal);
      const s = new MonocularIMUVSLAM();
      const mul = (a, b) => a.map((row) => b[0].map((_, j) => row.reduce((sum, v, k) => sum + v * b[k][j], 0)));
      const vec = (a, v) => a.map((row) => row.reduce((sum, x, i) => sum + x * v[i], 0));
      const rx = (a) => [
        [1, 0, 0],
        [0, Math.cos(a), -Math.sin(a)],
        [0, Math.sin(a), Math.cos(a)],
      ];
      const rp = (a) => [
        [Math.cos(a), 0, -Math.sin(a)],
        [0, 1, 0],
        [Math.sin(a), 0, Math.cos(a)],
      ];
      const rz = (a) => [
        [Math.cos(a), -Math.sin(a), 0],
        [Math.sin(a), Math.cos(a), 0],
        [0, 0, 1],
      ];
      const project = (point, att) => {
        const body = mul(rp(att.pitch), rx(att.roll)),
          mount = mul(mul(rz(cal.mount.yawRad), rp(cal.mount.pitchUpRad)), rx(cal.mount.rollRad));
        const axes = mul(body, mount),
          center = vec(body, [cal.mount.x, cal.mount.y, cal.mount.z]),
          d = point.map((x, i) => x - center[i]);
        const z = d.reduce((v, x, i) => v + x * axes[i][0], 0),
          x = -d.reduce((v, x, i) => v + x * axes[i][1], 0) / z,
          y = -d.reduce((v, x, i) => v + x * axes[i][2], 0) / z;
        const r2 = x * x + y * y,
          rad = 1 + cal.dist.k1 * r2 + cal.dist.k2 * r2 * r2;
        const xd = x * rad + 2 * cal.dist.p1 * x * y + cal.dist.p2 * (r2 + 2 * x * x);
        const yd = y * rad + cal.dist.p1 * (r2 + 2 * y * y) + 2 * cal.dist.p2 * x * y;
        return { u: ((cal.K.cx + cal.K.fx * xd + .5) * 160) / cal.w-.5,
          v: ((cal.K.cy + cal.K.fy * yd + .5) * 120) / cal.h-.5 };
      };
      const landmarks = [
        [0.45, -0.12, 0],
        [0.6, 0.1, 0],
        [0.85, -0.15, 0],
        [1.1, 0.12, 0],
        [1.4, 0, 0],
      ];
      let maxGroundError = 0,
        maxPixelError = 0,
        maxMotionError = 0;
      for (const att of [
        { pitch: 0, roll: 0 },
        { pitch: 0.11, roll: -0.07 },
        { pitch: -0.1, roll: 0.09 },
      ]) {
        Object.assign(s.attitude, att);
        s._imageCamera = null;
        for (const p of landmarks) {
          const uv = project(p, att),
            g = s._projectPixelToGround(uv.u, uv.v),
            pixel = s._projectLocal3DToPixel(...p);
          if (!g || !pixel) throw Error('known visible ground point was rejected');
          maxGroundError = Math.max(maxGroundError, Math.hypot(g.fwd - p[0], g.left - p[1]));
          maxPixelError = Math.max(maxPixelError, Math.hypot(pixel.u - uv.u, pixel.v - uv.v));
        }
      }
      const previousAttitude = { pitch: -0.1, roll: 0.08 },
        attitude = { pitch: 0.13, roll: -0.1 };
      const tracks = (dx, dy, yaw) =>
        landmarks.map((p, i) => {
          const q = [
            Math.cos(yaw) * (p[0] - dx) + Math.sin(yaw) * (p[1] - dy),
            -Math.sin(yaw) * (p[0] - dx) + Math.cos(yaw) * (p[1] - dy),
            0,
          ];
          const a = project(p, previousAttitude),
            b = project(q, attitude);
          const g0 = s._projectPixelToGround(a.u, a.v, s._cameraAt(previousAttitude)),
            g1 = s._projectPixelToGround(b.u, b.v, s._cameraAt(attitude));
          const inferred = [
            Math.cos(yaw) * g0.fwd + Math.sin(yaw) * g0.left - g1.fwd,
            -Math.sin(yaw) * g0.fwd + Math.cos(yaw) * g0.left - g1.left,
          ];
          const expected = [Math.cos(yaw) * dx + Math.sin(yaw) * dy, -Math.sin(yaw) * dx + Math.cos(yaw) * dy];
          maxMotionError = Math.max(maxMotionError, Math.hypot(inferred[0] - expected[0], inferred[1] - expected[1]));
          return { id: i, prevX: a.u, prevY: a.v, x: b.u, y: b.v, dx: b.u - a.u, dy: b.v - a.v };
        });
      tracks(0, 0, 0.08);
      Object.assign(s.attitude, attitude);
      s.pose.v = 0.15;
      s._updateVIO(
        tracks(0.015, 0, 0),
        { gyro: { z: 0 }, accel: { x: 9.81 * Math.sin(attitude.pitch), y: 0, z: 9.81 } },
        { v: 0.15, omega: 0 },
        1 / 30,
        { dt: 0.1, yaw: 0, previousAttitude, attitude },
      );
      const translatedVelocity = s.pose.v;
      s.pose.v = 0;
      s._updateVIO(
        tracks(0, 0, 0),
        { gyro: { z: 0 }, accel: { x: 9.81 * Math.sin(attitude.pitch), y: 0, z: 9.81 } },
        { v: 0, omega: 0 },
        1 / 30,
        { dt: 0.1, yaw: 0, previousAttitude, attitude },
      );
      s.projectToFZones([{ row: 3, col: 3, distM: 0.5 }], 0, 0);
      const tof = s.projectedTofZones[0],
        expected = project([tof.fwd, tof.left, tof.worldZ], { pitch: 0, roll: 0 });
      const intrinsics = [s.fx, s.fy, s.cx, s.cy];
      const canvas = document.createElement('canvas');
      canvas.width = 640;
      canvas.height = 400;
      const ctx = canvas.getContext('2d');
      ctx.fillStyle = 'white';
      ctx.fillRect(0, 0, 640, 400);
      ctx.fillStyle = 'black';
      for (let y = 20; y < 400; y += 40) for (let x = 20; x < 640; x += 40) ctx.fillRect(x, y, 20, 20);
      const input = (i) =>
        s.processFrame(
          canvas,
          { t: 100 + i / 30, gyro: { z: 0 }, accel: { x: 0, y: 0, z: 9.81 } },
          { v: 0, omega: 0 },
          1 / 30,
          null,
          { id: i, clock: 'sensor', timeMs: (100 + i / 30) * 1000, ageMs: 0 },
        );
      input(0);
      input(1);
      const trackedBeforeChange = s.trackedCount;
      setCameraCalOverride({ ...cal, K: { ...cal.K, fx: 600 } });
      s.projectToFZones(null);
      input(2);
      const calibrationReseed = trackedBeforeChange > 0 && s.trackedCount === 0 && s.fx === 150;
      return {
        maxGroundError,
        maxPixelError,
        maxMotionError,
        translatedVelocity,
        tiltOnlyVelocity: s.pose.v,
        tofPixelError: Math.hypot(tof.uNorm * s.w-.5 - expected.u, tof.vNorm * s.h-.5 - expected.v),
        intrinsics,
        calibrationReseed,
        sharedImplementation: sharedPose === capturePose,
      };
    });
    assert(
      result.maxGroundError < 1e-5 && result.maxPixelError < 1e-7 && result.maxMotionError < 1e-5,
      JSON.stringify(result),
    );
    assert(
      Math.abs(result.translatedVelocity - 0.15) < 1e-5 && Math.abs(result.tiltOnlyVelocity) < 1e-5,
      JSON.stringify(result),
    );
    assert(result.tofPixelError < 1e-6 && result.sharedImplementation, JSON.stringify(result));
    assert(result.calibrationReseed, 'a changed calibration must not mix old and new feature geometry');
    assert.deepEqual(result.intrinsics, [125, 153, 79.875, 59.05]);
    console.log(
      'PASS calibrated VO: non-square resize, distortion, mount/body rotations, translation/tilt separation and ToF overlay',
      JSON.stringify(result),
    );
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
