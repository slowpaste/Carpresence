// Experimental ground-homography classifier, evaluated against renderer-only semantic/depth truth.
// Uses the existing 160x120 KLT tracks and known camera motion, not truth labels, for inference.
// Not enabled in the production painter. Run after starting server.py.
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
      const { SyntheticSCX30World } = await import('/js/sim-world.js');
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const { GroundFlowEvidence } = await import('/js/ground-flow-evidence.js');
      const { cameraPose, cameraIntrinsics } = await import('/js/splat-capture.js');
      const { setCameraCalOverride, simCameraCal, pixelToNormalised, distortToPixel } = await import(
        '/js/camera-model.js'
      );
      setCameraCalOverride(simCameraCal());
      const sim = new SyntheticSCX30World(),
        W = 640,
        H = 400;
      if (!sim.gl) throw Error('Simulator WebGL2 unavailable');
      const colour = document.createElement('canvas'),
        truth = document.createElement('canvas'),
        reference = document.createElement('canvas');
      colour.width = truth.width = reference.width = W;
      colour.height = truth.height = reference.height = H;
      const cc = colour.getContext('2d', { willReadFrequently: true }),
        tc = truth.getContext('2d', { willReadFrequently: true }),
        rc = reference.getContext('2d', { willReadFrequently: true });
      const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);
      const project = (p, c, K) => {
        const d = p.map((x, i) => x - c.C[i]),
          z = dot(d, c.fwd);
        return z > 0.04 ? distortToPixel(dot(d, c.right) / z, dot(d, c.down) / z, K) : null;
      };
      const groundPoint = (u, v, c, K) => {
        const [x, y] = pixelToNormalised(u, v, K),
          ray = c.fwd.map((f, i) => f + x * c.right[i] + y * c.down[i]);
        if (ray[2] >= -0.02) return null;
        const t = -c.C[2] / ray[2];
        if (t < 0.08 || t > 1.4) return null;
        return c.C.map((p, i) => p + t * ray[i]);
      };
      const scenarios = [
        { name: 'forward', x: -1.18, y: -1.05, theta: 0.58, step: 0.025, turn: 0 },
        { name: 'past-low-rock', x: -0.9, y: -0.45, theta: 0.15, step: 0.025, turn: 0 },
        { name: 'sideways', x: -0.8, y: 0.05, theta: 0, step: 0, side: 0.025, turn: 0 },
        { name: 'turn-only', x: -1.18, y: -1.05, theta: 0.58, step: 0, turn: 0.025 },
      ];
      const results = [];
      for (const scenario of scenarios) {
        const slam = new MonocularIMUVSLAM(),
          K = cameraIntrinsics(slam.w, slam.h);
        const evidence = new GroundFlowEvidence(K);
        const m = {
          name: scenario.name,
          trackedFloor: 0,
          trackedObjects: 0,
          acceptedFloor: 0,
          acceptedObjects: 0,
          acceptedUnknown: 0,
          rejectedMotion: 0,
          accepted: 0,
          colourMAE: 0,
          depthErrorM: 0,
          floorReferenceMAE: 0,
          referenceControl: { samples: 0, colourMAE: 0 },
          multiFrame: {
            acceptedFloor: 0,
            acceptedObjects: 0,
            acceptedUnknown: 0,
            accepted: 0,
            depthErrorM: 0,
            floorReferenceMAE: 0,
          },
        };
        let previous = null,
          previousImage = null;
        for (let frame = 0; frame < 28; frame++) {
          Object.assign(sim.vehicle, {
            x:
              scenario.x +
              frame * (scenario.step * Math.cos(scenario.theta) - (scenario.side || 0) * Math.sin(scenario.theta)),
            y:
              scenario.y +
              frame * (scenario.step * Math.sin(scenario.theta) + (scenario.side || 0) * Math.cos(scenario.theta)),
            theta: scenario.theta + frame * scenario.turn,
            z: 0,
            pitch: 0,
            roll: 0,
          });
          const camera = cameraPose(sim.vehicle, { pitch: 0, roll: 0 });
          sim.renderOnboardCamera(cc, W, H);
          const currentImage = cc.getImageData(0, 0, W, H).data;
          slam._scratchCtx.drawImage(colour, 0, 0, slam.w, slam.h);
          slam._extractGrayAndGradients(slam._scratchCtx.getImageData(0, 0, slam.w, slam.h).data);
          const tracks = slam._trackAndDetectFeatures();
          // All inference happens before obtaining the independent semantic/depth render.
          const floorEvidence = evidence.update(slam.features, camera);
          m.evidenceDecisions ||= {};
          for (const [key, value] of Object.entries(evidence.stats)) m.evidenceDecisions[key] = (m.evidenceDecisions[key] || 0) + value;
          const singleEvidence = [];
          if (previous)
            for (const f of tracks) {
              const translation = Math.hypot(...camera.C.map((x, k) => x - previous.C[k]));
              if (translation < 0.02) {
                m.rejectedMotion++;
                continue;
              }
              const p = groundPoint(f.prevX, f.prevY, previous, K);
              if (!p) continue;
              const expected = project(p, camera, K);
              if (!expected) continue;
              const flow = Math.hypot(expected[0] - f.prevX, expected[1] - f.prevY);
              const residual = Math.hypot(expected[0] - f.x, expected[1] - f.y);
              if (flow >= 1.0 && residual <= 0.6) singleEvidence.push({ ...f, point: p });
            }
          // Truth is rendered only after the image and tracks are fixed.
          sim.renderOnboardCamera(tc, W, H, { groundTruth: true });
          const labels = tc.getImageData(0, 0, W, H).data;
          sim.renderOnboardCamera(rc, W, H, { referenceFloorOnly: true });
          const floorRGB = rc.getImageData(0, 0, W, H).data;
          // Positive control: removing occluders must preserve RGB of already visible floor.
          for (let i = 0; i < labels.length; i += 4)
            if (labels[i] > 250) {
              m.referenceControl.samples++;
              for (let k = 0; k < 3; k++)
                m.referenceControl.colourMAE += Math.abs(currentImage[i + k] - floorRGB[i + k]) / 3;
            }
          const referenceError = (f) => {
            const uv = project(f.point, camera, cameraIntrinsics(W, H));
            const u = Math.max(0, Math.min(W - 1, Math.round(uv[0]))),
              v = Math.max(0, Math.min(H - 1, Math.round(uv[1]))),
              i = (v * W + u) * 4,
              j =
                (Math.max(0, Math.min(H - 1, Math.round((f.y * H) / slam.h))) * W +
                  Math.max(0, Math.min(W - 1, Math.round((f.x * W) / slam.w)))) *
                4;
            return [0, 1, 2].reduce((s, k) => s + Math.abs(currentImage[j + k] - floorRGB[i + k]) / 3, 0);
          };
          for (const f of floorEvidence) {
            const u = Math.max(0, Math.min(W - 1, Math.round((f.x * W) / slam.w))),
              v = Math.max(0, Math.min(H - 1, Math.round((f.y * H) / slam.h))),
              i = (v * W + u) * 4;
            const multi = m.multiFrame;
            multi.accepted++;
            if (labels[i] > 250) multi.acceptedFloor++;
            else if (labels[i] < 5) multi.acceptedObjects++;
            else multi.acceptedUnknown++;
            multi.depthErrorM += Math.abs(
              dot(
                f.point.map((a, k) => a - camera.C[k]),
                camera.fwd,
              ) -
                (labels[i + 1] * 256 + labels[i + 2]) / 1000,
            );
            multi.floorReferenceMAE += referenceError(f);
          }
          if (previous) {
            for (const f of tracks) {
              const u = Math.max(0, Math.min(W - 1, Math.round((f.x * W) / slam.w))),
                v = Math.max(0, Math.min(H - 1, Math.round((f.y * H) / slam.h))),
                index = (v * W + u) * 4;
              const isGround = labels[index] > 250,
                object = labels[index] < 5;
              if (!isGround && !object) continue;
              if (isGround) m.trackedFloor++;
              else m.trackedObjects++;
            }
            for (const f of singleEvidence) {
              const u = Math.max(0, Math.min(W - 1, Math.round((f.x * W) / slam.w))),
                v = Math.max(0, Math.min(H - 1, Math.round((f.y * H) / slam.h))),
                index = (v * W + u) * 4,
                isGround = labels[index] > 250;
              m.accepted++;
              if (isGround) m.acceptedFloor++;
              else if (labels[index] < 5) m.acceptedObjects++;
              else m.acceptedUnknown++;
              const depth = (labels[index + 1] * 256 + labels[index + 2]) / 1000;
              m.depthErrorM += Math.abs(
                dot(
                  f.point.map((x, k) => x - camera.C[k]),
                  camera.fwd,
                ) - depth,
              );
              const oldIndex =
                (Math.max(0, Math.min(H - 1, Math.round((f.prevY * H) / slam.h))) * W +
                  Math.max(0, Math.min(W - 1, Math.round((f.prevX * W) / slam.w)))) *
                4;
              // Temporal colour error is useful, but semantic/depth truth decides correctness.
              for (let k = 0; k < 3; k++)
                m.colourMAE += Math.abs(currentImage[index + k] - previousImage[oldIndex + k]) / 3;
              m.floorReferenceMAE += referenceError(f);
            }
          }
          previous = camera;
          previousImage = currentImage;
          slam.prevGray ||= new Float32Array(slam.w * slam.h);
          slam.prevGray.set(slam.currGray);
          slam.prevIx.set(slam.currIx);
          slam.prevIy.set(slam.currIy);
        }
        m.precision = m.accepted ? m.acceptedFloor / m.accepted : null;
        m.trackRecall = m.trackedFloor ? m.acceptedFloor / m.trackedFloor : null;
        m.colourMAE = m.accepted ? m.colourMAE / m.accepted : null;
        m.depthErrorM = m.accepted ? m.depthErrorM / m.accepted : null;
        m.floorReferenceMAE = m.accepted ? m.floorReferenceMAE / m.accepted : null;
        m.multiFrame.precision = m.multiFrame.accepted ? m.multiFrame.acceptedFloor / m.multiFrame.accepted : null;
        m.multiFrame.trackRecall = m.trackedFloor ? m.multiFrame.acceptedFloor / m.trackedFloor : null;
        m.multiFrame.depthErrorM = m.multiFrame.accepted ? m.multiFrame.depthErrorM / m.multiFrame.accepted : null;
        m.multiFrame.floorReferenceMAE = m.multiFrame.accepted
          ? m.multiFrame.floorReferenceMAE / m.multiFrame.accepted
          : null;
        m.referenceControl.colourMAE /= Math.max(1, m.referenceControl.samples);
        results.push(m);
      }
      return {
        note: 'Known camera poses: optimistic controlled feasibility test, not an end-to-end estimator. Track recall is not floor area coverage.',
        scenarios: results,
      };
    });
    fs.mkdirSync('runs', { recursive: true });
    fs.writeFileSync('runs/ground-flow-results.json', JSON.stringify(result, null, 2));
    assert.equal(result.scenarios.find((s) => s.name === 'turn-only').accepted, 0);
    assert.equal(result.scenarios.find((s) => s.name === 'turn-only').multiFrame.accepted, 0);
    for (const s of result.scenarios) {
      assert(s.referenceControl.samples > 1000, 'reference control needs visible floor');
      assert(
        s.referenceControl.colourMAE < 0.1,
        `floor reference changed visible floor: ${JSON.stringify(s.referenceControl)}`,
      );
    }
    assert(
      result.scenarios.some((s) => s.acceptedFloor > 0),
      'must accept some real floor tracks',
    );
    console.log(JSON.stringify(result, null, 2));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
