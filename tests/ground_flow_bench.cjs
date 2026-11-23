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
    const heldout = process.argv.includes('--heldout');
    const poseJitter = process.argv.includes('--pose-jitter');
    const pixelCentres = !process.argv.includes('--legacy-pixel-corners');
    const result = await page.evaluate(async ({heldout,poseJitter,pixelCentres}) => {
      const { SyntheticSCX30World, SIM_TRUTH_VERSION, CAM_FOV_H_DEG } = await import('/js/sim-world.js');
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const { GroundFlowEvidence } = await import('/js/ground-flow-evidence.js');
      const { GroundPatchEvidence } = await import('/js/ground-patch-evidence.js');
      const { TriangleScene } = await import('/js/ray-scene.js');
      const { cameraPose, cameraIntrinsics } = await import('/js/splat-capture.js');
      const { setCameraCalOverride, simCameraCal, pixelToNormalised, distortToPixel } = await import(
        '/js/camera-model.js'
      );
      setCameraCalOverride(simCameraCal());
      const sim = new SyntheticSCX30World(),
        W = 640,
        H = 400;
      if (!sim.gl) throw Error('Simulator WebGL2 unavailable');
      const floorReferenceScene = new TriangleScene([
        {...sim.batchFloor,kind:'floor'}, {...sim.batchRug,kind:'floor'},
      ]);
      const colour = document.createElement('canvas'),
        truth = document.createElement('canvas'),
        reference = document.createElement('canvas');
      colour.width = truth.width = reference.width = W;
      colour.height = truth.height = reference.height = H;
      const cc = colour.getContext('2d', { willReadFrequently: true }),
        tc = truth.getContext('2d', { willReadFrequently: true }),
        rc = reference.getContext('2d', { willReadFrequently: true });
      // Independent simulator projection, not the production calibration being tested.
      const focal=W/2/Math.tan(CAM_FOV_H_DEG*Math.PI/360);
      const scoreK={fx:focal,fy:focal,cx:(W-1)/2,cy:(H-1)/2,k1:0,k2:0,k3:0,p1:0,p2:0};
      const resizePixel = (p, source, target) => (p+.5)*target/source-.5;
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
      const scenarios = heldout ? [
        { name: 'book-approach', x: .84, y: -1.25, theta: -Math.PI/2, step: .012, turn: 0 },
        { name: 'reverse', x: .4, y: -.4, theta: Math.PI, step: -.015, turn: 0 },
        { name: 'doorway-floor', x: -.9, y: 1.2, theta: Math.PI/2, step: .018, turn: 0 },
        { name: 'translate-and-turn', x: 1.3, y: .6, theta: Math.PI-.2, step: .015, turn: .015 },
        { name: 'slow-ground', x: -.5, y: 1.1, theta: Math.PI/2, step: .006, turn: 0 },
        { name: 'turn-only', x: .8, y: 1.2, theta: -.9, step: 0, turn: -.025 },
      ] : [
        { name: 'forward', x: -1.18, y: -1.05, theta: 0.58, step: 0.025, turn: 0 },
        { name: 'past-low-rock', x: -0.9, y: -0.45, theta: 0.15, step: 0.025, turn: 0 },
        { name: 'sideways', x: -0.8, y: 0.05, theta: 0, step: 0, side: 0.025, turn: 0 },
        { name: 'turn-only', x: -1.18, y: -1.05, theta: 0.58, step: 0, turn: 0.025 },
      ];
      const results = [];
      for (const scenario of scenarios) {
        const slam = new MonocularIMUVSLAM(),
          K = cameraIntrinsics(slam.w, slam.h);
        if (!pixelCentres) { K.cx += .5; K.cy += .5; }
        const evidence = new GroundFlowEvidence(K);
        const patches = new GroundPatchEvidence(K,slam.w,slam.h), patchFloorIds = new Set(), patchTimes = [];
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
          floorReferenceMissing: 0,
          referenceControl: { samples: 0, colourMAE: 0, edgeSamples: 0, edgeColourMAE: 0 },
          multiFrame: {
            acceptedFloor: 0,
            acceptedObjects: 0,
            acceptedUnknown: 0,
            accepted: 0,
            depthErrorM: 0,
            floorReferenceMAE: 0,
            floorReferenceMissing: 0,
          },
          patches: {accepted:0,acceptedFloor:0,acceptedObjects:0,acceptedUnknown:0,depthErrorM:0,floorReferenceMAE:0,floorReferenceMissing:0},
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
          const inferenceCamera = poseJitter ? cameraPose({...sim.vehicle,
            x:sim.vehicle.x+.002*Math.sin(frame*.7),y:sim.vehicle.y+.002*Math.cos(frame*.9),
            theta:sim.vehicle.theta+.0035*Math.sin(frame*.6)},
            {pitch:.0035*Math.sin(frame*.8),roll:.0035*Math.cos(frame*.5)}) : camera;
          sim.renderOnboardCamera(cc, W, H);
          const currentImage = cc.getImageData(0, 0, W, H).data;
          slam._scratchCtx.drawImage(colour, 0, 0, slam.w, slam.h);
          slam._extractGrayAndGradients(slam._scratchCtx.getImageData(0, 0, slam.w, slam.h).data);
          const tracks = slam._trackAndDetectFeatures();
          // All inference happens before obtaining the independent semantic/depth render.
          const floorEvidence = evidence.update(slam.features, inferenceCamera);
          const patchStart = performance.now();
          const patchEvidence = patches.update(slam.features,slam.currGray,inferenceCamera);
          patchTimes.push(performance.now()-patchStart);
          m.patchDecisions ||= {};
          for (const [key,value] of Object.entries(patches.stats)) m.patchDecisions[key] = (m.patchDecisions[key] || 0)+value;
          m.evidenceDecisions ||= {};
          for (const [key, value] of Object.entries(evidence.stats)) m.evidenceDecisions[key] = (m.evidenceDecisions[key] || 0) + value;
          const singleEvidence = [];
          if (previous)
            for (const f of tracks) {
              const translation = Math.hypot(...inferenceCamera.C.map((x, k) => x - previous.C[k]));
              if (translation < 0.02) {
                m.rejectedMotion++;
                continue;
              }
              const p = groundPoint(f.prevX, f.prevY, previous, K);
              if (!p) continue;
              const expected = project(p, inferenceCamera, K);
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
          // RGB is antialiased, categorical truth is not. Only interior floor
          // should be identical; report the blended silhouette pixels separately.
          for (let i = 0; i < labels.length; i += 4)
            if (labels[i] > 250) {
              const u=(i/4)%W,v=Math.floor(i/4/W);
              let interior=u>0&&v>0&&u<W-1&&v<H-1;
              if(interior) for(let y=-1;y<=1;y++) for(let x=-1;x<=1;x++)
                if(labels[((v+y)*W+u+x)*4]!==255) interior=false;
              const countKey=interior?'samples':'edgeSamples',errorKey=interior?'colourMAE':'edgeColourMAE';
              m.referenceControl[countKey]++;
              for (let k = 0; k < 3; k++)
                m.referenceControl[errorKey] += Math.abs(currentImage[i + k] - floorRGB[i + k]) / 3;
            }
          const referenceError = (f) => {
            // Compare the floor colour at the proposed WORLD XY, not merely the
            // same camera pixel. A small height error shifts a grazing floor ray.
            const floor = floorReferenceScene.trace([f.point[0],f.point[1],1],[0,0,-1],2,.01);
            if (!floor) return null;
            const uv = project(floor.point, camera, scoreK);
            if (!uv || uv[0]<0 || uv[1]<0 || uv[0]>=W || uv[1]>=H) return null;
            const u = Math.max(0, Math.min(W - 1, Math.round(uv[0]))),
              v = Math.max(0, Math.min(H - 1, Math.round(uv[1]))),
              i = (v * W + u) * 4,
              j =
                (Math.max(0, Math.min(H - 1, Math.round(resizePixel(f.y, slam.h, H)))) * W +
                  Math.max(0, Math.min(W - 1, Math.round(resizePixel(f.x, slam.w, W))))) *
                4;
            return [0, 1, 2].reduce((s, k) => s + Math.abs(currentImage[j + k] - floorRGB[i + k]) / 3, 0);
          };
          for (const [decisions,multi] of [[floorEvidence,m.multiFrame],[patchEvidence,m.patches]]) for (const f of decisions) {
            const u = Math.max(0, Math.min(W - 1, Math.round(resizePixel(f.x, slam.w, W)))),
              v = Math.max(0, Math.min(H - 1, Math.round(resizePixel(f.y, slam.h, H)))),
              i = (v * W + u) * 4;
            multi.accepted++;
            if (labels[i] > 250) {
              multi.acceptedFloor++;
              if (multi === m.patches) patchFloorIds.add(f.id);
            }
            else if (labels[i] < 5) multi.acceptedObjects++;
            else multi.acceptedUnknown++;
            multi.depthErrorM += Math.abs(
              dot(
                f.point.map((a, k) => a - camera.C[k]),
                camera.fwd,
              ) -
                (labels[i + 1] * 256 + labels[i + 2]) / 1000,
            );
            const colourError=referenceError(f);
            if (colourError===null) multi.floorReferenceMissing++;
            else multi.floorReferenceMAE += colourError;
          }
          if (previous) {
            for (const f of tracks) {
              const u = Math.max(0, Math.min(W - 1, Math.round(resizePixel(f.x, slam.w, W)))),
                v = Math.max(0, Math.min(H - 1, Math.round(resizePixel(f.y, slam.h, H)))),
                index = (v * W + u) * 4;
              const isGround = labels[index] > 250,
                object = labels[index] < 5;
              if (!isGround && !object) continue;
              if (isGround) m.trackedFloor++;
              else m.trackedObjects++;
            }
            for (const f of singleEvidence) {
              const u = Math.max(0, Math.min(W - 1, Math.round(resizePixel(f.x, slam.w, W)))),
                v = Math.max(0, Math.min(H - 1, Math.round(resizePixel(f.y, slam.h, H)))),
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
                (Math.max(0, Math.min(H - 1, Math.round(resizePixel(f.prevY, slam.h, H)))) * W +
                  Math.max(0, Math.min(W - 1, Math.round(resizePixel(f.prevX, slam.w, W))))) *
                4;
              // Temporal colour error is useful, but semantic/depth truth decides correctness.
              for (let k = 0; k < 3; k++)
                m.colourMAE += Math.abs(currentImage[index + k] - previousImage[oldIndex + k]) / 3;
              const colourError=referenceError(f);
              if(colourError===null) m.floorReferenceMissing++;
              else m.floorReferenceMAE += colourError;
            }
          }
          previous = inferenceCamera;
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
        const referenceSamples=m.accepted-m.floorReferenceMissing;
        m.floorReferenceMAE = referenceSamples ? m.floorReferenceMAE / referenceSamples : null;
        m.multiFrame.precision = m.multiFrame.accepted ? m.multiFrame.acceptedFloor / m.multiFrame.accepted : null;
        m.multiFrame.trackRecall = m.trackedFloor ? m.multiFrame.acceptedFloor / m.trackedFloor : null;
        m.multiFrame.depthErrorM = m.multiFrame.accepted ? m.multiFrame.depthErrorM / m.multiFrame.accepted : null;
        m.multiFrame.floorReferenceMAE = m.multiFrame.accepted-m.multiFrame.floorReferenceMissing
          ? m.multiFrame.floorReferenceMAE / (m.multiFrame.accepted-m.multiFrame.floorReferenceMissing)
          : null;
        m.patches.precision = m.patches.accepted ? m.patches.acceptedFloor/m.patches.accepted : null;
        m.patches.depthErrorM = m.patches.accepted ? m.patches.depthErrorM/m.patches.accepted : null;
        m.patches.floorReferenceMAE = m.patches.accepted-m.patches.floorReferenceMissing
          ? m.patches.floorReferenceMAE/(m.patches.accepted-m.patches.floorReferenceMissing) : null;
        m.patches.uniqueFloorPoints = patchFloorIds.size;
        m.patches.meanMs = patchTimes.reduce((s,v)=>s+v,0)/patchTimes.length;
        m.patches.maxMs = Math.max(...patchTimes);
        m.referenceControl.colourMAE /= Math.max(1, m.referenceControl.samples);
        m.referenceControl.edgeColourMAE /= Math.max(1,m.referenceControl.edgeSamples);
        results.push(m);
      }
      return {
        truthVersion: SIM_TRUTH_VERSION,
        scoringVersion: 'pixel-centres-world-xy-v3',
        suite: heldout ? 'heldout' : 'initial',
        poseJitter: poseJitter ? {positionAmplitudeM:.002,angleAmplitudeRad:.0035} : null,
        pixelCentres,
        note: 'Known camera poses, optionally perturbed deterministically: controlled feasibility test, not an end-to-end estimator. Track recall is not floor area coverage.',
        scenarios: results,
      };
    },{heldout,poseJitter,pixelCentres});
    fs.mkdirSync('runs', { recursive: true });
    fs.writeFileSync(`runs/ground-flow-results${heldout ? '-heldout' : ''}${poseJitter ? '-pose-jitter' : ''}${pixelCentres ? '' : '-legacy-pixel-corners'}.json`, JSON.stringify(result, null, 2));
    assert.equal(result.scenarios.find((s) => s.name === 'turn-only').accepted, 0);
    assert.equal(result.scenarios.find((s) => s.name === 'turn-only').multiFrame.accepted, 0);
    assert.equal(result.scenarios.find((s) => s.name === 'turn-only').patches.accepted, 0);
    for (const s of result.scenarios) {
      assert(s.referenceControl.samples > 1000, 'reference control needs visible floor');
      assert(
        s.referenceControl.colourMAE < 0.1,
        `floor reference changed visible floor: ${JSON.stringify(s.referenceControl)}`,
      );
    }
    if (!heldout) assert(result.scenarios.some((s) => s.acceptedFloor > 0), 'initial single-pair positive control');
    if (!poseJitter) assert(result.scenarios.some((s) => s.patches.acceptedFloor > 0), 'must recover real floor patches');
    console.log(JSON.stringify(result, null, 2));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
