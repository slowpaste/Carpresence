// A/B the old latest-cloud publication and timestamped range stream on identical source data.
// Renderer truth is held only by the scorer. Neither client receives it or future map data.
const { chromium } = require('playwright');
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const {createHash}=require('node:crypto');
const sourceSnapshot=()=>Object.fromEntries(fs.readdirSync(path.join(__dirname,'../public/js'))
  .filter(p=>/\.(m?js)$/.test(p)).sort().map(p=>[p,createHash('sha256')
    .update(fs.readFileSync(path.join(__dirname,'../public/js',p))).digest('hex')]));
(async () => {
  const flags=new Set(['--camera-vo','--lidar-only','--front-only','--screenshots','--keep-cleared-paint',
    '--smooth-measured-floor','--heldout','--legacy-stationary','--legacy-reference','--image-confidence','--colour-only-confidence','--legacy-floor-backdrop','--legacy-loop-clear','--consistent-loop','--range-audit','--idle-scan-fit','--idle-scan-fit-gated','--legacy-idle-scan-fit','--parked']);
  for(const arg of process.argv.slice(3))assert(flags.has(arg)||/^--sample-width=(160|240|320|480)$/.test(arg)||/^--camera-hz=(5|10|15|30)$/.test(arg)||/^--camera-delay-ms=(50|150|250)$/.test(arg),
    'unknown painting benchmark flag: '+arg);
  const cameraHz=Number(process.argv.find(a=>a.startsWith('--camera-hz='))?.split('=')[1]||10);
  const cameraDelayMs=Number(process.argv.find(a=>a.startsWith('--camera-delay-ms='))?.split('=')[1]||50);
  const rangeAudit=process.argv.includes('--range-audit');
  const idleGate=process.argv.includes('--idle-scan-fit-gated');
  const idleScanFit=process.argv.includes('--idle-scan-fit')||idleGate,parked=process.argv.includes('--parked');
  const legacyIdleScanFit=process.argv.includes('--legacy-idle-scan-fit');
  const sourceBefore=sourceSnapshot();
  const testSourceSnapshot=()=>Object.fromEntries(['live_painting_quality_bench.cjs','surface-score.mjs','measured-floor.mjs','paint-confidence.mjs','render-paint-audit.mjs','colour-only-confidence.cjs','idle-scan-fit.cjs']
    .map(p=>[p,createHash('sha256').update(fs.readFileSync(path.join(__dirname,p))).digest('hex')]));
  const testSourceBefore=testSourceSnapshot();
  const originalCaptureSource=fs.readFileSync(path.join(__dirname,'../public/js/splat-capture.js'),'utf8');
  const sampleConstant=originalCaptureSource.match(/const SAMPLE_W = (\d+);/);
  assert(sampleConstant,'sample-width control must locate the actual production constant');
  const widthArg=process.argv.find(a=>a.startsWith('--sample-width='));
  const sampleWidth=widthArg?Number(widthArg.split('=')[1]):Number(sampleConstant[1]);
  assert([160,240,320,480].includes(sampleWidth),'sample width must be 160, 240, 320 or 480');
  const confidence=process.argv.includes('--image-confidence');
  const colourOnly=process.argv.includes('--colour-only-confidence');
  assert(!(confidence&&colourOnly),'choose one confidence weighting mode');
  let captureSource=originalCaptureSource.replace(sampleConstant[0],`const SAMPLE_W = ${sampleWidth};`);
  if(colourOnly)captureSource=require('./colour-only-confidence.cjs')(captureSource);
  const consistentLoop=process.argv.includes('--consistent-loop');
  const legacyLoop=process.argv.includes('--legacy-loop-clear');
  let rangePaintSource=fs.readFileSync(path.join(__dirname,'../public/js/range-paint-stream.js'),'utf8');
  let liveColourSource=fs.readFileSync(path.join(__dirname,'../public/js/live-colour.js'),'utf8');
  if(legacyLoop){
    const rangeMarker='(this.loops !== loops && (revision === null || loops < this.loops))';
    const liveMarker='modeChanged || revisionChanged || (loopChanged && (!hasRevision || d.loopClosureCount < this._loops))';
    assert(rangePaintSource.includes(rangeMarker)&&liveColourSource.includes(liveMarker),'legacy loop control must intercept production revision guards');
    rangePaintSource=rangePaintSource.replace(rangeMarker,'this.loops !== loops');
    liveColourSource=liveColourSource.replace(liveMarker,'modeChanged || revisionChanged || loopChanged');
  }
  const legacyFloor=process.argv.includes('--legacy-floor-backdrop');
  let renderSource=fs.readFileSync(path.join(__dirname,'../public/js/vslam.js'),'utf8');
  if(idleScanFit||legacyIdleScanFit)renderSource=require('./idle-scan-fit.cjs')(renderSource,{gated:idleGate,legacy:legacyIdleScanFit});
  if(legacyFloor){
    const marker='zbuf.fill(1e9); // Free-floor backdrop is not measured occluding geometry.';
    assert(renderSource.includes(marker),'legacy floor control must intercept the actual depth reset');
    renderSource=renderSource.replace(marker,'// Legacy free-floor occlusion control.');
  }
  const browser = await chromium.launch({
    channel: 'chrome',
    headless: true,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  try {
    const page = await browser.newPage();
    await page.route('**/js/range-paint-stream.js',route=>route.fulfill({contentType:'application/javascript',body:rangePaintSource}));
    await page.route('**/js/live-colour.js',route=>route.fulfill({contentType:'application/javascript',body:liveColourSource}));
    await page.route('**/js/splat-capture.js',route=>route.fulfill({contentType:'application/javascript',body:captureSource}));
    if(legacyFloor||idleScanFit||legacyIdleScanFit)await page.route('**/js/vslam.js',route=>route.fulfill({contentType:'application/javascript',body:renderSource}));
    await page.route('**/__test_render_paint_audit.mjs',route=>route.fulfill({contentType:'application/javascript',body:fs.readFileSync(path.join(__dirname,'render-paint-audit.mjs'),'utf8')}));
    await page.route('**/__test_paint_confidence.mjs',route=>route.fulfill({contentType:'application/javascript',body:fs.readFileSync(path.join(__dirname,'paint-confidence.mjs'),'utf8').replace("'../public/js/paint-depth.js'","'/js/paint-depth.js'")}));
    await page.route('**/__test_surface_score.mjs',route=>route.fulfill({contentType:'application/javascript',body:fs.readFileSync(path.join(__dirname,'surface-score.mjs'),'utf8')}));
    await page.route('**/__test_measured_floor.mjs',route=>route.fulfill({contentType:'application/javascript',body:fs.readFileSync(path.join(__dirname,'measured-floor.mjs'),'utf8')}));
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const cameraVO = process.argv.includes('--camera-vo');
    const lidarOnly = process.argv.includes('--lidar-only');
    const frontOnly = process.argv.includes('--front-only');
    assert(!(lidarOnly&&frontOnly),'choose current lidar-only or prospective front-only sensors');
    const screenshots = process.argv.includes('--screenshots');
    const keepCleared = process.argv.includes('--keep-cleared-paint');
    const smoothFloor = process.argv.includes('--smooth-measured-floor');
    const heldout = process.argv.includes('--heldout');
    const legacyStationary = process.argv.includes('--legacy-stationary');
    const legacyReference = process.argv.includes('--legacy-reference');
    const result = await page.evaluate(async ({ cameraVO, lidarOnly, frontOnly, screenshots, keepCleared, smoothFloor, heldout, legacyStationary, legacyReference, confidence, consistentLoop, cameraHz, cameraDelayMs, rangeAudit, idleScanFit, parked }) => {
      const { SyntheticSCX30World, SIM_TRUTH_VERSION } = await import('/js/sim-world.js');
      const { MonocularIMUVSLAM } = await import('/js/vslam.js');
      const { SimSensorStream } = await import('/js/sim-sensors.js');
      const { TriangleScene } = await import('/js/ray-scene.js');
      const { nearestSurface } = await import('/__test_surface_score.mjs');
      const { installMeasuredFloorProjection } = await import('/__test_measured_floor.mjs');
      const { installImageColourConfidence } = await import('/__test_paint_confidence.mjs');
      const { auditRenderedPaint } = await import('/__test_render_paint_audit.mjs');
      const { PaintDepth } = await import('/js/paint-depth.js');
      const { RangePaintStream } = await import('/js/range-paint-stream.js');
      const { LiveColourFeed } = await import('/js/live-colour.js');
      const { SplatCapture, cameraPose, cameraIntrinsics } = await import('/js/splat-capture.js');
      const { brainStateSnapshot, encodeBrainMap, applyBrainMap, applyBrainState, makeReplica } = await import('/js/brain-link.js');
      const { setCameraCalOverride, simCameraCal, forFrame, distortToPixel, CAMERA_MODEL_VERSION } = await import('/js/camera-model.js');
      const calibration = simCameraCal('real');
      setCameraCalOverride(calibration);
      const W = 320,
        H = 200,
        DT = 1 / 30,
        DURATION = 30,
        sim = new SyntheticSCX30World(),
        slam = new MonocularIMUVSLAM();
      sim.sensorGeometry = 'mesh';
      sim.cameraModel = 'real';
      if(legacyReference)slam.vehicle.referenceOffsetM=0;
      if(legacyStationary)slam._hasRecentVisualMotion=()=>false;
      const scoreScene=new TriangleScene([{...sim.batchFloor,kind:'floor'},{...sim.batchRug,kind:'floor'},
        {...sim.batchRoom,kind:'wall'},{...sim.batchRocks,kind:'rock'}]);
      const rawRangeAudit={},scanFitAudit={attempts:0,success:0,rangeMs:[],lostFrames:0};let auditRayCount=0;
      const mapRanges=slam._updateRangeMapping.bind(slam);
      slam._updateRangeMapping=(...args)=>{
        const before=slam.rangeFrameId,start=performance.now(),result=mapRanges(...args);
        if(slam.rangeFrameId!==before){
          scanFitAudit.rangeMs.push(performance.now()-start);
          scanFitAudit.attempts+=Number(slam.scanMatch.attempted);
          scanFitAudit.success+=Number(slam.scanMatch.attempted&&slam.scanMatch.ok);
          scanFitAudit.lostFrames+=Number(slam.mapLost);
        }
        return result;
      };
      if(rangeAudit){
        const collect=slam._collectRays.bind(slam);
        slam._collectRays=(...args)=>(auditRayCount=collect(...args));
      }
      slam.sensorConfig.nx1Camera = cameraVO;
      slam.sensorConfig.frontTof8x8 = !lidarOnly;
      slam.sensorConfig.tof400c3x = !lidarOnly&&!frontOnly;
      slam.reset({ x: sim.vehicle.x, y: sim.vehicle.y, theta: sim.vehicle.theta });
      const sensors = new SimSensorStream(sim),
        phases = [0, 1 / 30, 2 / 30],
        streams = phases.map(() => new RangePaintStream());
      if(legacyReference)sensors.motion.referenceOffsetM=0;
      const image = document.createElement('canvas'),
        truth = document.createElement('canvas');
      image.width = truth.width = W;
      image.height = truth.height = H;
      const ic = image.getContext('2d', { willReadFrequently: true }),
        tc = truth.getContext('2d', { willReadFrequently: true });
      const trackingImage = document.createElement('canvas');
      trackingImage.width = W; trackingImage.height = H;
      const trackingContext = trackingImage.getContext('2d'), cameraQueue = [];
      let latestTracking = null;
      const events = [], mapEncodeTimes = [], mapSizes = [], poseTrace = [];
      let loopFixtureAt=null;
      let lastMapVoxels=0;
      const references = new Map(),
        K = forFrame(calibration, W, H),
        nextStates = phases.slice();
      let nextCamera = 0,
        nextMap = 0,
        frameId = 0,
        wp = 0,
        poseError2 = 0,
        samples = 0;
      const { MAPPING_ROUTE } = await import('/js/bench-common.js');
      const route = heldout ? [[-.8,-.5],[.8,-.2],[.8,1.25],[-.8,1.25],[-1.2,-1.05]] : MAPPING_ROUTE;
      let randomState = 12345,
        lastFrameArrival = 0,
        lastMapArrival = 0;
      const lastStateArrivals = phases.map(() => 0);
      const rand = () => {
        randomState = (1664525 * randomState + 1013904223) >>> 0;
        return randomState / 4294967296;
      };
      for (let i = 0; i < Math.round(DURATION / DT); i++) {
        const t = i * DT,
          v = sim.vehicle,
          [gx, gy] = route[Math.min(wp, route.length - 1)];
        if (Math.hypot(gx - v.x, gy - v.y) < 0.18 && wp < route.length - 1) wp++;
        const turn = Math.atan2(
          Math.sin(Math.atan2(gy - v.y, gx - v.x) - v.theta),
          Math.cos(Math.atan2(gy - v.y, gx - v.x) - v.theta),
        );
        const step = sim.step(parked?1500:1500 + 0.65 * 225, parked?1500:1500 + Math.max(-1, Math.min(1, -turn * 1.8)) * 350, DT, {
          crawlMode: true,
        });
        const data = sensors.sample(t, slam.sensorConfig);
        if (cameraVO && t + 1e-8 >= nextCamera) {
          sim.renderOnboardCamera(ic, W, H);
          cameraQueue.push({ at: t+cameraDelayMs/1000, seq: frameId, timeMs: step.imu.t*1000, rgb: ic.getImageData(0,0,W,H) });
        }
        while (cameraQueue.length && cameraQueue[0].at <= t) {
          latestTracking = cameraQueue.shift();
          trackingContext.putImageData(latestTracking.rgb,0,0);
        }
        auditRayCount=0;
        slam.processFrame(latestTracking ? trackingImage : null, step.imu,
          { v: step.vehicle.v * 1.12, omega: step.vehicle.omega }, DT, data,
          latestTracking ? { id: latestTracking.seq, clock: 'sensor', timeMs: latestTracking.timeMs,
            ageMs: step.imu.t*1000-latestTracking.timeMs } : null);
        if(rangeAudit){
          // Scorer-only planar-pose substitution. Never alter the estimator,
          // measured rays, map, input stream or paint clients using this truth.
          const p=slam.pose,ec=Math.cos(p.theta),es=Math.sin(p.theta),tc=Math.cos(v.theta),ts=Math.sin(v.theta),r=slam._rays;
          const seen={};
          for(let j=0;j<auditRayCount;j++){
            const o=j*8,src=r[o+7];if(!r[o+6])continue;
            seen[src]=(seen[src]||0)+1;if(seen[src]%16!==1)continue;
            const z=p.z+r[o+5];
            const estimated=nearestSurface(scoreScene,[p.x+r[o+3]*ec-r[o+4]*es,p.y+r[o+3]*es+r[o+4]*ec,z]);
            const planarTruth=nearestSurface(scoreScene,[v.x+r[o+3]*tc-r[o+4]*ts,v.y+r[o+3]*ts+r[o+4]*tc,z]);
            const key=[Math.floor(t/5)*5,src,planarTruth.kind,slam._d500Partial?'partial':'full',slam.scanMatch.attempted?'matched':'no-fit'].join(':');
            const a=rawRangeAudit[key]||=( {samples:0,estimated10cm:0,planarTruth10cm:0,estimatedSumCm:0,planarTruthSumCm:0} );
            a.samples++;a.estimated10cm+=Number(estimated.distance>.1);a.planarTruth10cm+=Number(planarTruth.distance>.1);
            a.estimatedSumCm+=estimated.distance*100;a.planarTruthSumCm+=planarTruth.distance*100;
          }
        }
        if(consistentLoop&&loopFixtureAt===null&&t>=DURATION/2){
          // Controlled bookkeeping notification, not a detected physical revisit.
          // No pose/edge/geometry is changed and no scorer truth is used.
          const k=slam.keyframes.at(-1);
          slam.loopClosures.push({a:k,b:k,corrCm:0,corrDeg:0,mode:'TEST_UNCHANGED'});
          loopFixtureAt=t;
        }
        sensors.observe(t, step.imu.gyro.z, slam.pose.v);
        for (const stream of streams) stream.collect(slam, t * 1000, 1000000 + t * 1000, 'map');
        poseError2 += (slam.pose.x - v.x) ** 2 + (slam.pose.y - v.y) ** 2;
        samples++;
        if(i%30===0)poseTrace.push({t,truth:{x:v.x,y:v.y,theta:v.theta,z:v.z,v:v.v,omega:v.omega},estimated:{...slam.pose},controlPrior:{...slam.lastControlPrior},
          errorCm:100*Math.hypot(slam.pose.x-v.x,slam.pose.y-v.y),
          headingErrorDeg:Math.atan2(Math.sin(slam.pose.theta-v.theta),Math.cos(slam.pose.theta-v.theta))*180/Math.PI,
          pitchErrorDeg:(slam.attitude.pitch-v.pitch)*180/Math.PI,rollErrorDeg:(slam.attitude.roll-v.roll)*180/Math.PI,
          mapLost:Boolean(slam.mapLost),match:{...slam.scanMatch},visual:slam.lastVisualMotion?{...slam.lastVisualMotion}:null});
        if (t + 1e-8 >= nextCamera) {
          nextCamera += 1/cameraHz;
          sim.renderOnboardCamera(ic, W, H);
          const rgb = ic.getImageData(0, 0, W, H).data;
          const camera = cameraPose(v, { pitch: v.pitch, roll: v.roll }),
            stamp = { seq: frameId, sensorMs: 1000000 + t * 1000, exposure: true };
          sim.renderOnboardCamera(tc, W, H, { groundTruth: true });
          const labels = tc.getImageData(0, 0, W, H).data;
          references.set(frameId, { rgb, labels, camera });
          lastFrameArrival = Math.max(
            lastFrameArrival + 1,
            t * 1000 + 80 + (cameraDelayMs-50) + rand() * 120 + (frameId % 37 === 0 ? 150 : 0),
          );
          events.push({ at: lastFrameArrival, kind: 'frame', id: frameId++, stamp });
        }
        for (let phase = 0; phase < phases.length; phase++)
          if (t + 1e-8 >= nextStates[phase]) {
            nextStates[phase] += 0.1;
            const state = brainStateSnapshot(slam, {
              sensorTimeMs: 1000000 + t * 1000,
              mapFrame: 'map',
              paintScans: streams[phase].snapshot(slam, t * 1000, 'map'),
            });
            lastStateArrivals[phase] = Math.max(lastStateArrivals[phase] + 1, t * 1000 + 140 + rand() * 160);
            events.push({ at: lastStateArrivals[phase], kind: 'state', phase, data: state });
          }
        if (t + 1e-8 >= nextMap) {
          nextMap += 1;
          lastMapArrival = Math.max(lastMapArrival + 1, t * 1000 + 180 + rand() * 160);
          const started=performance.now(),packet=encodeBrainMap(slam);
          mapEncodeTimes.push(performance.now()-started);mapSizes.push(packet.byteLength);
          lastMapVoxels=new DataView(packet).getUint32(48,true);
          events.push({ at: lastMapArrival, kind: 'map', data: packet });
        }
        if (i % 90 === 0) await new Promise((r) => setTimeout(r, 0));
      }
      events.sort((a, b) => a.at - b.at);
      const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0),
        average = (a) => a.reduce((s, x) => s + x, 0) / Math.max(1, a.length);
      const percentile = (a, q) =>
        a.slice().sort((a, b) => a - b)[Math.min(a.length - 1, Math.floor(a.length * q))] || 0;
      const results = {}, shots = {};
      for (let phase = 0; phase < phases.length; phase++)
        for (const mode of ['legacy', 'stream']) {
          const capture = new SplatCapture(),
            replica = new MonocularIMUVSLAM(),
            added = [],
            depthErrors = [],
            colourErrors = [],
            times = [];
          if(smoothFloor)installMeasuredFloorProjection(capture,{PaintDepth,distortToPixel});
          if(confidence)installImageColourConfidence(capture,{distortToPixel});
          // Explicit ablation of retirement only; inference, source map and scorer stay identical.
          if (keepCleared) Object.defineProperty(capture,'_paintMap',{get:()=>null,set:()=>{}});
          const observationReferences = new Map();
          let accepted = 0,
            visible = 0,
            offscreen = 0,
            currentReference = null;
          const add = capture.points.add.bind(capture.points);
          let confidenceObservations=0,qualitySum=0;
          capture.points.add = (anchor, lx, ly, z, r, g, b, w, ...extra) => {
            if(extra.length){confidenceObservations++;qualitySum+=extra[0];}
            added.push({ anchor, lx, ly, z, r, g, b });
            const key=add(anchor, lx, ly, z, r, g, b, w, ...extra);
            if(key!==undefined)observationReferences.set(key,{ref:currentReference,raw:[lx,ly,z],rgb:[r,g,b]});
            return key;
          };
          const feed = new LiveColourFeed({
            clear: () => capture.clear(),
            update: (frame, s, options) => {
              currentReference = references.get(Number(String(options.frameId).split(':')[0]));
              added.length = 0;
              const start = performance.now();
              capture.update(frame, s, options);
              times.push(performance.now() - start);
              for (const e of added) {
                accepted++;
                const a = capture._anchors[e.anchor].pose,
                  c = Math.cos(a.theta),
                  ss = Math.sin(a.theta);
                const p = [a.x + e.lx * c - e.ly * ss, a.y + e.lx * ss + e.ly * c, e.z],
                  ref = currentReference,
                  d = p.map((x, k) => x - ref.camera.C[k]),
                  z = dot(d, ref.camera.fwd);
                const uv = distortToPixel(dot(d, ref.camera.right) / z, dot(d, ref.camera.down) / z, K),
                  u = Math.round(uv[0]),
                  v = Math.round(uv[1]);
                if (z <= 0 || u < 1 || u >= W - 1 || v < 1 || v >= H - 1) {
                  offscreen++;
                  continue;
                }
                const index = (v * W + u) * 4,
                  label = ref.labels[index],
                  depth = (ref.labels[index + 1] * 256 + ref.labels[index + 2]) / 1000;
                if (label > 5 && label < 250) continue;
                const error = Math.abs(z - depth);
                depthErrors.push(error);
                if (error <= 0.04 + 0.02 * z) {
                  visible++;
                  colourErrors.push(
                    (Math.abs(e.r - ref.rgb[index]) +
                      Math.abs(e.g - ref.rgb[index + 1]) +
                      Math.abs(e.b - ref.rgb[index + 2])) /
                      3,
                  );
                }
              }
            },
          });
          makeReplica(replica);
          const frame = document.createElement('canvas');
          frame.width = W;
          frame.height = H;
          const fc = frame.getContext('2d');
          let event = 0;
          for (let t = 0; t <= DURATION * 1000 + 2500; t += 10) {
            while (event < events.length && events[event].at <= t) {
              const e = events[event++];
              if (e.kind === 'state') {
                if (e.phase !== phase) continue;
                const state = { ...e.data };
                if (mode === 'legacy') delete state.paintScans;
                applyBrainState(replica, state);
                feed.onState(e.at, state);
              } else if (e.kind === 'map') applyBrainMap(replica, e.data);
              else {
                fc.putImageData(new ImageData(references.get(e.id).rgb, W, H), 0, 0);
                feed.onFrame(e.at, frame, e.stamp);
              }
            }
            feed.tick(t, replica);
          }
          const key = `phase${Math.round(phases[phase] * 1000)}ms`;
          void capture.renderStamp; // Reconcile the final map even without a screenshot render.
          const retained = {points:capture.points.n,scored:0,consistent:0,offscreen:0,unknown:0};
          const diagnosis={badFront:0,badBehind:0,badRawAlready:0,badNewFromAverage:0,byHeight:{},examples:[]};
          const surface={points:0,within1cm:0,within2cm:0,within4cm:0,byKind:{},viewFailuresWithin1cm:0,
            colourSamples:0,referenceOccluded:0,referenceOffscreen:0,referenceUnknown:0,colourByKind:{}},surfaceErrors=[],surfaceColours=[];
          const displayedSurface={points:0,within4cm:0,colourSamples:0,colourByKind:{}};
          const displayedColours=[],latestColours=[];
          const eligibleScores=new Map();
          const displayablePoints=capture._worldPoints(.4).length/6;
          const retainedDepth=[],retainedColour=[],poses=capture._anchorPoses(),acc=capture.points;
          // Score the actual weighted, retained points in their most recent observation view.
          // View selection uses observation history, never whichever truth view scores best.
          for (const [cell,i] of acc.index) {
            const observation=observationReferences.get(cell),ref=observation?.ref,ap=poses[acc.anchor[i]],w=acc.w[i];
            if(!ref||!ap||!w){retained.unknown++;continue;}
            const lx=acc.lx[i]/w,ly=acc.ly[i]/w;
            const p=[ap.x+lx*ap.c-ly*ap.s,ap.y+lx*ap.s+ly*ap.c,acc.z[i]/w];
            const nearest=nearestSurface(scoreScene,p);
            const pointScore={colourMAE:null};
            const pointKey=p.map(Math.fround).join(',');
            // The renderer stores float32 positions and draws coincident points in
            // accumulator order. Strict depth comparison keeps the first eligible one.
            if(w>=.4&&!eligibleScores.has(pointKey))eligibleScores.set(pointKey,pointScore);
            surface.points++;surfaceErrors.push(nearest.distance);
            surface.within1cm+=Number(nearest.distance<=.01);
            surface.within2cm+=Number(nearest.distance<=.02);
            surface.within4cm+=Number(nearest.distance<=.04);
            surface.byKind[nearest.kind]=(surface.byKind[nearest.kind]||0)+1;
            if(w>=.4){displayedSurface.points++;displayedSurface.within4cm+=Number(nearest.distance<=.04);}
            // Compare RGB where the point lands on the actual surface, not at the
            // pixel obtained by projecting its possibly noisy height through the floor.
            const q=nearest.point,qd=q.map((v,k)=>v-ref.camera.C[k]),qlen=Math.hypot(...qd),qz=dot(qd,ref.camera.fwd);
            const quv=distortToPixel(dot(qd,ref.camera.right)/qz,dot(qd,ref.camera.down)/qz,K);
            const qu=Math.round(quv[0]),qv=Math.round(quv[1]);
            if(qz<=0||qu<1||qv<1||qu>=W-1||qv>=H-1)surface.referenceOffscreen++;
            else {
              const hit=scoreScene.trace(ref.camera.C,qd.map(v=>v/qlen),qlen+.01,.001);
              if(!hit)surface.referenceUnknown++;
              else if(Math.abs(hit.distance-qlen)>.002)surface.referenceOccluded++;
              else {
                const qi=(qv*W+qu)*4;
                surface.colourSamples++;
                const colourError=(Math.abs(acc.r[i]/w-ref.rgb[qi])+Math.abs(acc.g[i]/w-ref.rgb[qi+1])+Math.abs(acc.b[i]/w-ref.rgb[qi+2]))/3;
                pointScore.colourMAE=colourError;
                const latestError=observation.rgb.reduce((sum,c,k)=>sum+Math.abs(c-ref.rgb[qi+k]),0)/3;
                surfaceColours.push(colourError);
                latestColours.push(latestError);
                const group=surface.colourByKind[nearest.kind]??={samples:0,sum:0,latestSum:0};
                group.samples++;group.sum+=colourError;group.latestSum+=latestError;
                if(w>=.4){
                  displayedSurface.colourSamples++;displayedColours.push(colourError);
                  const shown=displayedSurface.colourByKind[nearest.kind]??={samples:0,sum:0};
                  shown.samples++;shown.sum+=colourError;
                }
              }
            }
            const d=p.map((v,k)=>v-ref.camera.C[k]),z=dot(d,ref.camera.fwd);
            const uv=distortToPixel(dot(d,ref.camera.right)/z,dot(d,ref.camera.down)/z,K);
            const u=Math.round(uv[0]),v=Math.round(uv[1]);
            if(z<=0||u<1||v<1||u>=W-1||v>=H-1){retained.offscreen++;continue;}
            const j=(v*W+u)*4,label=ref.labels[j];
            if(label>5&&label<250){retained.unknown++;continue;}
            const depth=(ref.labels[j+1]*256+ref.labels[j+2])/1000,error=Math.abs(z-depth);
            retained.scored++;retainedDepth.push(error);
            if(error<=.04+.02*z){
              retained.consistent++;
              retainedColour.push((Math.abs(acc.r[i]/w-ref.rgb[j])+Math.abs(acc.g[i]/w-ref.rgb[j+1])+Math.abs(acc.b[i]/w-ref.rgb[j+2]))/3);
            } else {
              surface.viewFailuresWithin1cm+=Number(nearest.distance<=.01);
              diagnosis[z<depth?'badFront':'badBehind']++;
              const raw=[ap.x+observation.raw[0]*ap.c-observation.raw[1]*ap.s,
                ap.y+observation.raw[0]*ap.s+observation.raw[1]*ap.c,observation.raw[2]];
              const rd=raw.map((v,k)=>v-ref.camera.C[k]),rz=dot(rd,ref.camera.fwd);
              const ruv=distortToPixel(dot(rd,ref.camera.right)/rz,dot(rd,ref.camera.down)/rz,K);
              const ru=Math.round(ruv[0]),rv=Math.round(ruv[1]),ri=(rv*W+ru)*4;
              const rawDepth=(ref.labels[ri+1]*256+ref.labels[ri+2])/1000,rawError=Math.abs(rz-rawDepth);
              diagnosis[rawError<=.04+.02*rz?'badNewFromAverage':'badRawAlready']++;
              const band=p[2]<.025?'floor':p[2]<.17?'obstacle-band':'high';
              diagnosis.byHeight[band]=(diagnosis.byHeight[band]||0)+1;
              if(diagnosis.examples.length<12)diagnosis.examples.push({point:p,raw,camera:ref.camera.C,
                errorCm:100*error,rawErrorCm:100*rawError,surfaceErrorCm:100*nearest.distance,surfaceKind:nearest.kind,depthM:depth,rawDepthM:rawDepth,uv,rawUV:ruv,label});
            }
          }
          retained.depthConsistency=retained.scored?retained.consistent/retained.scored:null;
          retained.depthMedianCm=100*percentile(retainedDepth,.5);
          retained.colourMAE=average(retainedColour);
          surface.medianCm=surfaceErrors.length?100*percentile(surfaceErrors,.5):null;
          surface.p95Cm=surfaceErrors.length?100*percentile(surfaceErrors,.95):null;
          surface.colourMAE=surfaceColours.length?average(surfaceColours):null;
          surface.latestColourMAE=latestColours.length?average(latestColours):null;
          for(const group of Object.values(surface.colourByKind)){
            group.mae=group.sum/group.samples;group.latestMAE=group.latestSum/group.samples;delete group.sum;delete group.latestSum;
          }
          displayedSurface.colourMAE=displayedColours.length?average(displayedColours):null;
          for(const group of Object.values(displayedSurface.colourByKind)){group.mae=group.sum/group.samples;delete group.sum;}
          // Include unpainted occupied geometry: scoring only retained colours can
          // hide the displaced grey voxels that still clutter the actual map view.
          // Score displayed voxel centres (including XY quantization), not RGB points.
          const occupiedGeometry = {points:0,within4cm:0,beyond10cm:0,beyond20cm:0,examples:[]};
          const occupiedErrors = [];
          replica.voxelMap.forEachOccupied(-Infinity,-Infinity,Infinity,Infinity,(x,y,z) => {
            const point=[x,y,z], nearest=nearestSurface(scoreScene,point), error=nearest.distance;
            occupiedGeometry.points++; occupiedErrors.push(error);
            occupiedGeometry.within4cm+=Number(error<=.04);
            occupiedGeometry.beyond10cm+=Number(error>.10);
            occupiedGeometry.beyond20cm+=Number(error>.20);
            if(error>.10&&occupiedGeometry.examples.length<12)
              occupiedGeometry.examples.push({point,errorCm:100*error,kind:nearest.kind});
          });
          occupiedGeometry.medianCm=occupiedErrors.length?100*percentile(occupiedErrors,.5):null;
          occupiedGeometry.p95Cm=occupiedErrors.length?100*percentile(occupiedErrors,.95):null;
          occupiedGeometry.maxCm=occupiedErrors.length?100*occupiedErrors.reduce((a,b)=>Math.max(a,b),0):null;
          (results[key] ??= {})[mode] = {
            accepted,
            visible,
            offscreen,
            depthConsistency: accepted ? visible / Math.max(1, accepted - offscreen) : null,
            finalColouredCells: capture.points.n,
            displayablePoints,
            displayedSurface,
            retiredCells: capture.stats.retiredHits || 0,
            confidenceObservations,meanImageQuality:confidenceObservations?qualitySum/confidenceObservations:null,
            denoisedHits: capture.stats.denoisedHits || 0,
            clearedSurfaceCells: replica.voxelMap.clearedSurfaces.size,
            retained,
            diagnosis,
            surface,
            occupiedGeometry,
            depthMedianCm: 100 * percentile(depthErrors, 0.5),
            colourMAE: average(colourErrors),
            colourP95: percentile(colourErrors, 0.95),
            paintMeanMs: average(times),
            paintP95Ms: percentile(times, 0.95),
            feed: { ...feed.stats },
            replicaVoxels: replica.voxelMap.n,
          };
          if (screenshots && phase===0 && mode==='stream') {
            replica.colorCloud=capture;
            replica.setMap3DMode(true); replica.setMapViewMode('auto_fit');
            for(let i=0;i<100;i++) replica._updateMapCamera();
            replica.setMapViewMode('manual'); // Freeze the settled camera for the A/B.
            const map=document.createElement('canvas'); map.width=1000;map.height=750;
            const context=map.getContext('2d');
            let heightDepth=null;
            const display={};
            for(const camColour of [false,true]) {
              const renderTimes=[];
              for(let i=0;i<12;i++) {
                const start=performance.now();
                replica.renderTopDownMap(context,map.width,map.height,{layers:{camColour,scan:false,trajectory:true}});
                if(i>=2)renderTimes.push(performance.now()-start);
              }
              replica.renderTopDownMap(context,map.width,map.height,{layers:{camColour,scan:false,trajectory:true}});
              shots[camColour?'painted':'height']=map.toDataURL('image/png');
              display[camColour?'painted':'height']={samples:renderTimes.length,medianMs:percentile(renderTimes,.5),
                meanMs:average(renderTimes),p95Ms:percentile(renderTimes,.95)};
              const audit=auditRenderedPaint(replica,()=>replica._render3DOrbitMap(context,1000,750,{layers:{camColour,scan:false}}));
              const byKind={},colourByKind={},visibleErrors=[];
              let within4cm=0,referenceExcluded=0;
              for(const p of audit.positions){
                const nearest=nearestSurface(scoreScene,p),kind=nearest.kind;
                byKind[kind]=(byKind[kind]||0)+1;within4cm+=Number(nearest.distance<=.04);
                const score=eligibleScores.get(p.join(','));
                if(!score)throw Error('visible point missing from the eligible RGB cohort');
                if(score.colourMAE===null){referenceExcluded++;continue;}
                visibleErrors.push(score.colourMAE);
                const group=colourByKind[kind]??={samples:0,sum:0};group.samples++;group.sum+=score.colourMAE;
              }
              for(const group of Object.values(colourByKind)){group.mae=group.sum/group.samples;delete group.sum;}
              display[camColour?'painted':'height'].directPaint={pixels:audit.pixels,points:audit.points,byKind,
                within4cm,colourSamples:visibleErrors.length,referenceExcluded,
                colourMAE:visibleErrors.length?average(visibleErrors):null,colourByKind};
              if(!camColour) heightDepth=replica._splat.zbuf.slice();
              else display.missingGeometryPixels=heightDepth.reduce((n,z,i)=>n+Number(z<1e8&&replica._splat.zbuf[i]>z+.001),0);
            }
            results[key][mode].display=display;
          }
        }
      return {
        truthVersion: SIM_TRUTH_VERSION,
        scoringVersion: 'pixel-centres-v3',
        retainedScoringVersion: 'latest-observation-plus-nearest-surface-v1',
        displayedScoringVersion: 'weight-0.4-and-final-point-pixels-v1',
        cameraModelVersion: CAMERA_MODEL_VERSION,
        cameraModel: sim.cameraModel,
        cameraCalibration: calibration,
        note: 'Both modes replay identical estimated poses, ordinary images, timestamped state and map events. Truth is scorer-only. Camera timing is recorded separately; frame publication adds deterministic jitter to the selected delay.',
        cameraTiming:{hz:cameraHz,trackingDelayMs:cameraDelayMs,publicationBaseMs:80+(cameraDelayMs-50),publicationJitterMs:120,occasionalExtraMs:150},
        rawRangeAudit:rangeAudit?rawRangeAudit:null,
        idleScanFit,parked,scanFitAudit,
        cameraVO,
        smoothFloor,
        heldout,
        legacyStationary,
        kinematics: legacyReference ? 'rear-reference-control' : 'wheelbase-midpoint-v1',
        keepCleared,
        sensors: lidarOnly ? 'lidar-only' : frontOnly ? 'lidar-front' : 'lidar-front-perimeter',
        durationSeconds: DURATION,
        source: {
          loopFixtureAt,mapRevision:slam.mapRevision,loopRecords:slam.loopClosures.map(l=>({mode:l.mode,corrCm:l.corrCm,corrDeg:l.corrDeg})),
          range: sensors.stats,
          mapped: slam.rangeStats,
          poseRmseCm: 100 * Math.sqrt(poseError2 / samples),
          poseTrace,
          frames: frameId,
          visual: { ...slam.visualFrames.stats },
          motionDecisions: { ...slam.visualMotionCounts },
          map: {lastVoxels:lastMapVoxels,maxBytes:Math.max(...mapSizes),
            encodeMeanMs:average(mapEncodeTimes),encodeP95Ms:percentile(mapEncodeTimes,.95)},
        },
        results,
        shots,
      };
    }, {cameraVO, lidarOnly, frontOnly, screenshots, keepCleared, smoothFloor, heldout, legacyStationary, legacyReference, confidence, consistentLoop, cameraHz, cameraDelayMs, rangeAudit, idleScanFit, parked});
    result.sampleWidth=sampleWidth;
    result.idleScanFit=!legacyIdleScanFit;
    result.idleCorrectionGate=!legacyIdleScanFit&&(idleGate||!process.argv.includes('--idle-scan-fit'));
    result.legacyIdleScanFit=legacyIdleScanFit;
    result.imageConfidence=confidence;
    result.colourOnlyConfidence=colourOnly;
    result.legacyFloorBackdrop=legacyFloor;
    result.legacyLoopClear=legacyLoop;
    result.consistentLoopFixture=consistentLoop;
    if(consistentLoop)assert.equal(result.source.loopFixtureAt,15,'controlled unchanged-coordinate notification must execute');
    const sourceAfter=sourceSnapshot();
    const changed=[...new Set([...Object.keys(sourceBefore),...Object.keys(sourceAfter)])]
      .filter(p=>sourceBefore[p]!==sourceAfter[p]);
    const testSourceAfter=testSourceSnapshot();
    changed.push(...Object.keys(testSourceBefore).filter(p=>testSourceBefore[p]!==testSourceAfter[p]).map(p=>'tests/'+p));
    result.localSource={sha256:sourceBefore,changedDuringRun:changed,
      captureModuleSha256:createHash('sha256').update(captureSource).digest('hex'),
      renderModuleSha256:createHash('sha256').update(renderSource).digest('hex'),
      rangePaintModuleSha256:createHash('sha256').update(rangePaintSource).digest('hex'),
      liveColourModuleSha256:createHash('sha256').update(liveColourSource).digest('hex'),testSha256:testSourceBefore};
    result.validBaseline=changed.length===0;
    fs.mkdirSync('runs', { recursive: true });
    const name=`runs/live-paint-quality${cameraVO ? '-camera-vo' : ''}${lidarOnly ? '-lidar-only' : frontOnly ? '-front-only' : ''}${keepCleared ? '-keep-cleared' : ''}${smoothFloor ? '-smooth-floor' : ''}${heldout ? '-heldout' : ''}${legacyStationary ? '-legacy-stationary' : ''}${legacyReference ? '-rear-reference' : ''}${sampleWidth!==Number(sampleConstant[1])?'-sample'+sampleWidth:''}${confidence?'-image-confidence':''}${colourOnly?'-colour-only-confidence':''}${legacyFloor?'-legacy-floor-backdrop':''}${consistentLoop?'-consistent-loop':''}${legacyLoop?'-legacy-loop-clear':''}${cameraHz!==10||cameraDelayMs!==50?'-hz'+cameraHz+'-delay'+cameraDelayMs:''}${rangeAudit?'-range-audit':''}${idleScanFit?'-idle-scan-fit':''}${idleGate?'-gated':''}${legacyIdleScanFit?'-legacy-idle-scan-fit':''}${parked?'-parked':''}`;
    for(const [key,url] of Object.entries(result.shots)) fs.writeFileSync(`${name}-${key}.png`,Buffer.from(url.split(',')[1],'base64'));
    delete result.shots;
    fs.writeFileSync(`${name}.json`, JSON.stringify(result, null, 2));
    assert.equal(changed.length,0,'source changed while painting benchmark was running');
    if(rangeAudit)assert(Object.values(result.rawRangeAudit).reduce((n,a)=>n+a.samples,0)>1000,
      'range audit must sample actual measured hit endpoints');
    if (cameraVO) {
      assert(result.source.visual.frames > Math.min(200,cameraHz*30*.7), 'camera-enabled paint scoring needs real tracked observations');
      if(parked)assert(result.source.motionDecisions.stationary > cameraHz*30*.7,
        'parked camera control must exercise stationary visual handling');
      else assert(result.source.motionDecisions.accepted > Math.min(100,cameraHz*30*.35), 'confidence filtering must retain useful visual motion');
    } else assert.equal(result.source.visual.frames, 0, 'range-only control must not consume camera images');
    if (lidarOnly) {
      assert.equal(result.source.mapped.depth, 0, 'current hardware must not map prospective front depth');
      assert.equal(result.source.mapped.perimeter, 0, 'current hardware must not map perimeter ranges');
    }
    if(frontOnly){assert.equal(result.source.mapped.perimeter,0);assert(result.source.mapped.depth>0);}
    const maximumCells = Math.max(...Object.values(result.results).map((p) => p.stream.finalColouredCells));
    for (const phase of Object.values(result.results)) {
      for (const mode of ['legacy','stream']) {
        const s=phase[mode].surface;
        const displayed=phase[mode].displayedSurface;
        assert.equal(displayed.points,phase[mode].displayablePoints,'score the actual paint display threshold');
        assert(displayed.points<=s.points&&displayed.colourSamples<=s.colourSamples,'displayed support must be a subset of retained samples');
        assert.equal(s.points,phase[mode].retained.points,'surface scorer must account for every retained point');
        assert.equal(s.colourSamples+s.referenceOccluded+s.referenceOffscreen+s.referenceUnknown,s.points,'surface RGB exclusions must be explicit');
        if(s.points)assert(Number.isFinite(s.medianCm)&&Number.isFinite(s.p95Cm),'nonempty surface references need finite distances');
        else assert.equal(s.medianCm,null,'an empty legacy negative control has no measured accuracy');
        if(mode==='stream')assert(s.colourSamples>100,'current publication needs useful RGB support');
        if(colourOnly&&mode==='stream'){assert(phase[mode].confidenceObservations>1000,'confidence must reach the actual accumulator');assert(phase[mode].meanImageQuality<.95,'experiment must exercise uncertain image samples');}
        const g=phase[mode].occupiedGeometry;
        assert(g.points>100&&Number.isFinite(g.medianCm)&&Number.isFinite(g.p95Cm),
          'complete occupied-map geometry needs nonempty finite scoring');
        assert(g.within4cm<=g.points&&g.beyond20cm<=g.beyond10cm,
          'occupied geometry error counts must be consistent');
      }
      assert(phase.stream.replicaVoxels>100,'paint review must include the received measured map');
      assert.equal(phase.stream.replicaVoxels,result.source.map.lastVoxels,'all phases must retain the complete latest map snapshot');
      if(phase.stream.display) {
        assert.equal(phase.stream.display.missingGeometryPixels,0,'painting must retain the complete measured-depth silhouette');
        assert.equal(phase.stream.display.height.directPaint.pixels,0,'height-only view cannot attribute pixels to camera paint');
        const paint=phase.stream.display.painted.directPaint;
        assert(paint.pixels>0&&paint.points>0&&paint.points<=phase.stream.displayablePoints,
          'final painted-pixel attribution needs real displayed samples');
      }
      assert(phase.stream.accepted > 1000, 'must paint useful data at every publication phase');
      assert(
        phase.stream.finalColouredCells >= maximumCells * 0.95,
        'publication phase must not collapse colour coverage',
      );
      if (phase.legacy.accepted > 1000)
        assert(
          phase.stream.depthConsistency >= phase.legacy.depthConsistency - 0.005,
          'coverage recovery must not materially reduce consistency',
        );
    }
    console.log(JSON.stringify(result, null, 2));
  } finally {
    await browser.close();
  }
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
