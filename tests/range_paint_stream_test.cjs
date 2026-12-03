const assert = require('node:assert/strict');
const { pathToFileURL } = require('node:url');
const path = require('node:path');
(async () => {
  const { RangePaintStream } = await import(
    pathToFileURL(path.resolve(__dirname, '../public/js/range-paint-stream.js'))
  );
  const slam = { keyframes: [], loopClosures: [], mapRevision: 0, rangeFrameId: 0, lastScanWorld: [] };
  const stream = new RangePaintStream();
  for (let i = 1; i <= 4; i++) {
    slam.rangeFrameId = i;
    slam.lastScanWorld = [0.123456, 0, 0.1, 2, i % 3, 1, 0, 0.1, 2, 3];
    stream.collect(slam, i * 25, 1000 + i * 25, 'a');
    stream.collect(slam, i * 25, 1000 + i * 25, 'a');
  }
  const frames = stream.snapshot(slam, 110, 'a');
  assert.equal(frames.length, 4, 'same stationary geometry still has four unique observations');
  assert.deepEqual(
    frames.map((f) => f.sensorTimeMs),
    [1025, 1050, 1075, 1100],
  );
  assert(
    frames.every((f) => f.points.length === 5 && f.points[0] === 0.123),
    'only measured sources, quantized once',
  );
  assert.equal(new Set(frames.map((f) => f.seq)).size, 4);
  assert.equal(stream.snapshot(slam, 120, 'a').length, 0, 'publishing cannot replay old data');
  slam.rangeFrameId++;
  stream.collect(slam, 130, 1130, 'a');
  slam.mapRevision++;
  assert.equal(stream.snapshot(slam, 140, 'a').length, 0, 'map optimization invalidates queued world coordinates');
  stream.collect(slam, 150, 1150, 'a');
  assert.equal(stream.frames.length, 0, 'discard pre-correction current cloud too');
  slam.rangeFrameId++;
  stream.collect(slam, 160, 1160, 'a');
  assert.equal(stream.snapshot(slam, 170, 'a').length, 1);
  slam.rangeFrameId++;
  stream.collect(slam, 180, 1180, 'a');
  assert.equal(stream.snapshot(slam, 500, 'a').length, 0, 'old observations expire');
  const bounded = new RangePaintStream({ maxFrames: 2, maxPoints: 2 });
  for (let i = 1; i <= 5; i++) {
    slam.rangeFrameId = i;
    bounded.collect(slam, 500 + i, 1500 + i, 'a');
  }
  assert.equal(bounded.frames.length, 2);
  assert.equal(bounded.stats.overflow, 3);
  assert.equal(bounded.snapshot(slam, 510, 'b').length, 0, 'map epoch change discards old data');
  const lossSlam = {keyframes:[],loopClosures:[],mapRevision:0,rangeFrameId:1,lastScanWorld:[.1,0,.1,2,0]};
  const quarantine = new RangePaintStream();
  quarantine.collect(lossSlam,0,1000,'loss');
  lossSlam.mapLost=true;lossSlam.rangeFrameId=2;lossSlam.lastScanWorld=[.9,0,.1,2,0];
  quarantine.collect(lossSlam,20,1020,'loss');
  assert.equal(quarantine.frames.length,0,'declared loss must discard queued and new range paint');
  lossSlam.mapLost=false;quarantine.collect(lossSlam,30,1030,'loss');
  assert.equal(quarantine.snapshot(lossSlam,40,'loss').length,0,'recovery cannot resurrect the lost generation');
  lossSlam.rangeFrameId=3;lossSlam.lastScanWorld=[.2,0,.1,2,0];
  quarantine.collect(lossSlam,50,1050,'loss');
  const fresh=quarantine.snapshot(lossSlam,60,'loss');assert.equal(fresh.length,1);assert.equal(fresh[0].points[0],.2);
  lossSlam.rangeFrameId=4;quarantine.collect(lossSlam,70,1070,'loss');lossSlam.mapLost=true;
  assert.equal(quarantine.snapshot(lossSlam,80,'loss').length,0,'publishing during loss also quarantines pending frames');
  lossSlam.mapLost=false;quarantine.collect(lossSlam,90,1090,'loss');
  assert.equal(quarantine.frames.length,0);assert(quarantine.stats.invalidated>=2);
  const backwards={keyframes:[],loopClosures:[{},{}],mapRevision:0,rangeFrameId:1,lastScanWorld:[.1,0,.1,2,0]};
  const rollback=new RangePaintStream();rollback.collect(backwards,0,1000,'rollback');backwards.loopClosures.pop();
  assert.equal(rollback.snapshot(backwards,10,'rollback').length,0,'a backwards loop counter is a possible reset');
  const legacySlam={keyframes:[],loopClosures:[],rangeFrameId:1,lastScanWorld:[.1,0,.1,2,0]};
  const legacy=new RangePaintStream();legacy.collect(legacySlam,0,1000,'legacy');legacySlam.loopClosures.push({});
  assert.equal(legacy.snapshot(legacySlam,10,'legacy').length,0,'legacy source must retain loop-count invalidation');
  const schema={...legacySlam,keyframes:[],loopClosures:[],mapRevision:0};const modes=new RangePaintStream();
  modes.collect(schema,0,1000,'schema');delete schema.mapRevision;
  assert.equal(modes.snapshot(schema,10,'schema').length,0,'missing revision cannot reuse revision-aware queued coordinates');
  schema.rangeFrameId++;modes.collect(schema,20,1020,'schema');schema.mapRevision=0;
  assert.equal(modes.snapshot(schema,30,'schema').length,0,'adding revision metadata establishes a fresh source baseline');
  console.log(
    'PASS range stream: every observation once, timestamps, provenance, rounding, correction/epoch invalidation, age and size bounds',
  );
})().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
