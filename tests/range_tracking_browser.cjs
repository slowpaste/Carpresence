const {chromium} = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({channel:'chrome',headless:true});
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081') + '/brain.html');
    const r = await page.evaluate(async () => {
      const {MonocularIMUVSLAM} = await import('/js/vslam.js');
      const run = (mode) => {
        const s = new MonocularIMUVSLAM();
        const scan = Array.from({length:450}, (_,i) => ({relAngle:2*Math.PI*i/450, distM:2, hit:false}));
        s.sensorConfig.d500Lidar360 = true; s.lastD500Scan = scan;
        s.pose.v = mode === 'stationary' ? 0 : .15;
        s._lastGoodMatchS = mode === 'bootstrap' ? null : 0;
        s.scanMatch.ok = true;
        if (mode === 'partial') scan.partial = true;
        for (let i=0;i<12;i++) {
          s._clockS = (i+1)*.1;
          s._updateRangeMapping(.1, null, mode === 'tof-only' ? {front:{relAngle:0,distM:.2,hit:true}} : null,
            mode === 'tof-only' ? null : scan, 0, 0);
        }
        return {failures:s._matchFailStreak,lost:s.mapLost,ok:s.scanMatch.ok};
      };
      return Object.fromEntries(['full','partial','tof-only','stationary','bootstrap'].map(k=>[k,run(k)]));
    });
    assert(r.full.failures >= 10 && r.full.lost && !r.full.ok, 'unusable full scans lose established tracking');
    for (const k of ['partial','tof-only','stationary','bootstrap']) {
      assert.equal(r[k].failures,0,k);assert.equal(r[k].lost,false,k);
    }
    console.log('PASS missing lidar geometry invalidates stale localization; partial/depth-only/parked/bootstrap controls',r);
  } finally {await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
