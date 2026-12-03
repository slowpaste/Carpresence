// Preserve real measured paint for LOOP_OK; quarantine actual coordinate revisions.
const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
(async()=>{const browser=await chromium.launch({channel:'chrome',headless:true});try{
 const page=await browser.newPage();
 if(process.argv.includes('--legacy')){
  for(const [file,before,after] of [
   ['range-paint-stream.js','(this.loops !== loops && (revision === null || loops < this.loops))','this.loops !== loops'],
   ['live-colour.js','modeChanged || revisionChanged || (loopChanged && (!hasRevision || d.loopClosureCount < this._loops))','modeChanged || revisionChanged || loopChanged']
  ]){const text=fs.readFileSync(require.resolve('../public/js/'+file),'utf8');assert(text.includes(before));await page.route('**/js/'+file,r=>r.fulfill({contentType:'application/javascript',body:text.replace(before,after)}));}
 }
 await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
 const r=await page.evaluate(async()=>{
  const {MonocularIMUVSLAM}=await import('/js/vslam.js');
  const {SplatCapture,cameraPose}=await import('/js/splat-capture.js');
  const {RangePaintStream}=await import('/js/range-paint-stream.js');
  const {LiveColourFeed}=await import('/js/live-colour.js');
  const {brainStateSnapshot}=await import('/js/brain-link.js');
  const source=new MonocularIMUVSLAM(),replica=new MonocularIMUVSLAM();source.reset({x:0,y:0,theta:0});source._createKeyframe();
  const c=new SplatCapture(),feed=new LiveColourFeed(c),stream=new RangePaintStream();
  const canvas=document.createElement('canvas');canvas.width=240;canvas.height=150;const ctx=canvas.getContext('2d');ctx.fillStyle='#dc3228';ctx.fillRect(0,0,240,150);
  const cam=cameraPose(source.pose,source.attitude),p=cam.C.map((v,i)=>v+.8*cam.fwd[i]);
  const state=(at,scans=[])=>({...brainStateSnapshot(source),sensorTimeMs:1000+at,mapFrame:'loop-test',paintScans:scans});
  feed.onState(0,state(0));source.rangeFrameId=1;source.lastScanWorld=[...p,0,2];stream.collect(source,50,1050,'loop-test');
  feed.onState(100,state(100,stream.snapshot(source,100,'loop-test')));feed.onFrame(50,canvas,{seq:1,sensorMs:1050,exposure:true});feed.tick(1000,replica);
  const before=Array.from(c._worldPoints(.4)),weight=c.points.w[0];
  source.rangeFrameId=2;stream.collect(source,160,1160,'loop-test');feed.onFrame(160,canvas,{seq:2,sensorMs:1160,exposure:true});
  const poses=JSON.stringify(source.keyframes.map(k=>k.pose));
  source._recordLoopClosure({i:0,j:1,corrM:.002,corrRad:.001},0,'LOOP_OK');
  const unchanged=source.mapRevision===0&&JSON.stringify(source.keyframes.map(k=>k.pose))===poses;
  const kept=stream.snapshot(source,180,'loop-test');feed.onState(180,state(180,kept));
  const after=Array.from(c._worldPoints(.4)),history=feed.hist.length,queued=feed.frames.length;
  feed.tick(1100,replica);const nextPaint=c.points.w[0]>weight;
  source.rangeFrameId=3;stream.collect(source,190,1190,'loop-test');
  source._optimizeAndRebuild({sync:true});const dropped=stream.snapshot(source,210,'loop-test').length;
  feed.onState(210,state(210));const corrected=c.points.n===0&&feed.hist.length===1&&feed.frames.length===0;
  stream.collect(source,220,1220,'loop-test');const noReplay=stream.frames.length===0;
  source.rangeFrameId=4;stream.collect(source,230,1230,'loop-test');const fresh=stream.snapshot(source,240,'loop-test').length;
  let legacyClears=0;const legacy=new LiveColourFeed({clear:()=>legacyClears++});
  legacy.onState(0,{pose:{x:0,y:0,theta:0},loopClosureCount:0});legacy.onState(100,{pose:{x:0,y:0,theta:0},loopClosureCount:1});
  let modeClears=0;const modes=new LiveColourFeed({clear:()=>modeClears++});
  modes.onState(0,{pose:{x:0,y:0,theta:0},loopClosureCount:0,mapRevision:0});
  modes.onState(100,{pose:{x:0,y:0,theta:0},loopClosureCount:0});
  modes.onState(200,{pose:{x:0,y:0,theta:0},loopClosureCount:0,mapRevision:0});
  let rollbackClears=0;const rollback=new LiveColourFeed({clear:()=>rollbackClears++});
  rollback.onState(0,{pose:{x:0,y:0,theta:0},loopClosureCount:2,mapRevision:0});
  rollback.onState(100,{pose:{x:0,y:0,theta:0},loopClosureCount:1,mapRevision:0});
  return {rollbackClears,points:before.length/6,unchanged,preserved:before.length===after.length&&before.every((v,i)=>Object.is(v,after[i])),kept:kept.length,history,queued,nextPaint,dropped,corrected,noReplay,fresh,legacyClears,modeClears};
 });
 console.log(JSON.stringify(r));assert(r.points>0&&r.unchanged);assert(r.preserved&&r.kept===1&&r.history===3&&r.queued===1&&r.nextPaint,'LOOP_OK must preserve colors and queued observations');
 assert(r.dropped===0&&r.corrected&&r.noReplay&&r.fresh===1,'actual revisions must clear and wait for fresh ranges');
 assert.equal(r.rollbackClears,1,'a backwards counter cannot be treated as a consistent new loop');assert.equal(r.legacyClears,1);assert.equal(r.modeClears,2,'metadata capability changes must invalidate conservatively');
 console.log('PASS consistent-loop paint continuity, actual revision quarantine and legacy fallback');
 }finally{await browser.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
