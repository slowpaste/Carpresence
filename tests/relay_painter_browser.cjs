const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true});
 try{
  const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/paint-worker.html');
  const result=await page.evaluate(async()=>{
   const {RelayPainter}=await import('/js/relay-painter.js');
   const {decodePaintPacket}=await import('/js/paint-packet.js');
   const {brainStateSnapshot}=await import('/js/brain-link.js');
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   const {cameraPose,cameraCal}=await import('/js/camera-model.js');
   const source=new MonocularIMUVSLAM();source.reset({x:0,y:0,theta:0});
   const cal=cameraCal(),cam=cameraPose(source.pose,source.attitude);
   const point=cam.C.map((x,i)=>x+.8*cam.fwd[i]);
   // Any accidental invocation of the navigation pipeline in the worker fails the test.
   MonocularIMUVSLAM.prototype.processFrame=()=>{throw Error('Worker must never run SLAM');};
   const canvas=document.createElement('canvas');canvas.width=240;canvas.height=150;
   const ctx=canvas.getContext('2d');ctx.fillStyle='#dc3228';ctx.fillRect(0,0,240,150);
   const jpeg=new Uint8Array(await(await new Promise(r=>canvas.toBlob(r,'image/jpeg',1))).arrayBuffer());
   const run=async(delay,wrong=false)=>{
    const painter=new RelayPainter();
    const es=[];for(let t=0;t<=1500;t+=100)es.push({t,state:true});
    es.push({t:50+delay,frame:true});es.sort((a,b)=>a.t-b.t);
    const state=(t,extra={})=>({...brainStateSnapshot(source),pose:{...source.pose,x:t*.0001},
      mapFrame:'test-map',mapRevision:0,sensorTimeMs:1000+t,cameraCalibration:cal,
      paintScans:t===100?[{seq:1,sensorTimeMs:1050,ageMs:50,points:[...point,0,2]}]:[],...extra});
    for(const e of es){
     if(e.state)painter.onText(e.t,{type:'brain_state',data:state(e.t)});
     else await painter.onBinary(e.t,jpeg,{seq:1,sensorMs:wrong?1450:1050,exposure:true});
     painter.tick(e.t);
    }
    const before=decodePaintPacket(painter.snapshot());
    const stats={...painter.feed.stats};
    painter.onText(1600,{type:'brain_state',data:state(1600,{mapRevision:1})});
    const cleared=decodePaintPacket(painter.snapshot());
    return{points:[...before.points],meta:before.meta,stats,cleared:cleared.points.length,revision:cleared.meta.mapRevision,
      hist:painter.feed.hist.length,frames:painter.feed.frames.length,scans:painter.feed.scans.length};
   };
   const immediate=await run(0),delayed=await run(400),wrong=await run(400,true);
   const bounded=new RelayPainter({maxPoints:2});
   for(let i=0;i<5;i++)bounded.capture.points.add(0,i*.1,0,.1,200,40,20,1);
   bounded.tick(0);
   return{immediate,delayed,wrong,bounded:bounded.capture.points.n,retired:bounded.stats.retired};
  });
  assert(result.immediate.points.length>0);assert.deepEqual(result.delayed.points,result.immediate.points,'late arrival uses historical exposure pose/depth');
  assert.equal(result.wrong.points.length,0,'arrival time disguised as exposure must fail range matching');
  assert(result.delayed.stats.exposureMatched>0);assert.equal(result.delayed.cleared,0);assert.equal(result.delayed.revision,1);
  assert.equal(result.bounded,2);assert.equal(result.retired,3);
  console.log('PASS headless painter delayed exposure equivalence, mismatched-depth negative control, revision invalidation, cell budget and no navigation',JSON.stringify(result));
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
