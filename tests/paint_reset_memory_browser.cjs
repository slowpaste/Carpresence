// Measure capture-owned buffers after reset; no physical sensor/device is used.
const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
(async()=>{const browser=await chromium.launch({channel:'chrome',headless:true});try{
 const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
 const cdp=await page.context().newCDPSession(page);await cdp.send('HeapProfiler.collectGarbage');
 const heapBefore=await cdp.send('Runtime.getHeapUsage');
 const r=await page.evaluate(async()=>{
  const {SplatCapture}=await import('/js/splat-capture.js');const c=new SplatCapture();window.__resetCapture=c;
  const arrays=['lx','ly','z','r','g','b','w','anchor'];
  const bytes=()=>arrays.reduce((n,k)=>n+c.points[k].byteLength,0)+(c._worldCache?.points.buffer.byteLength||0);
  const original=c.points,initial=bytes(),rows=[];
  for(let round=0;round<3;round++){
   const anchors=Array.from({length:32},(_,i)=>({pose:{x:i*.001,y:0,theta:i*.01}}));c._anchors=anchors;c._kfArr=anchors;
   for(let i=0;i<200000;i++)c.points.add(i%32,(i%500)*.02-5,Math.floor(i/500)*.02-4,.1,i%256,80,120,1);
   const shown=c._worldPoints(.4);const samplesPreserved=[0,100000,199999].every(i=>{const a=i%32,lx=(i%500)*.02-5,ly=Math.floor(i/500)*.02-4;return Math.abs(shown[i*6]-(a*.001+lx*Math.cos(a*.01)-ly*Math.sin(a*.01)))<2e-6&&shown[i*6+3]===i%256;});const populated={points:c.points.n,shown:shown.length/6,samplesPreserved,capacity:c.points.cap,bytes:bytes()};
   const t=performance.now();c.clear();const clearMs=performance.now()-t;
   rows.push({populated,cleared:{points:c.points.n,capacity:c.points.cap,bytes:bytes(),cachedPoints:c._worldCache?.points.length||0,keyframes:c._kfArr?.length||0,index:c.points.index.size,clearMs}});
  }
  const released={worldCache:c._worldCache===null,keyframes:c._kfArr===null,sameAccumulator:c.points===original};
  const anchor={pose:{x:0,y:0,theta:0}};c._kfArr=[anchor];c._anchorIndex(anchor);
  c.points.add(0,25,-25,.1,12,34,56,1);const fresh=Array.from(c._worldPoints(.4));
  const {MonocularIMUVSLAM}=await import('/js/vslam.js');
  const {cameraPose}=await import('/js/splat-capture.js');
  const slam=new MonocularIMUVSLAM(),capture=new SplatCapture(),frame=document.createElement('canvas');
  frame.width=240;frame.height=150;const ctx=frame.getContext('2d');
  const paint=(t,id,color)=>{const cam=cameraPose(slam.pose,slam.attitude);slam.lastScanWorld=[...cam.C.map((v,i)=>v+.8*cam.fwd[i]),0,2];ctx.fillStyle=color;ctx.fillRect(0,0,240,150);capture.update(frame,slam,{t,frameId:id});};
  paint(0,1,'#ff0000');capture.clear();const explicit=capture.generation;paint(.2,2,'#00ff00');
  const resumed=capture.generation===explicit&&capture._worldPoints(.4).length===6&&capture._worldPoints(.4)[4]===255;
  slam.reset({x:0,y:0,theta:0});paint(.4,3,'#0000ff');
  const replaced=capture.generation===explicit+1&&capture._kfArr===slam.keyframes&&capture._worldPoints(.4)[5]===255;
  return {initial,rows,released,fresh,resumed,replaced};
 });
 await cdp.send('HeapProfiler.collectGarbage');const heapAfter=await cdp.send('Runtime.getHeapUsage');
 const report={...r,heapBefore,heapAfter};fs.mkdirSync('runs',{recursive:true});fs.writeFileSync('runs/paint-reset-memory.json',JSON.stringify(report,null,2));console.log(JSON.stringify(report));
 for(const row of r.rows){assert.equal(row.populated.points,200000);assert.equal(row.populated.shown,200000);assert(row.populated.samplesPreserved,'buffer growth must preserve active geometry and RGB');assert.equal(row.cleared.points,0);assert.equal(row.cleared.index,0);assert.equal(row.cleared.bytes,r.initial,'clear must release grown buffers immediately');}
 assert(Object.values(r.released).every(Boolean),'clear must release stale geometry/keyframe caches while retaining accumulator identity');
 assert(r.resumed&&r.replaced,'fresh real image updates must recover once after explicit and implicit map resets');
 assert.deepEqual(r.fresh.slice(3),[12,34,56]);assert.equal(r.fresh[0],25);assert.equal(r.fresh[1],-25);
 console.log('PASS repeated large capture resets, owned-buffer release and fresh extended-coordinate reuse');
 }finally{await browser.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
