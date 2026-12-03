const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
(async()=>{
 const legacy=process.argv.includes('--legacy');
 const browser=await chromium.launch({channel:'chrome',headless:true});
 try {
  const page=await browser.newPage(),errors=[];page.on('pageerror',e=>errors.push(e.message));
  if(legacy){
   let source=fs.readFileSync(require.resolve('../public/js/live-colour.js'),'utf8');
   for(const guard of ['stamp && this._frameSeen.has(id)','stamp?.exposure && stamp.sensorMs <= this._lastPaintedExposureMs',"clock === 'sensorMs' && target <= this._lastPaintedExposureMs"]){
    assert(source.includes('if ('+guard+')'));source=source.replace('if ('+guard+')','if (false)');
   }
   await page.route('**/js/live-colour.js',r=>r.fulfill({contentType:'application/javascript',body:source}));
  }
  await page.goto((process.argv[2]?.startsWith('http')?process.argv[2]:'http://127.0.0.1:18081')+'/brain.html');
  const result=await page.evaluate(async()=>{
   const {LiveColourFeed}=await import('/js/live-colour.js'),{SplatCapture,cameraPose}=await import('/js/splat-capture.js');
   const capture=new SplatCapture(),feed=new LiveColourFeed(capture),pose={x:0,y:0,z:0,theta:0};
   const v={pose,attitude:{pitch:0,roll:0},logOdds:new Float32Array(512*512).fill(-1),
    gridOriginX:0,gridOriginY:0,voxelMap:{groundAt:()=>0}};
   const cam=cameraPose(pose,v.attitude),point=cam.C.map((x,k)=>x+cam.fwd[k]);
   const image=color=>{const c=document.createElement('canvas');c.width=240;c.height=150;
    c.getContext('2d').fillStyle=color;c.getContext('2d').fillRect(0,0,240,150);return c;};
   const red=image('#ff0000'),blue=image('#0000ff'),green=image('#00ff00');
   const stamp=(seq,sensorMs)=>({seq,sensorMs,epochMs:1700000000000+sensorMs,exposure:true});
   let seq=0,mapFrame='phone';
   const state=(sensorMs,scanMs=null)=>feed.onState(sensorMs+500,{pose,attitude:v.attitude,sensorTimeMs:sensorMs,
    mapFrame,mapRevision:0,loopClosureCount:0,paintScans:scanMs===null?[]:[{seq:++seq,
      ageMs:sensorMs-scanMs,sensorTimeMs:scanMs,points:[...point,2,0]}]});
   const snap=()=>({ticks:capture.stats.colourTicks,n:capture.points.n,w:capture.points.w[0],points:Array.from(capture._pointList())});
   state(900);state(1050,1000);state(1150,1100);
   feed.onFrame(1000,red,stamp(1,1000));feed.tick(1900,v);
   feed.onFrame(1300,blue,stamp(2,1100));feed.tick(2200,v);
   const before=snap();
   state(1200,1000);feed.onFrame(1600,red,stamp(1,1000));feed.tick(2500,v);
   const replay=snap();
   state(1250,1050);feed.onFrame(1900,red,stamp(99,1050));feed.tick(2800,v);
   const backwards=snap();
   // A future image cannot displace a usable due frame or poison subsequent input.
   state(1350,1300);state(1450);
   feed.onFrame(2200,green,stamp(3,1300));feed.onFrame(2201,red,stamp(4,50000));feed.tick(3200,v);
   const afterFuture=snap();
   state(1550,1500);feed.onFrame(3300,blue,stamp(5,1500));feed.tick(4300,v);
   const recovered=snap();
   // Two reversed arrivals while both are pending still keep the newer exposure.
   state(1750,1700);state(1850,1800);
   feed.onFrame(4400,green,stamp(6,1800));feed.onFrame(4401,red,stamp(7,1700));feed.tick(5400,v);
   const queued=snap(),stats={...feed.stats};
   feed.reset();state(1900);state(2000);
   feed.onFrame(5500,red,stamp(8,1750));const resetQueue=feed.frames.length;
   // Real sensor-clock rollback, including a map-frame transition, admits fresh IDs again.
   feed.reset();mapFrame='rebooted-phone';state(100);state(200,150);feed.onFrame(5700,red,stamp(1,150));feed.tick(6700,v);
   const restarted=snap();
   const bounded=new LiveColourFeed({clear(){},update(){}});
   for(let i=0;i<500;i++)bounded.onFrame(i,red,stamp(i,i));
   // Unstamped old recordings still use arrival-time matching.
   const legacyCalls=[],old=new LiveColourFeed({clear(){},update(...args){legacyCalls.push(args)}});
   old.onState(100,{pose});old.onFrame(120,red);old.onState(200,{pose});old.tick(1100,v);
   let initialCalls=0;const initial=new LiveColourFeed({clear(){},update(){initialCalls++}});
   initial.onFrame(100,red,stamp(1,1000));
   initial.onState(200,{pose,sensorTimeMs:900,mapFrame:'initial'});
   initial.onState(300,{pose,sensorTimeMs:1100,mapFrame:'initial'});initial.tick(1100,v);
   return {before,replay,backwards,afterFuture,recovered,queued,stats,resetQueue,restarted,
    seen:bounded._frameSeen.size,queue:bounded.frames.length,legacyCalls:legacyCalls.length,initialCalls};
  });
  assert.equal(result.before.n,1,'fixture must color a real measured point');
  assert.equal(result.before.ticks,2);
  if(legacy){assert(result.replay.w>result.before.w,'bypass must reproduce duplicate color evidence');assert(result.backwards.w>result.replay.w);}
  else {
   assert.deepEqual(result.replay,result.before,'duplicate exposure cannot alter geometry, RGB or weight');
   assert.deepEqual(result.backwards,result.before,'earlier exposure with a new ID cannot repaint');
   assert.equal(result.afterFuture.ticks,3);assert.equal(result.recovered.ticks,4);assert.equal(result.queued.ticks,5);
   assert.equal(result.stats.repeated,1);assert.equal(result.stats.outOfOrder,2);assert.equal(result.resetQueue,0);
   assert.equal(result.restarted.n,1);assert.equal(result.restarted.ticks,result.queued.ticks+1);
   assert(result.seen<=128&&result.queue<=16);assert.equal(result.legacyCalls,1);
   assert.equal(result.initialCalls,1,'images before the first phone pose remain matchable');
  }
  assert.deepEqual(errors,[]);console.log('PASS '+(legacy?'legacy duplicate/reordered painting reproduced':'camera replay, ordering, future stamps, recovery, reset, epoch, legacy and bounded queues'),JSON.stringify(result));
 } finally {await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
