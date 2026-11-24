// Actual offline replay and VisualFrames, including a guard-bypass negative control.
const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
(async()=>{
 const source=fs.readFileSync('public/js/replay.js','utf8');
 const marker='dt, sensors, cameraFrame);';assert.equal(source.split(marker).length,2);
 const old=source.replace(marker,'dt, sensors);');
 const b=await chromium.launch({channel:'chrome',headless:true});
 try{
  const page=await b.newPage();
  await page.route('**/js/replay-camera-legacy.js',r=>r.fulfill({contentType:'application/javascript',body:old}));
  await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const result=await page.evaluate(async()=>{
   const {replayRun}=await import('/js/replay.js'),{replayRun:legacy}=await import('/js/replay-camera-legacy.js');
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   let calls=0;const track=MonocularIMUVSLAM.prototype._trackAndDetectFeatures;
   MonocularIMUVSLAM.prototype._trackAndDetectFeatures=function(...args){calls++;return track.apply(this,args);};
   const events=({stamped=true,replayed=true,stale=false}={})=>{
    const out=[];
    for(let i=0;i<18;i++){
     const t=1000000+i*33,ts=100+i*.033;
     out.push({t,m:{type:'imu',data:{t:ts,gyro:{x:0,y:0,z:0},accel:{x:0,y:0,z:9.81}}}});
     if(i%6===0||replayed&&i===7){
      const sample=i===7?0:i;
      out.push({t,k:'frame',f:`frames/${sample}.jpg`,...(stamped?{ts:100+sample*.033-(stale?1:0)}:{})});
     }
    }
    return out;
   };
   const run=async(fn,opts,cfg={})=>{
    let decoded=0,closed=0;const before=calls;
    const load=async()=>{
     decoded++;const c=document.createElement('canvas');c.width=160;c.height=100;
     const ctx=c.getContext('2d');ctx.fillStyle='#fff';ctx.fillRect(0,0,160,100);
     for(let i=0;i<25;i++){ctx.fillStyle=i%2?'#f00':'#000';ctx.fillRect(i%5*30,Math.floor(i/5)*18,10,10);}
     const bmp=await createImageBitmap(c),close=bmp.close.bind(bmp);
     bmp.close=()=>{closed++;close();};return bmp;
    };
    const r=await fn(events(opts),load,cfg);return{camera:r.stats.camera,scoreCamera:r.score.camera,decoded,closed,klt:calls-before};
   };
   const stamped=await run(replayRun,{}),bypass=await run(legacy,{});
   const legacyArrival=await run(replayRun,{stamped:false,replayed:false});
   const stale=await run(replayRun,{stale:true}),disabled=await run(replayRun,{}, {camera:false});
   let failureClosed=0,n=0;
   try{await replayRun(events(),async()=>{
    if(n++)throw Error('decode test failure');
    const c=document.createElement('canvas');c.width=160;c.height=100;const b=await createImageBitmap(c),close=b.close.bind(b);
    b.close=()=>{failureClosed++;close();};return b;
   });}catch(e){if(e.message!=='decode test failure')throw e;}
   return{stamped,bypass,legacyArrival,stale,disabled,failureClosed};
  });
  assert.equal(result.stamped.camera.frames,3);assert.equal(result.stamped.klt,3);
  assert(result.stamped.camera.repeated>3&&result.stamped.camera.outOfOrder>0);
  assert(Math.abs(result.stamped.camera.intervalMs-198)<1e-6);
  assert(result.bypass.camera.frames>result.stamped.camera.frames*3,'negative control reproduces repeated cached-image processing');
  assert.equal(result.legacyArrival.camera.frames,3);assert.equal(result.legacyArrival.klt,3);
  assert.equal(result.stale.camera.frames,0);assert(result.stale.camera.stale>0);
  assert.equal(result.disabled.decoded,0);assert.equal(result.disabled.klt,0);
  for(const r of [result.stamped,result.bypass,result.legacyArrival,result.stale]){
   assert.equal(r.closed,r.decoded,'every owned bitmap must be released');assert.deepEqual(r.scoreCamera,r.camera);
  }
  assert.equal(result.failureClosed,1,'decode failure releases the previous frame');
  console.log('PASS replay exposure timing, cached-frame identity, stale/backwards rejection, legacy fallback and bitmap lifetime',JSON.stringify(result));
 }finally{await b.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
