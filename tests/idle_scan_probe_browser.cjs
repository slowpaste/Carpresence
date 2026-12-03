const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{
 const b=await chromium.launch({channel:'chrome',headless:true});
 try{
  const p=await b.newPage();await p.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const result=await p.evaluate(async()=>{
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   const {LAYOUT}=await import('/js/vehicle-spec.js');
   const run=mode=>{
    const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});
    s.sensorConfig.d500Lidar360=mode!=='depth-only';
    const scan=Array.from({length:450},(_,i)=>{
     const a=i*Math.PI*2/450,c=Math.cos(a),sn=Math.sin(a),ox=LAYOUT.d500Centre[0];
     const d=Math.min((c>0?1-ox:-1-ox)/c,1/Math.abs(sn));
     return{relAngle:a,distM:d,hit:true};
    });
    if(mode==='partial')scan.partial=true;
    s.lastD500Scan=scan;
    for(let i=0;i<=80;i++){
     const v=-1+i*.025;for(const [x,y] of [[v,-1],[v,1],[-1,v],[1,v]])s.voxelMap.addHit(x,y,.142,8);
    }
    s.voxelMap.updateDerived();
    const fits=[],poses=[];
    for(let i=0;i<20;i++){
     s._clockS=i*.1;s.pose.v=mode==='moving'?.15:0;
     s._updateRangeMapping(.1,null,null,mode==='depth-only'?null:scan,0,0);
     if(s.scanMatch.attempted)fits.push(s._clockS);
     poses.push([s.pose.x,s.pose.y,s.pose.theta]);
    }
    return{fits,poses,lost:s.mapLost,failures:s._matchFailStreak};
   };
   return Object.fromEntries(['parked','moving','partial','depth-only'].map(m=>[m,run(m)]));
  });
  assert(result.parked.fits.length>=3&&result.parked.fits.length<=4,'idle scans are probed at a bounded cadence');
  assert(result.parked.fits.slice(1).every((t,i)=>t-result.parked.fits[i]>=.5-1e-9));
  assert(result.parked.poses.every(p=>p.every(v=>v===0)),'sub-threshold fits leave a parked pose untouched');
  assert.equal(result.moving.fits.length,20,'ordinary moving full scans retain their fit cadence');
  assert.equal(result.partial.fits.length,0);assert.equal(result['depth-only'].fits.length,0);
  assert(Object.values(result).every(r=>!r.lost&&r.failures===0));
  console.log('PASS idle cadence, rest dead bands, moving fits and partial/depth-only exclusion',JSON.stringify(result));
 }finally{await b.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
