const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true});
 try{
  const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const r=await page.evaluate(async()=>{
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   const {surfaceCell}=await import('/js/mapping.js');
   const run=mode=>{
    const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});
    const good=s.keyframes[0];
    s._kfRecordRay(good,0,0,.11,.5,0,.075,1|(2<<1)|(2<<4));
    s.pose.x=.5;
    if(mode==='lost')s.mapLost=true;
    if(mode==='failed'){
     s.sensorConfig.d500Lidar360=true;s.lastD500Scan=[{distM:2,hit:false,relAngle:0}];
     s._lastGoodMatchS=0;s.scanMatch.ok=false;
    }
    if(mode==='absent'){s._lastGoodMatchS=0;s.scanMatch.ok=true;s.sensorConfig.d500Lidar360=false;s.lastD500Scan=null;}
    if(mode==='unreliable')s._createKeyframe();
    const pt=s._trailPoint();s.vioTrail.push(pt);
    if(mode==='unreliable')pt.kf.unreliable=true;
    s._rebuildGlobalMapFromKeyframes();
    const vm=s.voxelMap,col=vm.worldToCol(.5,0),cell=surfaceCell(vm,.5,0,.075);
    return {recordedTrust:pt.trusted,obstacle:vm.lo[cell],groundKnown:Number.isFinite(vm.groundZ[col])};
   };
   const loss=new MonocularIMUVSLAM();loss.reset({x:0,y:0,theta:0});
   loss.sensorConfig.d500Lidar360=true;loss.lastD500Scan=[{relAngle:0,distM:1,hit:true}];
   loss._matchFailStreak=10;loss._clockS=1;
   const before=loss.keyframes[0].rayCount;
   loss._updateRangeMapping(.1,null,null,loss.lastD500Scan,0,0);
   return {trusted:run('trusted'),lost:run('lost'),failed:run('failed'),unreliable:run('unreliable'),absent:run('absent'),
    lostRaysIgnored:loss.mapLost&&loss.keyframes[0].rayCount===before};
  });
  assert(r.trusted.recordedTrust&&r.trusted.obstacle<0&&r.trusted.groundKnown,'trusted traversal remains clearing evidence');
  for(const k of ['lost','failed','unreliable','absent'])assert(r[k].obstacle>7&&!r[k].groundKnown,k+' cannot carve ground through a real low obstacle during rebuild');
  assert(!r.lost.recordedTrust&&!r.failed.recordedTrust&&r.lostRaysIgnored);
  console.log('PASS rebuild preserves obstacles against untrusted trails and discards lost-pose keyframe rays',r);
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
