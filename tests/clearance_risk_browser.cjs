const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true});
 try{
  const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const r=await page.evaluate(async()=>{
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   const {surfaceCell}=await import('/js/mapping.js');
   const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});s._clockS=.1;
   const rays=Array.from({length:450},(_,i)=>({relAngle:2*Math.PI*i/450,distM:2,hit:false}));
   s.sensorConfig.d500Lidar360=true;s.lastD500Scan=rays;s._lastGoodMatchS=0;s.pose.v=.15;
   s.voxelMap.addHit(0,0,.075,14);s.voxelMap.updateDerived();
   const cell=surfaceCell(s.voxelMap,0,0,.075),col=s.voxelMap.worldToCol(0,0);
   s._updateRangeMapping(.1,null,null,rays,0,0);
   const failed={lost:s.mapLost,failures:s._matchFailStreak,obstacle:s.voxelMap.lo[cell],
    groundUnknown:Number.isNaN(s.voxelMap.groundZ[col]),risk:s.voxelMap.clearanceRisk[col]};
   const policy=new MonocularIMUVSLAM();policy.sensorConfig.frontTof8x8=false;
   const currentCost=policy.navigationClearanceCost();policy.sensorConfig.frontTof8x8=true;
   const frontCost=policy.navigationClearanceCost();policy.sensorConfig.frontTof8x8=false;policy.rangeStats.depth=1;
   const pastDepthCost=policy.navigationClearanceCost();policy.driveConfig.lowClearanceCost=0;
   const overrideCost=policy.navigationClearanceCost();
   const p=new MonocularIMUVSLAM();p.reset({x:0,y:0,theta:0});
   p.driveConfig.lowClearanceCost=2;p.voxelMap.clearanceRisk.fill(.25);
   p.planPathTo(1,0);const job=p._navSearch;p.computeAutonomyCommand(.01);
   p.voxelMap.clearanceRisk.fill(1);
   const frozen=job.riskGrid!==p.voxelMap.clearanceRisk&&job.riskGrid.every(v=>v===.25)&&job.traversalRisk(.2,0,0)===.25;
   p.clearGoal();return {failed,frozen,policy:{currentCost,frontCost,pastDepthCost,overrideCost},stopped:p.lastCmdThrottle===0};
  });
  assert.equal(r.failed.lost,false);assert.equal(r.failed.failures,1);
  assert.equal(r.failed.obstacle,14,'a first failed match must not clear a real low obstacle');
  assert(r.failed.groundUnknown&&r.failed.risk===1,'untrusted predicted footprint cannot establish ground/clearance');
  assert(r.frozen&&r.stopped);assert.deepEqual(r.policy,{currentCost:0,frontCost:2,pastDepthCost:2,overrideCost:0});console.log('PASS pre-loss footprint trust and immutable planning-risk snapshot',r);
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
