const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true});
 try{
  const page=await browser.newPage();
  await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const r=await page.evaluate(async()=>{
   const {MonocularIMUVSLAM,GRID_DIM}=await import('/js/vslam.js');
   const measure=(tof,height)=>{
    const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});
    s.sensorConfig.frontTof8x8=tof;s.driveConfig.lowClearanceCost=undefined;
    const {gx,gy}=s._worldToGrid(1,1),i=gy*GRID_DIM+gx,col=s.voxelMap.worldToCol(1,1);
    s.logOdds[i]=1;s.voxelMap.groundZ[col]=0;s.voxelMap.maxZ[col]=height;
    const f=s._refreshNavField();
    return {clearance:f.dist[f.cellOf(1,1)],cost:s.navigationClearanceCost()};
   };
   return {tofBump:measure(true,.06),tofWall:measure(true,.12),lidarBump:measure(false,.06)};
  });
  assert(r.tofBump.clearance>0,'low ToF returns should not block the route');
  assert.equal(r.tofBump.cost,0,'uncertain front-depth clearance should not add a route penalty');
  assert.equal(r.tofWall.clearance,0,'obstacles reaching the lidar-height band must remain blocked');
  assert.equal(r.lidarBump.clearance,0,'lidar-only baseline keeps its existing low obstacle policy');
  console.log('PASS ToF low-height noise is non-blocking while lidar-height obstacles and lidar-only behavior remain guarded',r);
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
