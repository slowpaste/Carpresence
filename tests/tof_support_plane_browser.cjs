const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{const browser=await chromium.launch({channel:'chrome',headless:true});try{
 const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
 const result=await page.evaluate(async()=>{
  const {MonocularIMUVSLAM}=await import('/js/vslam.js');
  const {LAYOUT,SPEC}=await import('/js/vehicle-spec.js');
  const {surfaceCell}=await import('/js/mapping.js');
  const zones=[];
  // Independent ray/floor intersections in the body frame. This same plane tilts
  // with the vehicle on a ramp; mapper receives only depths and estimated attitude.
  for(let row=4;row<8;row++)for(let col=0;col<8;col++){
   const tx=Math.tan(((col+.5)/8-.5)*SPEC.tof8FovDeg*Math.PI/180);
   const ty=Math.tan(((row+.5)/8-.5)*SPEC.tof8FovDeg*Math.PI/180);
   const dz=(-Math.sin(LAYOUT.tof8x8PitchDownRad)-ty*Math.cos(LAYOUT.tof8x8PitchDownRad))/Math.hypot(tx,ty,1);
   zones.push({row,col,distM:-LAYOUT.tof8x8[2]/dz});
  }
  const ramps=[];
  for(const [pitch,roll] of [[0,0],[.17,0],[-.17,0],[0,.12],[.17,-.12],[-.17,.12]]){
   const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});s.sensorConfig.d500Lidar360=false;s.tofAssistEnabled=true;
   Object.assign(s.attitude,{pitch,roll});
   s._updateRangeMapping(.1,zones,null,null,pitch,roll);
   const classes=s.lastScanWorld.filter((_,i)=>i%5===3);
   const ground=s.voxelMap.groundZ.filter(Number.isFinite);
   const occupied=s.logOdds.filter(v=>v>.75).length;
   ramps.push({pitch,roll,classes,groundMin:Math.min(...ground),groundMax:Math.max(...ground),occupied,rejected:s.mapStats.tofBelowSupport||0});
  }
  const rejected=new MonocularIMUVSLAM();rejected.reset({x:0,y:0,theta:0});rejected.sensorConfig.d500Lidar360=false;rejected.tofAssistEnabled=true;
  const bad=[{row:4,col:3,distM:1.1}];
  rejected._collectRays(bad,null,null);
  const ray=[...rejected._rays.slice(0,8)],cell=surfaceCell(rejected.voxelMap,ray[3],ray[4],ray[5]);
  rejected._updateRangeMapping(.1,bad,null,null,0,0);
  const rejection={count:rejected.mapStats.tofBelowSupport,points:rejected.lastScanWorld.length,
   rays:rejected.keyframes[0].rayCount,endpoint:rejected.voxelMap.lo[cell],overlay:rejected.projectedTofZones[0].rejected,
   ground:rejected.voxelMap.groundZ[rejected.voxelMap.worldToCol(ray[3],ray[4])],guard:rejected._frontRangeHits.size};
  const low=new MonocularIMUVSLAM();low.reset({x:0,y:0,theta:0});low.sensorConfig.d500Lidar360=false;low.tofAssistEnabled=true;
  const zone={...zones.find(z=>z.row===5&&z.col===3)};zone.distM*=(LAYOUT.tof8x8[2]-.03)/LAYOUT.tof8x8[2];
  low._updateRangeMapping(.1,[zone],null,null,0,0);
  const tilted=new MonocularIMUVSLAM();tilted.reset({x:0,y:0,theta:0});tilted.sensorConfig.d500Lidar360=false;tilted.tofAssistEnabled=true;
  tilted.attitude.pitch=.17;
  tilted._updateRangeMapping(.1,[{row:3,col:3,distM:.6}],null,null,.17,0);
  return{ramps,rejection,lowClasses:low.lastScanWorld.filter((_,i)=>i%5===3),lowGuard:low._frontRangeHits.size,
   tiltOnlyClasses:tilted.lastScanWorld.filter((_,i)=>i%5===3),tiltOnlyGuard:tilted._frontRangeHits.size};
 });
 for(const r of result.ramps){assert.equal(r.rejected,0);assert.equal(r.classes.length,32);assert(r.classes.every(c=>c===1),'floor must stay floor on tilted local support plane');assert.equal(r.occupied,0,'ramp floor must not block navigation');}
 assert(result.ramps[1].groundMax-result.ramps[1].groundMin>.03,'ground must actually vary spatially on the ramp');
 assert.equal(result.rejection.count,1);assert.equal(result.rejection.points,0);assert.equal(result.rejection.rays,0);
 assert.equal(result.rejection.endpoint,0,'rejected return must not carve free space or insert a hit');
 assert(Number.isNaN(result.rejection.ground));assert(result.rejection.overlay);assert.equal(result.rejection.guard,0);
 assert.deepEqual(result.lowClasses,[2]);assert.equal(result.lowGuard,1,'real low obstacle still triggers front protection');
 assert.deepEqual(result.tiltOnlyClasses,[2]);assert.equal(result.tiltOnlyGuard,1,'tilt without broad measured floor support must not hide an obstacle');
 console.log('PASS local ramp ground, uphill/downhill/cross-slope, below-support quarantine and 3 cm obstacle protection',JSON.stringify(result));
}finally{await browser.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
