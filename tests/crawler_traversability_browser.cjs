const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{const b=await chromium.launch({channel:'chrome',headless:true});try{
 const p=await b.newPage();await p.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
 const r=await p.evaluate(async()=>{
  const {CrawlerTraversability}=await import('/js/crawler-traversability.js');
  const {MonocularIMUVSLAM}=await import('/js/vslam.js');
  const pose={x:0,y:0,z:0,theta:0},grid=(height,slope=0)=>Array.from({length:32},(_,i)=>{
    const row=Math.floor(i/8),col=i%8,x=.15+row*.05,y=(col-3.5)*.03;
    return {x,y,z:height+slope*x,row,col};});
  const check=(pts,top,age=0)=>{const t=new CrawlerTraversability();t.observe(pts,pose,0,0,0,.05);
    return t.permits(.225,.025,top,pose,0,0,age,.05);};
  const s=new MonocularIMUVSLAM();s.reset(pose);s.sensorConfig.frontTof8x8=true;s._clockS=0;
  s._crawlerSupport.observe(grid(.02),pose,0,0,0,.05);
  const tilt=(roll,pitch,supported)=>{
    const a=new MonocularIMUVSLAM();a.reset(pose);a.sensorConfig.frontTof8x8=true;a._clockS=0;
    if(supported)a._crawlerSupport.observe(grid(.02),pose,0,0,0,.05);
    a.autonomyActive=true;a.goal={x:1,y:0};a.lastCmdThrottle=.4;a.maneuverState='FORWARD';
    a.attitude.roll=roll;a.attitude.pitch=pitch;let hit=false;
    for(let i=0;i<8;i++)hit=a._checkTerrainTilt(.02,{gyro:{x:roll?1:0,y:pitch?-1:0,z:0},accel:{x:0,y:0,z:9.81}})||hit;
    return hit;
  };
  const top=.02,low=check(grid(top),top),ramp=check(grid(-.015,.15),.01875);
  const off=new MonocularIMUVSLAM();off.reset(pose);off._crawlerSupport.observe(grid(top),pose,0,0,0,.05);
  off.sensorConfig.frontTof8x8=false;
  // A platform under the truck must not decay back to world zero when stationary.
  s.pose.z=.06;s.voxelMap.groundZ.fill(.06);
  for(let i=0;i<300;i++)s._updateAttitude({gyro:{x:0,y:0,z:0},accel:{x:0,y:0,z:9.81}},.02);
  const coast=new MonocularIMUVSLAM();coast.reset(pose);coast.sensorConfig.frontTof8x8=true;
  coast._crawlerSupport.observe(grid(.02),pose,0,0,0,.05);
  coast._hasSurroundScanner=()=>true;coast._lastGoodMatchS=0;coast.pose.v=.1;coast.attitude.pitch=.12;
  const emptyScan=Array.from({length:30},(_,i)=>({relAngle:i*Math.PI/15,distM:12,hit:false}));
  let boundedCoast=false;
  for(let i=1;i<=45;i++) {
    coast._clockS=i*.1;coast._updateRangeMapping(.1,null,null,emptyScan,.12,0);
    if(i===20)boundedCoast=coast.scanMatch.coasting&&!coast.scanMatch.ok&&!coast.mapLost&&!coast._trustedFootprint();
  }
  return {low,ramp,sparse:check(grid(top).slice(0,3),top),tall:check(grid(.08),.08),
    steep:check(grid(0,.6),.135),higherMap:check(grid(top),.09),expired:check(grid(top),top,10.1),
    disabled:off._crawlerCanCross(.225,.025,top),platformHeight:s.pose.z,
    rollSupported:tilt(.43,0,true),rollArticulation:tilt(.30,0,true),rollUnobserved:tilt(.11,0,false),
    pitchSupported:tilt(0,.25,true),pitchUnobserved:tilt(0,.25,false),pitchExcessive:tilt(0,.52,true),
    boundedCoast,coastExpires:coast.mapLost&&!coast.scanMatch.coasting};
 });
 assert(r.low&&r.ramp);for(const k of ['sparse','tall','steep','higherMap','expired','disabled','pitchSupported','rollArticulation'])assert.equal(r[k],false,k);
 for(const k of ['rollSupported','rollUnobserved','pitchUnobserved','pitchExcessive'])assert.equal(r[k],true,k);
 assert(Math.abs(r.platformHeight-.06)<.001);console.log('PASS coherent low terrain, grade/height/expiry controls, stricter sideways guard, bounded pitch allowance and platform height',r);
 assert(r.boundedCoast&&r.coastExpires,'coasting is explicitly unlocalized and cannot suppress loss indefinitely');
}finally{await b.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
