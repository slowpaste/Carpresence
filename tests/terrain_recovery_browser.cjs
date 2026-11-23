const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 try {
  const page=await browser.newPage();
  await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const r=await page.evaluate(async()=>{
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   const {brainStateSnapshot,applyBrainState}=await import('/js/brain-link.js');
   const sample={gyro:{x:1,y:0,z:0},accel:{x:0,y:1.1,z:9.7}};
   const run=(options={})=>{
    const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});
    s.driveConfig.terrainRecovery=options.enabled!==false;
    s.sensorConfig.nx1Imu=options.imu!==false;
    s.autonomyActive=options.active!==false;s.goal={x:1,y:0};
    s.maneuverState='FORWARD';s.lastCmdThrottle=.4;s._clockS=1;
    s.attitude.roll=options.roll??.11;s.attitude.pitch=options.pitch??0;
    s._stallAnchor={x:0,y:0,theta:0};
    const before=s.voxelMap.lo.slice();
    const input=options.input??sample;
    for(let i=0;i<2;i++)s._checkCollisionAndStall(.02,input,null);
    const unchanged=s.voxelMap.lo.every((v,i)=>v===before[i]);
   return {s,unchanged,stamps:s.keyframes.reduce((n,k)=>n+k.stamps.length,0)};
   };
   const {s,unchanged,stamps}=run();
   const p=s._terrainHazards[4],field=s._refreshNavField();
   const hazardBlocks=field.dist[field.cellOf(p.x,p.y)]===0;
   const cmd=s.computeAutonomyCommand(.02);
   const initial={events:s.terrainRecoveries,hazards:s._terrainHazards.length,state:cmd.maneuverState,
    throttle:cmd.throttle,unchanged,hazardBlocks,stamps};
   for(let i=0;i<10;i++)s._checkCollisionAndStall(.02,sample,null);
   const oneEvent=s.terrainRecoveries===1;
   s._clockS=31.01;s._refreshNavField();const expired=s._terrainHazards.length===0;
   s.attitude.roll=0;s.attitude.pitch=0;
   for(let i=0;i<15;i++)s._checkTerrainTilt(.02,{gyro:{x:0,y:0,z:0},accel:{x:0,y:0,z:9.81}});
   const rearmed=s._terrainArmed;
   s._terrainHazards.push({x:0,y:0,t:32});s.levelFromImu(sample);
   const repositionClears=s._terrainHazards.length===0;
   const fresh=run({enabled:false}).s;
   fresh.driveConfig.terrainRecovery=true;
   for(let i=0;i<10;i++)fresh._checkCollisionAndStall(.02,{...sample,t:1},null);
   const duplicateEvents=fresh.terrainRecoveries;
   fresh._checkCollisionAndStall(.02,{...sample,t:1.02},null);
   const freshEvents=fresh.terrainRecoveries;
   const inactive=[{enabled:false},{imu:false},{active:false},{roll:0,input:sample},
    {roll:0,pitch:.14,input:{gyro:{x:0,y:0,z:0},accel:{x:1.4,y:0,z:9.7}}},
    {input:{gyro:{x:NaN,y:0,z:0},accel:{x:0,y:0,z:9.81}}},
    {input:{gyro:{z:0}}}].map(o=>run(o).s.terrainRecoveries);
   const hard=run({roll:.6}).s;hard.autoExplore=true;hard.autonomyActive=true;
   hard._navSearch={next(){throw Error('unsafe tilt must cancel search');}};
   hard._checkCollisionAndStall(.02,sample,null);
   const remote=new MonocularIMUVSLAM();applyBrainState(remote,brainStateSnapshot(hard));
   const pending=run({enabled:false}).s;
   pending.driveConfig.terrainRecovery=true;pending.attitude.roll=.6;
   pending._navSearch={next(){throw Error('control tick must check tilt before searching');}};
   const pendingCmd=pending.computeAutonomyCommand(.02);
   const bounded=run().s;
   for(let i=0;i<30;i++){
    bounded.maneuverState='FORWARD';bounded.lastCmdThrottle=.4;bounded._terrainArmed=true;
    bounded._waypointCollisions=0;bounded._clockS+=.1;
    bounded._checkCollisionAndStall(.04,sample,null);
   }
   const remoteTerrain=new MonocularIMUVSLAM();applyBrainState(remoteTerrain,brainStateSnapshot(s));
   return {initial,oneEvent,expired,rearmed,repositionClears,inactive,duplicateEvents,freshEvents,
    remoteTerrain:remoteTerrain.lastCollisionPoint?.terrain,
    bounded:bounded._terrainHazards.length<=128,
    pending:{active:pendingCmd.active,throttle:pendingCmd.throttle,result:pending.navigationResult},
    hard:{result:hard.navigationResult,active:hard.autonomyActive,explore:hard.autoExplore,
     throttle:hard.lastCmdThrottle,search:hard._navSearch,remote:remote.navigationResult}};
  });
  assert.equal(r.initial.events,1);assert.equal(r.initial.hazards,9);
  assert.equal(r.initial.state,'COLLISION_REVERSE');assert(r.initial.throttle<0);
  assert(r.initial.unchanged&&r.initial.hazardBlocks);
  assert.equal(r.initial.stamps,0,'terrain evidence must not become persistent obstacle geometry');
  assert(r.oneEvent&&r.expired&&r.rearmed&&r.repositionClears);
  assert(r.bounded);assert.deepEqual(r.pending,{active:false,throttle:0,result:'terrain-unsafe'});
  assert.equal(r.duplicateEvents,0);assert.equal(r.freshEvents,1);assert.equal(r.remoteTerrain,true);
  assert(r.inactive.every(v=>v===0));
  assert.deepEqual(r.hard,{result:'terrain-unsafe',active:false,explore:false,throttle:0,search:null,remote:'terrain-unsafe'});
  await page.goto(process.argv[2]||'http://127.0.0.1:18081');
  await page.waitForFunction(()=>window.__SCX30_APP__?.vslam);
  await page.evaluate(()=>{
   const {vslam,state}=window.__SCX30_APP__;state.estop=true;vslam.clearGoal();
   vslam.navigationResult='terrain-unsafe';vslam.collisionDetected=true;
  });
  await page.waitForFunction(()=>document.getElementById('val-autonomy').textContent.includes('Vehicle tilted'));
  assert((await page.locator('#sub-autonomy').innerText()).includes('check vehicle'));
  console.log('PASS IMU terrain retreat, no fabricated geometry, bounded/expired hazards, stale/benign controls and severe-tilt UI stop',r);
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
