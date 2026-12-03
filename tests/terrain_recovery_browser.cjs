const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 try {
  const page=await browser.newPage();
  await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const r=await page.evaluate(async()=>{
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   const sample={gyro:{x:1,y:0,z:0},accel:{x:0,y:1.1,z:9.7},t:1};
   const run=(roll,pitch=0)=>{
    const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});
    s.autonomyActive=true;s.goal={x:1,y:0};s.maneuverState='FORWARD';s.lastCmdThrottle=.4;
    s._clockS=1;s.attitude.roll=roll;s.attitude.pitch=pitch;
    const before=s.logOdds.slice();let ret=false;
    for(let i=0;i<8;i++)ret=s._checkTerrainTilt(.02,{...sample,t:1+i*.02})||ret;
    return {s,ret,changed:s.logOdds.some((v,i)=>v!==before[i])};
   };
   const articulation=run(.43),climbing=run(0,.52),fall=run(1.1);
   const remote= new MonocularIMUVSLAM();
   remote.navigationResult=fall.s.navigationResult;
   return {articulation:{ret:articulation.ret,active:articulation.s.autonomyActive,
      state:articulation.s.maneuverState,recoveries:articulation.s.terrainRecoveries,hazards:articulation.s._terrainHazards.length,
      changed:articulation.changed},
    climbing:{ret:climbing.ret,active:climbing.s.autonomyActive,state:climbing.s.maneuverState},
    fall:{result:fall.s.navigationResult,active:fall.s.autonomyActive,throttle:fall.s.lastCmdThrottle,
      hazards:fall.s._terrainHazards.length,changed:fall.changed}};
  });
  assert.deepEqual(r.articulation,{ret:false,active:true,state:'FORWARD',recoveries:0,hazards:0,changed:false});
  assert.deepEqual(r.climbing,{ret:false,active:true,state:'FORWARD'});
  assert.deepEqual(r.fall,{result:'terrain-unsafe',active:false,throttle:0,hazards:0,changed:false});
  await page.goto(process.argv[2]||'http://127.0.0.1:18081');
  await page.waitForFunction(()=>window.__SCX30_APP__?.vslam);
  await page.evaluate(()=>{
   const {vslam,state}=window.__SCX30_APP__;state.estop=true;vslam.clearGoal();
   vslam.navigationResult='terrain-unsafe';vslam.collisionDetected=true;
  });
  await page.waitForFunction(()=>document.getElementById('val-autonomy').textContent.includes('Vehicle tilted'));
  assert((await page.locator('#sub-autonomy').innerText()).includes('check vehicle'));
  console.log('PASS mild crawler articulation stays on-route without terrain stamps; near-rollover still stops autonomy',r);
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
