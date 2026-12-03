// Actual interactive app loop, including SimSensorStream and the simulator's contact/velocity inputs.
const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{const b=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});try{
 for(const [x,theta,gx] of [[-.95,90,-.95],[-1.25,55,-.70],[-.65,125,-1.2]]) {
  const p=await b.newPage({viewport:{width:1000,height:700}}),errors=[];p.on('pageerror',e=>errors.push(e.message));
  await p.goto((process.argv[2]||'http://127.0.0.1:18081')+'/');
  await p.waitForFunction(()=>window.__SCX30_APP__?.simWorld.physics);
  await p.evaluate(({x,theta})=>{const a=window.__SCX30_APP__,pose={x,y:1.55,theta:theta*Math.PI/180};
   a.vslam.clearGoal();a.simWorld.reset();Object.assign(a.simWorld.vehicle,pose);
   a.vslam.reset(pose);a.simSensors.reset();a.espEmulator.reset(performance.now());
  },{x,theta});
  await p.waitForTimeout(2000);
  await p.evaluate(gx=>window.__SCX30_APP__.vslam.planPathTo(gx,2.30),gx);
  await p.waitForFunction(()=>!window.__SCX30_APP__.vslam.autonomyActive,{},{timeout:30000});
  const r=await p.evaluate(()=>{const a=window.__SCX30_APP__;return {result:a.vslam.navigationResult,
   y:a.simWorld.vehicle.y,retreats:a.vslam.terrainRecoveries,collisions:a.vslam.collisionCount};});
  assert.equal(r.result,'arrived',JSON.stringify(r));assert(r.y>2.12,JSON.stringify(r));
  assert.equal(r.retreats,0,JSON.stringify(r));assert.deepEqual(errors,[]);
  console.log('PASS real cockpit threshold crossing',theta,r);await p.close();
 }
}finally{await b.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
