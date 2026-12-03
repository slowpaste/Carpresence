// Isolate the pose reference point on a flat, empty MuJoCo fixture. No SLAM truth input.
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
const fs=require('node:fs');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  try{
    const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const result=await page.evaluate(async()=>{
      const {SyntheticSCX30World}=await import('/js/sim-world.js');
      const {SPEC}=await import('/js/vehicle-spec.js');
      const {advanceMidpoint}=await import('/js/vehicle-kinematics.js');
      const sim=new SyntheticSCX30World();
      // Diagnostic fixture only: remove contact and terrain to measure kinematics.
      sim.obstacles=[];sim.terrainBumps=[];sim.roomSolids=[];sim.groundRoomSolids=[];
      sim.getGroundElevation=()=>0;
      if(!await sim.initPhysics())throw Error('MuJoCo initialization failed');
      const rows=[],dt=1/120,offset=SPEC.wheelbaseM/2;
      for(const dir of [-1,1])for(const steering of [-1,1]){
        Object.assign(sim.vehicle,{x:0,y:0,theta:0,v:0,omega:0});sim._physicsReset();
        for(let i=0;i<120;i++)sim.step(1500,1500,dt,{crawlMode:false});
        let previous={...sim.vehicle};
        const initial={...previous},rear={x:previous.x,y:previous.y},center={...rear};
        let turn=0,contacts=0;
        for(let i=0;i<960;i++){
          sim.step(1500+dir*50,1500+steering*350,dt,{crawlMode:false});
          const v=sim.vehicle,dth=Math.atan2(Math.sin(v.theta-previous.theta),Math.cos(v.theta-previous.theta));
          const heading=previous.theta+dth/2,speed=(previous.v+v.v)/2;
          const dx=speed*Math.cos(heading)*dt,dy=speed*Math.sin(heading)*dt;
          rear.x+=dx;rear.y+=dy;
          const corrected=advanceMidpoint(center.x,center.y,previous.theta,speed*dt,dth,offset);
          center.x=corrected[0];center.y=corrected[1];
          turn+=dth;contacts+=Number(v.collision);previous={...v};
        }
        rows.push({dir,steering,turnDeg:turn*180/Math.PI,contacts,
          rearModelErrorCm:100*Math.hypot(rear.x-previous.x,rear.y-previous.y),
          centerModelErrorCm:100*Math.hypot(center.x-previous.x,center.y-previous.y),
          initial:[initial.x,initial.y],actual:[previous.x,previous.y],rear:[rear.x,rear.y],center:[center.x,center.y]});
      }
      return {fixture:'flat-empty-reference-v1',offsetM:offset,rows};
    });
    fs.mkdirSync('runs',{recursive:true});fs.writeFileSync('runs/kinematic-reference.json',JSON.stringify(result,null,2));
    console.log(JSON.stringify(result));
    for(const r of result.rows){assert.equal(r.contacts,0);assert(Math.abs(r.turnDeg)>60);
      assert(r.rearModelErrorCm>3);assert(r.centerModelErrorCm<r.rearModelErrorCm*.5);}
    console.log('PASS physical pose reference: midpoint correction outperforms rear-axle integration in both gears/turn directions');
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
