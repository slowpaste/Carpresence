const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try{
    const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const r=await page.evaluate(async()=>{
      const {MonocularIMUVSLAM}=await import('/js/vslam.js');
      const run=(x,y,v,travel,timer=1.6)=>{
        const s=new MonocularIMUVSLAM();Object.assign(s.pose,{x,y,theta:0,v});
        s.goal={x:1,y:0};s.autonomyActive=true;s.maneuverState='COLLISION_REVERSE';
        s.maneuverTimer=timer;s.maneuverDir=-1;s._recoverAnchor={x:0,y:0,theta:0};s._recoverTravel=travel;
        let plans=0;s.planPathTo=()=>{plans++;s.autonomyActive=false;s.navPlan=null;};
        const cmd=s.computeAutonomyCommand(.033);return {plans,cmd,result:s.navigationResult,timer:s.maneuverTimer};
      };
      const exhausted=new MonocularIMUVSLAM();Object.assign(exhausted.pose,{x:0,y:0,theta:0,v:0});
      exhausted.autonomyActive=true;exhausted.goal={x:1,y:0};
      for(let i=0;i<3;i++){
        exhausted.maneuverState='FORWARD';exhausted.reverseCooldownTimer=0;
        exhausted.lastCmdThrottle=.5;exhausted._stallAnchor={x:0,y:0,theta:0};
        exhausted._checkCollisionAndStall(1.5,{gyro:{z:0}},null);
      }
      const failed={active:exhausted.autonomyActive,result:exhausted.navigationResult,throttle:exhausted.lastCmdThrottle};
      exhausted.planPathTo(1,0);
      return {failed,newBudget:exhausted._waypointCollisions,
        poseJump:run(-.2,0,0,0),sideways:run(0,.2,-.07,.09),
        backed:run(-.13,0,-.07,.09),bounded:run(0,0,0,0,.01)};
    });
    for(const k of ['poseJump','sideways']){assert.equal(r[k].plans,0);assert.equal(r[k].cmd.active,false);
      assert.equal(r[k].cmd.throttle,0);assert.equal(r[k].result,'recovery-interrupted');}
    assert.equal(r.backed.plans,1);assert.equal(r.bounded.plans,1);
    assert.deepEqual(r.failed,{active:false,result:'recovery-failed',throttle:0});assert.equal(r.newBudget,0);
    console.log('PASS recovery stops on unsupported pose jumps/sideways movement and retains measured retreat/bounded timeout');
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
