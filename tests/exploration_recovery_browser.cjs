const { chromium } = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({channel:'chrome',headless:true});
  try {
    const page = await browser.newPage();
    await page.goto((process.argv[2] || 'http://127.0.0.1:18081')+'/brain.html');
    const r = await page.evaluate(async () => {
      const {MonocularIMUVSLAM} = await import('/js/vslam.js');
      const make = () => {
        const s = new MonocularIMUVSLAM();
        Object.assign(s.pose,{x:0,y:0,theta:0,v:0});
        // No frontiers, two previously observed poses, both currently obstructed.
        s.keyframes = [{pose:{x:1,y:0}},{pose:{x:-1,y:0}}];
        s._refreshNavField = () => ({at:()=>0,res:.05});
        return s;
      };
      const s=make();
      s.startAutoExplore();
      const first={...s.goal}, pending=s._explorePending;
      const a=s.computeAutonomyCommand(.033), second={...s.goal};
      const b=s.computeAutonomyCommand(.033);
      const exhausted={active:s.autonomyActive,explore:s.autoExplore,result:s.navigationResult};
      const cancelled=make(); cancelled.startAutoExplore(); cancelled.clearGoal();
      const cancelCmd=cancelled.computeAutonomyCommand(.033);
      const manual=make(); manual.planPathTo(1,0);
      const manualCmd=manual.computeAutonomyCommand(.033);
      const replaced=make(); replaced.startAutoExplore(); replaced.autoExplore=false;
      replaced.planPathTo(-1,0);
      const replacedCmd=replaced.computeAutonomyCommand(.033);
      const startup=make(); startup.keyframes=[{pose:{x:0,y:0}}]; startup.startAutoExplore();
      const startupCmd=startup.computeAutonomyCommand(.033);
      startup._navTime=4; startup.computeAutonomyCommand(.033);
      const unreachable=make(); unreachable.autoExplore=true; unreachable.autonomyActive=true;
      unreachable.goal={x:1,y:0}; unreachable.activeFrontier={x:1,y:0};
      const unreachableCmd=unreachable._navStop('unreachable');
      unreachable.computeAutonomyCommand(.033);
      const moving=make(); moving.startAutoExplore(); moving.pose.v=.1;
      const braking=moving.computeAutonomyCommand(.033), unchanged=moving.goal.x===1;
      const cooldown=make(); cooldown.activeFrontier={x:1,y:0}; cooldown._excludeExploreTarget();
      const excluded=!cooldown._exploreTargetAvailable({x:1.1,y:0});
      cooldown.gridOriginX+=4; // Failure positions stay in world coordinates across grid shifts.
      const shifted=!cooldown._exploreTargetAvailable({x:1.1,y:0});
      cooldown._navTime=61;
      return {first,second,pending,a,b,exhausted,cancelCmd,cancelPending:cancelled._explorePending,
        manualCmd,manualResult:manual.navigationResult,braking,unchanged,excluded,shifted,
        expired:cooldown._exploreTargetAvailable({x:1.1,y:0}),
        replacedCmd,replacedPending:replaced._explorePending,startupCmd,
        startupExhausted:startup.navigationResult,unreachableCmd,unreachableNext:unreachable.goal};
    });
    assert(r.pending);
    assert.equal(r.first.x,1); assert.equal(r.second.x,-1);
    assert.equal(r.a.throttle,0); assert.equal(r.b.throttle,0);
    assert.deepEqual(r.exhausted,{active:false,explore:false,result:'exploration-exhausted'});
    assert.equal(r.cancelCmd.active,false); assert.equal(r.cancelPending,false);
    assert.equal(r.manualCmd.active,false); assert.equal(r.manualResult,'rejected');
    assert.equal(r.braking.throttle,0); assert(r.unchanged);
    assert(r.excluded && r.shifted && r.expired);
    assert.equal(r.replacedCmd.active,false); assert.equal(r.replacedPending,false);
    assert.equal(r.startupCmd.active,true); assert.equal(r.startupCmd.throttle,0);
    assert.equal(r.startupExhausted,'exploration-exhausted');
    assert.equal(r.unreachableCmd.throttle,0); assert.equal(r.unreachableNext.x,-1);
    console.log('PASS exploration skips blocked observed targets, brakes, exhausts and respects cancel/manual goals');
  } finally { await browser.close(); }
})().catch(e=>{console.error(e);process.exitCode=1;});
