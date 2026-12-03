const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{const browser=await chromium.launch({channel:'chrome',headless:true});try{
 const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
 const r=await page.evaluate(async()=>{
  const {MonocularIMUVSLAM}=await import('/js/vslam.js'),{brainStateSnapshot}=await import('/js/brain-link.js');
  const make=()=>{const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});s._clockS=10;
   s.goal={x:1,y:0};s.autonomyActive=true;s._refreshNavField();
   s._setNavPlan({segments:[{dir:1,pts:Array.from({length:26},(_,i)=>({x:i*.04,y:0,th:0,k:0}))}]});s.maneuverState='FORWARD';return s;};
  const run=kind=>{const s=make();
   if(kind==='voxel'){s.voxelMap.setGround(.22,0,0);for(let i=0;i<4;i++)s.voxelMap.insertRay(.1,0,.05,.22,0,.05,true,0,1);s.voxelMap.updateDerived();}
   if(kind==='front-depth')s._frontRangeHits.set('a',{x:.22,y:0,z:.04,t:10});
   if(kind==='terrain')s._terrainHazards.push({x:.22,y:0,t:10});
   if(kind==='person'){s._people=[{x:.35,y:0}];s._peopleClock=10;}
   s._navRangeChanged=true;const cmd=s.computeAutonomyCommand(.033);
   const snap=brainStateSnapshot(s),diag=JSON.parse(JSON.stringify(snap.navigationDiagnostics));
   return{kind,cmd,diag,logOdds:s.logOdds.reduce((n,v)=>n+(v>.75),0)};
  };
  const cases=['voxel','front-depth','terrain','person'].map(run);
  const s=make();s._frontRangeHits.set('old',{x:.2,y:0,z:.05,t:8});s._terrainHazards.push({x:.2,y:0,t:-30});
  const expired=s._navBlockEvidence(.2,0);s._frontRangeHits.set('new',{x:.2,y:0,z:.05,t:10});s.driveConfig.frontRangeGuard=false;
  const disabled=s._navBlockEvidence(.2,0);s.driveConfig.frontRangeGuard=true;
  for(let i=0;i<200;i++)s._frontRangeHits.set(String(i),{x:.2+(i%10)*.001,y:(i%7)*.001,z:.05,t:10});
  const bounded=s._navBlockEvidence(.2,0);const before=Array.from(s.logOdds);s._navBlockEvidence(.2,0);
  const unchanged=s.logOdds.every((v,i)=>v===before[i]);s.planPathTo(1,0);
  return {cases,expired,disabled,bounded:bounded.length,unchanged,reason:brainStateSnapshot(s).navigationDiagnostics.replanReason};
 });
 for(const c of r.cases){assert.equal(c.cmd.throttle,0,c.kind);assert.equal(c.cmd.maneuverState,'BLOCKED');
  assert(c.diag.lastBlock.evidence.some(e=>e.kind===c.kind),c.kind);assert(c.diag.lastBlock.evidence.length<=8);}
 assert.deepEqual(r.expired,[]);assert.deepEqual(r.disabled,[]);assert.equal(r.bounded,8);assert(r.unchanged);assert.equal(r.reason,'new goal');
 assert(r.cases.filter(c=>c.kind!=='voxel').every(c=>c.logOdds===0),'diagnostic temporary sources never create voxels');
 console.log('PASS bounded blocked-path evidence distinguishes voxels/depth/terrain/people, expires/omits inactive guards and preserves zero-throttle stops',JSON.stringify(r));
}finally{await browser.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
