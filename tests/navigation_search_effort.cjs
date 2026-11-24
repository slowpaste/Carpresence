const fs=require('node:fs'),assert=require('node:assert/strict'),{chromium}=require('playwright');
(async()=>{
 const fixture=JSON.parse(fs.readFileSync('tests/fixtures/navigation-measured-depth-search.json'));
 const browser=await chromium.launch({channel:'chrome',headless:true});
 try{
  const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const r=await page.evaluate(async f=>{
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   const {ClearanceField,planHybridAStar,footprintClearanceRisk}=await import('/js/navigation.js');
   const occupied=new Set(f.occupied),field=new ClearanceField(f.dim,f.res).build(i=>occupied.has(i),...f.origin);
   const risk=new Float32Array(f.dim*f.dim).fill(1);for(const [i,v] of f.risk)risk[i]=v;
   const opts={vehicle:f.vehicle,riskCost:f.riskCost,heuristicRisk:risk,
    traversalRisk:(x,y,t)=>footprintClearanceRisk(field,risk,x,y,t),budgetMs:5000,maxExpansions:30000,out:{}};
   const legacy=planHybridAStar(field,f.start,f.target,opts),legacyOut={...opts.out};
   const make=()=>{
    const s=new MonocularIMUVSLAM();s.reset(f.start);s.pose.v=0;Object.assign(s.vehicle,f.vehicle);
    s.voxelMap.clearanceRisk.set(risk);s.driveConfig.lowClearanceCost=f.riskCost;
    s._refreshNavField=()=>field;s.planPathTo(f.target.x,f.target.y,{budgetMs:300});return s;
   };
   const s=make();let ticks=0,neutral=true,maxTick=0;const budgets=[];
   while(s.autonomyActive&&!s.navPlan&&ticks++<3000){
    if(s._navSearch&&!budgets.includes(s._navSearch.budgetMs))budgets.push(s._navSearch.budgetMs);
    const t=performance.now(),cmd=s.computeAutonomyCommand(.01);maxTick=Math.max(maxTick,performance.now()-t);
    neutral&&=cmd.throttle===0;
   }
   const plan=s.navPlan,clearance=plan?Math.min(...plan.segments.flatMap(seg=>seg.pts.map(p=>field.at(p.x,p.y)))):null;
   const cancel=make();cancel.computeAutonomyCommand(.01);cancel.clearGoal();
   for(let i=0;i<30;i++)neutral&&=cancel.computeAutonomyCommand(.01).throttle===0;
   // A wall separating the goal must still fail, never produce a point-robot bypass.
   const wall=new ClearanceField(60,.05).build(i=>i%60===30,-1.5,-1.5);
   const unreachable=planHybridAStar(wall,{x:-.6,y:0,theta:0},{x:.6,y:0},{budgetMs:1000,maxExpansions:2000});
   const limit=make();limit._navSearch.budgetMs=1200;
   // Inject only the iterator's terminal resource result to test the user-visible outcome.
   limit._navSearch.iterator=(function*(){return null})();limit._navSearch.out={timedOut:false,exhausted:'limit'};
   limit.computeAutonomyCommand(.01);
   return {legacy:!!legacy,legacyOut,budgets,found:!!plan,expansions:plan?.expansions,
    clearance,required:s._navRequiredClearance(),neutral,ticks,maxTick,cancelled:!cancel.autonomyActive&&!cancel._navSearch,
    unreachable:!unreachable,limited:limit.navigationResult,limitActive:limit.autonomyActive};
  },fixture);
  assert(!r.legacy);assert.equal(r.legacyOut.exhausted,'limit');assert(r.found,JSON.stringify(r));
  assert(r.budgets.includes(1200));assert(r.clearance>=r.required-1e-6,JSON.stringify(r));
  assert(r.neutral&&r.cancelled&&r.unreachable);assert.equal(r.limited,'planning-limit');assert(!r.limitActive);
  console.log('PASS bounded search escalation finds the measured-map route; neutral/cancel/clearance and honest exhaustion',JSON.stringify(r));
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
