const assert=require('node:assert/strict');
(async()=>{
 const {VoxelMap,surfaceCell}=await import('../public/js/mapping.js');
 const {ClearanceField,planHybridAStar,footprintClearanceRisk}=await import('../public/js/navigation.js');
 const vm=new VoxelMap(32,.05),col=vm.worldToCol(0,0);
 assert(vm.clearanceRisk.every(v=>v===1));
 for(let i=0;i<3;i++)vm.insertRay(-.3,0,.11,.3,0,.11,false,0);
 vm.updateDerived();assert.equal(vm.clearanceRisk[col],1,'free scan height without ground does not establish volume clearance');
 vm.setGround(0,0,0);vm.updateDerived();
 assert(vm.clearanceRisk[col]>.5&&vm.clearanceRisk[col]<1,'one horizontal height leaves most of the body band unknown');
 const scanHeightRisk=vm.clearanceRisk[col];
 vm.clearFootprint(0,0);vm.updateDerived();assert.equal(vm.clearanceRisk[col],0);
 vm.addHit(0,0,.075,32);vm.updateDerived();assert(vm.clearanceRisk[col]>0&&vm.logOdds2D[col]>.75);
 const before=vm.clearanceRisk[col];vm.shift(1,0);assert.equal(vm.clearanceRisk[vm.worldToCol(0,0)],before);
 assert.equal(vm.clearanceRisk[31],1,'newly introduced columns are unknown');vm.clear();assert(vm.clearanceRisk.every(v=>v===1));
 const field=new ClearanceField(64,.05).build(()=>false,-1.6,-1.6);
 const risk=new Float32Array(64*64).fill(1);
 for(let y=0;y<64;y++)for(let x=0;x<64;x++){
  const wx=-1.6+(x+.5)*.05,wy=-1.6+(y+.5)*.05;
  if((Math.abs(wy-.35)<.14&&Math.abs(wx)<.85)||(Math.abs(Math.abs(wx)-.7)<.14&&wy>-.14&&wy<.5))risk[y*64+x]=0;
 }
 const start={x:-.7,y:0,theta:0},goal={x:.7,y:0};
 const baseline=planHybridAStar(field,start,goal,{budgetMs:1000,riskCost:0,heuristicRisk:risk,traversalRisk:()=>{throw Error('disabled risk must not be sampled');}});
 const preferred=planHybridAStar(field,start,goal,{budgetMs:1000,riskCost:3,heuristicRisk:risk,traversalRisk:(x,y,t)=>footprintClearanceRisk(field,risk,x,y,t)});
 assert(baseline&&preferred,'both normal and observed-corridor routes must exist');
 const maxY=p=>Math.max(...p.segments.flatMap(s=>s.pts.map(p=>p.y)));
 assert(maxY(baseline)<.1&&maxY(preferred)>.2,'preference must choose the observed detour over the unknown direct route');
 const wall=new ClearanceField(64,.05).build(i=>i%64===32,-1.6,-1.6);
 assert.equal(planHybridAStar(wall,start,goal,{budgetMs:1000,riskCost:3,heuristicRisk:risk,traversalRisk:()=>0}),null,'risk cannot permit crossing an occupied wall');
 console.log('PASS height-specific clearance evidence, ground requirement, occupied/shift/reset and observed-route preference',
  {scanHeightRisk,occupiedRisk:before,baselineY:maxY(baseline),preferredY:maxY(preferred),expansions:preferred.expansions});
})().catch(e=>{console.error(e);process.exitCode=1;});
