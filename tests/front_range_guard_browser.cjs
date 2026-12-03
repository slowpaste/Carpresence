const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try{
    const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const r=await page.evaluate(async()=>{
      const {MonocularIMUVSLAM}=await import('/js/vslam.js');
      const {surfaceCell,Z_DIM}=await import('/js/mapping.js');
      const run=mode=>{
        const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});s.sensorConfig.d500Lidar360=false;
        s.tofAssistEnabled=true;s._clockS=0;
        if(mode==='legacy')s.driveConfig.frontRangeGuard=false;
        const zone={row:mode==='floor'?7:mode==='overhang'?0:2,col:3,distM:mode==='overhang'?.8:.35};
        const p=s.projectToFZones([zone],0,0)[0],cell=surfaceCell(s.voxelMap,p.wx,p.wy,p.worldZ);
        s.voxelMap.lo[cell]=-32;s.voxelMap._markDirty(Math.floor(cell/Z_DIM));s.voxelMap.updateDerived();
        s._refreshNavField();s.goal={x:1,y:0};s.autonomyActive=true;
        s._setNavPlan({segments:[{dir:1,pts:Array.from({length:51},(_,i)=>({x:i*.02,y:0,th:0,k:0}))}]});
        s.maneuverState='FORWARD';s._navLastPlanT=s._navTime;
        s._updateRangeMapping(.1,[zone],null,null,0,0);
        if(mode==='expired')s._clockS=1;
        const rangeCount=s._frontRangeHits.size;
        const field=s._refreshNavField(),clearance=field.at(p.wx,p.wy);
        const persistent=s.logOdds[s.voxelMap.worldToCol(p.wx,p.wy)];
        let replans=0;s.planPathTo=()=>{replans++;s.navPlan=null;s.autonomyActive=false;};
        const cmd=s.computeAutonomyCommand(.01);
        s.levelFromImu(null);
        return {rangeCount,clearance,persistent,replans,throttle:cmd.throttle,afterReset:s._frontRangeHits.size};
      };
      const results=Object.fromEntries(['fresh','legacy','floor','overhang','expired'].map(k=>[k,run(k)]));
      const bounded=new MonocularIMUVSLAM();bounded.reset({x:0,y:0,theta:0});
      bounded.sensorConfig.d500Lidar360=false;bounded.tofAssistEnabled=true;bounded._clockS=0;
      let peak=0;
      for(let i=0;i<600;i++){
        bounded.pose.x=i*.06;
        bounded._updateRangeMapping(.1,[{row:2,col:3,distM:.35}],null,null,0,0);
        peak=Math.max(peak,bounded._frontRangeHits.size);
      }
      bounded._clockS=1;bounded._refreshNavField();
      results.memory={peak,afterExpiry:bounded._frontRangeHits.size};
      return results;
    });
    assert(r.fresh.rangeCount>0&&r.fresh.clearance<.04);
    assert(r.fresh.persistent<.75,'strong old free evidence still delays persistent occupancy');
    assert.equal(r.fresh.replans,1,'new measured hit bypasses the normal recheck cooldown');
    assert.equal(r.fresh.throttle,0);
    for(const k of ['legacy','floor','overhang','expired']){
      assert.equal(r[k].replans,0,k);assert(r[k].throttle>0,k);
    }
    for(const k of ['fresh','legacy','floor','overhang','expired'])assert.equal(r[k].afterReset,0);
    assert.equal(r.memory.peak,512);assert.equal(r.memory.afterExpiry,0);
    console.log('PASS immediate front-range navigation protection, expiry, floor/overhang/control and reset',r);
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
