// Moving-object control: real 3D ray carving, local capture and actual map transport.
const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try {
    const page=await browser.newPage();
    await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const r=await page.evaluate(async()=>{
      const {MonocularIMUVSLAM}=await import('/js/vslam.js');
      const {SplatCapture,cameraPose}=await import('/js/splat-capture.js');
      const {surfaceCell}=await import('/js/mapping.js');
      const {encodeBrainMap,applyBrainMap,MAP_MAGIC_V2}=await import('/js/brain-link.js');
      const s=new MonocularIMUVSLAM(), receiver=new MonocularIMUVSLAM();
      s.reset({x:0,y:0,theta:0});
      const vm=s.voxelMap;
      const old=[.825,.025,.14],low=[.825,.025,.045],stable=[.825,.225,.14],unknown=[.825,-.225,.14];
      for(const p of [old,low,stable]) for(let i=0;i<4;i++)vm.addHit(...p);
      vm.updateDerived();
      applyBrainMap(receiver,encodeBrainMap(s));
      const seed=map=>{
        const c=new SplatCapture();
        c._kfArr=[{pose:{x:0,y:0,theta:0}}];c._anchorIndex(c._kfArr[0]);c._paintMap=map;
        [old,low,stable,unknown].forEach((p,i)=>c.points.add(0,...p,...[[255,0,0],[0,0,255],[0,255,0],[80,80,80]][i],1));
        return c;
      };
      const local=seed(vm),remote=seed(receiver.voxelMap);
      const list=c=>{const a=[];c.forEachColoured(-8,-8,8,8,(...p)=>a.push(p));return a;};
      const initial=list(local).length;
      // One contradictory scan is insufficient; repeated free traversal is required.
      vm.insertRay(0,.025,.14,1.6,.025,.14,false,0);vm.updateDerived();
      const singleMiss=list(local).length;
      for(let i=0;i<15;i++)vm.insertRay(0,.025,.14,1.6,.025,.14,false,0);
      vm.updateDerived();
      const cleared=vm.clearedSurfaces.has(surfaceCell(vm,...old));
      const packet=encodeBrainMap(s);applyBrainMap(receiver,packet);
      const localAfter=list(local),remoteAfter=list(remote),stamp=remote.renderStamp;
      const cacheStable=stamp===remote.renderStamp;
      // Unknown and low surfaces survive; retirement cannot return after reoccupation.
      for(let i=0;i<8;i++)vm.addHit(...old);
      vm.updateDerived();applyBrainMap(receiver,encodeBrainMap(s));
      remote.points.add(0,...old,0,255,0,1);
      const fresh=list(remote).find(p=>Math.hypot(p[0]-old[0],p[1]-old[1],p[2]-old[2])<.001);
      // Re-clear and check that rolling the grid preserves world-coordinate evidence.
      for(let i=0;i<20;i++)vm.insertRay(0,.025,.14,1.6,.025,.14,false,0);
      vm.updateDerived();
      s.pose.x=6.1;s._checkAndShiftGridOrigin();
      applyBrainMap(receiver,encodeBrainMap(s));
      const shiftCleared=receiver.voxelMap.clearedSurfaces.has(surfaceCell(receiver.voxelMap,...old));
      const shifted=list(remote).length;
      // Invalid MAP2 metadata must be rejected before mutating a local SLAM instance.
      const invalid=new MonocularIMUVSLAM(),bad=packet.slice(0),d=new DataView(bad);
      d.setUint32(bad.byteLength-4,0xffffffff,true);
      let malformed=false;try{applyBrainMap(invalid,bad);}catch{malformed=!invalid.remote;}
      const truncated=packet.slice(0,packet.byteLength-1);
      let truncatedRejected=false;try{applyBrainMap(invalid,truncated);}catch{truncatedRejected=!invalid.remote;}
      vm.clear();vm.updateDerived();applyBrainMap(receiver,encodeBrainMap(s));
      const corrected=new MonocularIMUVSLAM(),movingAnchor=seed(corrected.voxelMap);
      // Restrict this control to one point before correcting its anchor.
      movingAnchor.points.retain(i=>i===0);
      for(let i=0;i<4;i++)corrected.voxelMap.addHit(old[0]+1,old[1],old[2]);
      for(let i=0;i<15;i++)corrected.voxelMap.insertRay(1,.025,.14,2.6,.025,.14,false,0);
      corrected.voxelMap.updateDerived();
      const beforeCorrection=list(movingAnchor).length;
      movingAnchor._kfArr[0].pose.x=1;
      const afterCorrection=list(movingAnchor).length;
      const edgeMap=new MonocularIMUVSLAM(),edgePaint=seed(edgeMap.voxelMap),edgeReplica=new MonocularIMUVSLAM();
      edgePaint.points.retain(i=>i===0);
      for(let i=0;i<4;i++) {
        edgeMap.voxelMap.addHit(...old);
        edgeMap.voxelMap.addHit(old[0],old[1]+.05,old[2]);
      }
      for(let i=0;i<15;i++)edgeMap.voxelMap.insertRay(0,.025,.14,1.6,.025,.14,false,0);
      edgeMap.voxelMap.updateDerived();
      const edgeLocal=list(edgePaint).length;
      applyBrainMap(edgeReplica,encodeBrainMap(edgeMap));
      const edgeRemotePaint=seed(edgeReplica.voxelMap);edgeRemotePaint.points.retain(i=>i===0);
      const edgeRemote=list(edgeRemotePaint).length;
      const replacement=new MonocularIMUVSLAM().voxelMap;
      for(let i=0;i<4;i++)replacement.addHit(...old);
      for(let i=0;i<15;i++)replacement.insertRay(0,.025,.14,1.6,.025,.14,false,0);
      replacement.updateDerived();replacement.version=edgeMap.voxelMap.version;
      edgePaint._paintMap=replacement;
      const afterMapSwap=list(edgePaint).length;
      const painted=new MonocularIMUVSLAM();painted.reset({x:0,y:0,theta:0});
      const cam=cameraPose(painted.pose,painted.attitude),p=cam.C.map((v,i)=>v+cam.fwd[i]);
      const canvas=document.createElement('canvas');canvas.width=240;canvas.height=150;
      const ctx=canvas.getContext('2d');ctx.fillStyle='#ff0000';ctx.fillRect(0,0,240,150);
      const realPaint=new SplatCapture();
      for(let i=0;i<4;i++)painted.voxelMap.addHit(...p);
      painted.voxelMap.updateDerived();painted.lastScanWorld=[...p,2,0];
      realPaint.update(canvas,painted,{t:0,frameId:1});
      const projected=list(realPaint);
      const far=cam.C.map((v,i)=>v+cam.fwd[i]*1.8);
      for(let i=0;i<15;i++)painted.voxelMap.insertRay(...cam.C,...far,false,0);
      painted.voxelMap.updateDerived();
      const clearedProjection=list(realPaint).length;
      // A delayed frame may still carry the old return; reconciliation must reject it again.
      realPaint.update(canvas,painted,{t:.2,frameId:2});
      const delayedProjection=list(realPaint).length;
      return {initial,singleMiss,cleared,magic:new DataView(packet).getUint32(0,true)===MAP_MAGIC_V2,
        localAfter,remoteAfter,cacheStable,fresh,shiftCleared,shifted,malformed,truncatedRejected,
        resetCleared:receiver.voxelMap.clearedSurfaces.size,retired:remote.stats.retiredHits,
        beforeCorrection,afterCorrection,edgeLocal,edgeRemote,afterMapSwap,projected,clearedProjection,delayedProjection};
    });
    assert.equal(r.initial,4);assert.equal(r.singleMiss,4);assert(r.cleared&&r.magic);
    assert.equal(r.localAfter.length,3);assert.deepEqual(r.remoteAfter,r.localAfter);
    assert(r.localAfter.some(p=>p[2]<.05),'a higher lidar ray must preserve the low ToF sample');
    assert(r.localAfter.some(p=>p[1]<0),'unknown space must preserve historical paint');
    assert(r.cacheStable);assert.deepEqual(r.fresh.slice(3,6),[0,255,0],'new object must not inherit old red paint');
    assert(r.shiftCleared);assert.equal(r.shifted,3);assert(r.malformed&&r.truncatedRejected);
    assert.equal(r.resetCleared,0);assert.equal(r.retired,2);
    assert.equal(r.beforeCorrection,1);assert.equal(r.afterCorrection,0,'retirement must use corrected anchor coordinates');
    assert.equal(r.edgeLocal,1);assert.equal(r.edgeRemote,1,'nearby occupied surfaces must preserve paint on both maps');
    assert.equal(r.afterMapSwap,0,'a replacement map with the same version must invalidate retirement checks');
    assert.equal(r.projected.length,1);assert.deepEqual(r.projected[0].slice(3,6),[255,0,0]);
    assert.equal(r.clearedProjection,0);assert.equal(r.delayedProjection,0,'a delayed JPEG must not resurrect cleared paint');
    console.log('PASS height-specific paint retirement, local/replica parity, fresh replacement, shift/reset and malformed MAP2',JSON.stringify(r));
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
