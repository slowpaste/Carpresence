// A hidden phone brain must publish sensed surfaces even before any map view is rendered.
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try {
    const page=await browser.newPage();
    await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const results=await page.evaluate(async()=>{
      const {MonocularIMUVSLAM}=await import('/js/vslam.js');
      const {encodeBrainMap,applyBrainMap,MAP_MAGIC}=await import('/js/brain-link.js');
      const source=new MonocularIMUVSLAM(),receiver=new MonocularIMUVSLAM();
      source.reset({x:0,y:0,theta:0});
      const vm=source.voxelMap;
      for(let i=0;i<8;i++) {
        vm.insertRay(0,0,.15,2.5,1.5,.15,true,0,1);
        vm.insertRay(0,0,.4,-2.5,-1.5,.4,true,0,1);
      }
      vm.insertRay(0,0,.15,4,0,.15,false,0,1);
      vm.setGround(-3,2,.032,1);vm.updateDerived();
      const expected=[];
      vm.forEachOccupied(-8,-8,8,8,(x,y,z,l,g)=>expected.push([x,y,z,l,g]));
      const packet=encodeBrainMap(source);applyBrainMap(receiver,packet);
      const actual=[];
      receiver.voxelMap.forEachOccupied(-8,-8,8,8,(...p)=>actual.push(p));
      let gridErrors=0,groundErrors=0;
      for(let i=0;i<source.logOdds.length;i++) {
        if(Math.abs(source.logOdds[i]-receiver.logOdds[i])>.02501)gridErrors++;
        if(Number.isFinite(vm.groundZ[i]) && Math.abs(vm.groundZ[i]-receiver.voxelMap.groundAt(i))>.00101)groundErrors++;
      }
      const unrenderedBounds={...source.exploredBounds};
      const decodedBounds={...receiver.exploredBounds};
      const receiverRemote=receiver.remote;
      const match=expected.every(p=>actual.some(q=>Math.hypot(...p.slice(0,3).map((v,i)=>v-q[i]))<.0015&&p[4]===q[4]));
      receiver.setMap3DMode(true);receiver.setMapViewMode('manual');receiver._updateMapCamera();
      const target=actual.find(p=>p[2]>.3),camera=receiver._get3DCameraParams(800,600);
      const pixel=receiver._project3D(...target.slice(0,3),camera);
      const obstacleRejected=receiver.pickNavigationGoal(pixel.px,pixel.py,800,600)===null;
      const cached=vm.observedBounds(),cacheReused=vm.observedBounds()===cached;
      source.pose.x=6.1;source._checkAndShiftGridOrigin();
      const shiftedBounds=vm.observedBounds(),shiftedPacket=encodeBrainMap(source);
      applyBrainMap(receiver,shiftedPacket);
      const shifted=[];receiver.voxelMap.forEachOccupied(-8,-8,16,8,(...p)=>shifted.push(p));
      const shiftPreserved=receiver.gridOriginX===4&&expected.every(p=>shifted.some(q=>Math.hypot(...p.slice(0,3).map((v,i)=>v-q[i]))<.0015));
      let invalidRejected=false;
      try {applyBrainMap(source,new ArrayBuffer(4));} catch {invalidRejected=!source.remote;}
      const malformed=new ArrayBuffer(68),header=new DataView(malformed);
      header.setUint32(0,MAP_MAGIC,true);header.setUint32(48,100,true);
      let malformedRejected=false;
      try {applyBrainMap(source,malformed);} catch {malformedRejected=!source.remote;}
      // Reset must clear the replica even though the previous packet covered a larger area.
      source.reset({x:0,y:0,theta:0});applyBrainMap(receiver,encodeBrainMap(source));
      return {sourceVoxels:expected.length,receivedVoxels:actual.length,match,gridErrors,groundErrors,
        unrenderedBounds,decodedBounds,bytes:packet.byteLength,resetVoxels:receiver.voxelMap.n,
        receiverRemote,
        obstacleRejected,cacheReused,shiftPreserved,cacheShifted:shiftedBounds!==cached,invalidRejected,malformedRejected,
        resetKnown:receiver.logOdds.reduce((n,v)=>n+Number(v!==0),0)};
    });
    console.log(JSON.stringify(results));
    assert(results.sourceVoxels>=2 && results.receivedVoxels===results.sourceVoxels && results.match,'distant sensed voxels must survive publication');
    assert(results.receiverRemote,'map decoding must initialize its replica storage');
    assert(results.obstacleRejected,'received distant obstacles must reject clicks through them');
    assert(results.cacheReused&&results.cacheShifted&&results.shiftPreserved,'rolling-grid updates must invalidate bounds without moving surfaces');
    assert(results.invalidRejected,'invalid map headers must not change a local SLAM into a replica');
    assert(results.malformedRejected,'truncated payloads must be rejected before replacing local storage');
    assert.equal(results.gridErrors,0,'all known occupancy cells must survive quantized transport');
    assert.equal(results.groundErrors,0,'known floor heights must survive transport');
    assert.equal(results.resetVoxels,0);assert.equal(results.resetKnown,0);
    console.log('PASS unrendered map publication: distant obstacles, free cells, ground heights and reset');
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
