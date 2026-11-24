const assert=require('node:assert/strict');
(async()=>{
 const {VoxelMap,surfaceCell}=await import('../public/js/mapping.js');
 const map=()=>{const vm=new VoxelMap(32,.05);vm.setGround(0,0,0);return vm;};
 const blocked=vm=>{vm.updateDerived();return vm.logOdds2D[vm.worldToCol(0,0)]>.75;};
 for(const height of [-.01,0,.019,.0201,.024,.0248,.166,.17,.20]){
  const vm=map();vm.addHit(0,0,height,32);assert(!blocked(vm),'outside-band measured height '+height);
 }
 for(const height of [.0252,.026,.03,.06,.10,.164]){
  const vm=map();vm.addHit(0,0,height,32);assert(blocked(vm),'in-band measured height '+height);
 }
 const mixed=map();mixed.addHit(0,0,.03,32);
 for(let i=0;i<30;i++)mixed.addHit(0,0,.021,14);
 assert(blocked(mixed),'repeated floor returns must not average away a 3 cm obstacle in the same voxel');
 const cell=surfaceCell(mixed,0,0,.03),col=mixed.worldToCol(0,0),span=mixed.heightSpan[cell];
 mixed.shift(1,0);assert.equal(mixed.heightSpan[surfaceCell(mixed,0,0,.03)],span);assert(blocked(mixed));
 mixed.lo[surfaceCell(mixed,0,0,.03)]=-32;
 for(let i=0;i<8;i++)mixed.addHit(0,0,.021,14);
 assert(!blocked(mixed),'contradicted old obstacle interval must retire');
 const stamped=map();stamped.addHit(0,0,.021,14);stamped.stampObstacle(0,0,4);
 assert(blocked(stamped),'contact stamp overrides a floor centroid in the same voxel');
 stamped.clearFootprint(0,0);assert(!blocked(stamped));
 mixed.clear();assert(mixed.heightSpan.every(v=>v===0));
 console.log('PASS measured height band, floor/overhang exclusion, thin obstacles, mixed voxels, free retirement, contact stamps, shift and reset');
})().catch(e=>{console.error(e);process.exitCode=1;});
