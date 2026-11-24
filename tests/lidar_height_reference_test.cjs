const assert=require('node:assert/strict');
(async()=>{
 const {VoxelMap,LikelihoodField}=await import('../public/js/mapping.js');
 const vm=new VoxelMap(32,.05);vm.addHit(-.3,0,.03,32);vm.addHit(.3,0,.11,32);vm.updateDerived();
 const low=vm.worldToCol(-.3,0),wall=vm.worldToCol(.3,0);
 assert(!vm.hasOccupiedHeight(low,.085,.135));assert(vm.hasOccupiedHeight(wall,.085,.135));
 const field=new LikelihoodField(64,.025);
 field.buildFromGridCentroids(vm.logOdds2D,vm.colFx,vm.colFy,32,-.8,-.8,.05,0,0,.6,.025,
  col=>vm.hasOccupiedHeight(col,.085,.135));
 assert(field.nearest(-.3,0)<.01);assert(field.nearest(.3,0)>.3);
 assert(vm.logOdds2D[low]>.75,'scan reference filtering must retain the low measured obstacle');
 vm.lo.fill(-32);assert(!vm.hasOccupiedHeight(wall,.085,.135),'contradicted surfaces leave the reference');
 console.log('PASS lidar-height reference excludes low terrain without deleting its measured surface');
})().catch(e=>{console.error(e);process.exitCode=1;});
