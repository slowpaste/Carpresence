const assert=require('node:assert/strict');
(async()=>{
  const {closestTriangle,nearestSurface}=await import('./surface-score.mjs');
  const a=[0,0,0],b=[2,0,0],c=[0,2,0];
  for(const [p,q] of [[[.5,.5,3],[.5,.5,0]],[[-1,-1,0],a],[[3,0,0],b],[[0,3,0],c],[[2,2,1],[1,1,0]],[[1,-1,0],[1,0,0]],[[-1,1,0],[0,1,0]]]) {
    assert(Math.hypot(...closestTriangle(p,a,b,c).map((v,i)=>v-q[i]))<1e-10);
  }
  assert.deepEqual(closestTriangle([0,0,1],a,a,a),a);
  assert.deepEqual(closestTriangle([1,1,0],a,a,b),[1,0,0]);
  assert.deepEqual(closestTriangle([1.5,1,0],a,[1,0,0],b),[1.5,0,0]);
  const {TriangleScene}=await import('../public/js/ray-scene.js');
  const mesh={vertices:new Float32Array([...a,...Array(8).fill(0),...b,...Array(8).fill(0),...c,...Array(8).fill(0)]),indices:[0,1,2]};
  const transform=[0,0,1,0,0,1,0,0,-1,0,0,0,4,5,6,1];
  const scene=new TriangleScene([{mesh,model:transform,kind:'wall',cull:false}]);
  const q=nearestSurface(scene,[7,5.5,6.5]);
  assert(Math.abs(q.distance-3)<1e-8);assert.deepEqual(q.point,[4,5.5,6.5]);assert.equal(q.kind,'wall');
  assert.equal(nearestSurface(new TriangleScene([]),[0,0,0]).distance,Infinity);
  const many=new TriangleScene(Array.from({length:32},(_,i)=>({mesh,kind:'floor',
    model:[1,0,0,0,0,1,0,0,0,0,1,0,i*4,0,0,1]})));
  for(let i=0;i<32;i++) {
    const hit=nearestSurface(many,[i*4+.5,.5,.01+i*.01]);
    assert(Math.abs(hit.distance-(.01+i*.01))<1e-8);
  }
  const floor=new TriangleScene([{mesh,kind:'floor',cull:false}]);
  const origin=[0,.2,.07],noisy=[1,.2,.005],d=noisy.map((v,i)=>v-origin[i]);
  const len=Math.hypot(...d),hit=floor.trace(origin,d.map(v=>v/len),2,.001);
  assert(Math.abs(nearestSurface(floor,noisy).distance-.005)<1e-10);
  assert(hit.distance-len>.07,'5 mm floor height noise can produce over 7 cm grazing-view depth discrepancy');
  console.log('PASS independent finite-triangle surface scoring: faces, edges, vertices, transforms and empty meshes');
})().catch(e=>{console.error(e);process.exitCode=1;});
