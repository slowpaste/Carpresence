const assert=require('node:assert/strict');
(async()=>{
  const {denoiseMeasuredFloor}=await import('./measured-floor.mjs');
  const make=(height=0,source=2,line=false)=>{
    const points=[],sources=[],truth=[];
    for(let row=0;row<8;row++)for(let col=0;col<8;col++){
      const x=.3+row*.04,y=line?0:(col-3.5)*.04,z=height+.003*Math.sin(row*13+col*7);
      points.push(x,y,z);sources.push(source);truth.push(height);
    }
    return {points,sources,truth};
  };
  for(const height of [0,.004]){
    const f=make(height),original=f.points.slice(),r=denoiseMeasuredFloor(f.points,f.sources);
    const mse=p=>f.truth.reduce((s,z,i)=>s+(p[i*3+2]-z)**2,0)/f.truth.length;
    assert(r.adjusted>20);assert(mse(r.points)<mse(f.points)*.6);
    assert.deepEqual(f.points,original,'raw range geometry must remain untouched');
    for(let i=0;i<f.points.length;i+=3)assert.deepEqual(r.points.slice(i,i+2),f.points.slice(i,i+2));
    if(height)assert(Math.abs(r.points.filter((_,i)=>i%3===2).reduce((s,z)=>s+z,0)/64-height)<.001,'retain small rug height');
  }
  for(const f of [make(.04),make(0,0),make(0,2,true)])assert.equal(denoiseMeasuredFloor(f.points,f.sources).adjusted,0);
  const sparse=make();assert.equal(denoiseMeasuredFloor(sparse.points.slice(0,12),sparse.sources.slice(0,4)).adjusted,0);
  const large=make();assert.equal(denoiseMeasuredFloor([...large.points,...large.points,...large.points],[...large.sources,...large.sources,...large.sources]).adjusted,0);
  console.log('PASS measured-plane denoising controls: floor, rug, raw geometry, non-ToF, collinearity and insufficient support');
})().catch(e=>{console.error(e);process.exitCode=1;});
