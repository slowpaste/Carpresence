const assert=require('node:assert/strict');
(async()=>{
 const {auditRenderedPaint}=await import('./render-paint-audit.mjs');
 const pix=new Uint32Array(4),each=(x0,y0,x1,y1,cb)=>{cb(1,2,3);cb(4,5,6);};
 const s={_splat:{pix},colorCloud:{forEachColoured:each}};
 let i=0;
 const r=auditRenderedPaint(s,()=>{
  s._splat.pix.fill(0);
  s.colorCloud.forEachColoured(0,0,1,1,()=>{s._splat.pix[i++]=123;});
  s._splat.pix[0]=456; // A nearer occupied voxel overwrites the first color.
 });
 assert.deepEqual(r,{pixels:1,points:1,positions:[[4,5,6]]});
 assert.strictEqual(s._splat.pix,pix);assert.strictEqual(s.colorCloud.forEachColoured,each);
 assert.deepEqual([...pix],[456,123,0,0]);
 assert.throws(()=>auditRenderedPaint(s,()=>{throw Error('interrupted render');}),/interrupted render/);
 assert.strictEqual(s._splat.pix,pix);assert.strictEqual(s.colorCloud.forEachColoured,each);
 console.log('PASS final-pixel paint attribution, occlusion, pixel identity and exception cleanup');
})().catch(e=>{console.error(e);process.exitCode=1;});
