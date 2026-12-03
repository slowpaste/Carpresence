// Cell identity remains unique across packed-coordinate boundaries and retention compaction.
const assert=require('node:assert/strict'),{pathToFileURL}=require('node:url'),path=require('node:path');
(async()=>{
 const {SplatCapture}=await import(pathToFileURL(path.resolve(__dirname,'../public/js/splat-capture.js')));
 const c=new SplatCapture(),a=c.points;
 const points=[[0,0,0,0],[0,20.46,0,0],[0,20.48,0,0],[0,-20.48,0,0],[0,-20.5,0,0],
  [0,0,20.48,0],[0,0,-20.5,0],[0,0,0,2.56],[0,0,0,-2.58],[0,25,-25,3],
  [1,-20.48,0,0],[8388608,-20.48,0,0]];
 const keys=points.map(p=>a.add(...p,100,110,120,1));
 assert.equal(a.n,points.length);assert.equal(new Set(keys).size,points.length,'overflow digits cannot alias cells or anchors');
 assert.equal(keys[0],((1024*2048)+1024)*256+128,'ordinary packed keys remain unchanged');
 assert.equal(typeof keys[1],'number');assert.equal(typeof keys[2],'string');
 const key=a.add(0,25.001,-24.999,3.001,120,130,140,1);
 assert.equal(key,keys[9]);assert.equal(a.n,points.length);let i=a.index.get(key);
 assert.equal(a.w[i],2);assert.equal(a.r[i]/a.w[i],110);
 const before=a.n;
 for(const p of [[0,NaN,0,0],[0,Infinity,0,0],[0,1e20,0,0],[-1,0,0,0],[.5,0,0,0],[2147483648,0,0,0]])
  assert.equal(a.add(...p,1,2,3,1),undefined);
 assert.equal(a.n,before,'invalid/unrepresentable coordinates cannot create entries');
 a.retain(j=>j===0||j===i);assert.equal(a.n,2);assert.equal(a.index.get(key),1);
 assert.equal(a.add(0,25,-25,3,110,120,130,1),key);assert.equal(a.n,2);
 a.clear();assert.equal(a.index.size,0);assert.equal(a.n,0);assert.equal(a.add(0,25,-25,3,1,2,3,1),key);assert.equal(a.w[0],1);
 console.log('PASS packed/fallback cell identity, boundaries, accumulation, compaction and reset');
})().catch(e=>{console.error(e);process.exitCode=1;});
