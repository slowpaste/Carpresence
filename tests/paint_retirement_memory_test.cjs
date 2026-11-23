// Reclaim only unused capacity after retirement; survivor XYZ/RGB must remain exact.
const {createHash}=require('node:crypto');
const assert=require('node:assert/strict'),{pathToFileURL}=require('node:url'),path=require('node:path'),fs=require('node:fs');
(async()=>{
 const source=path.resolve(__dirname,'../public/js/splat-capture.js'),hash=p=>createHash('sha256').update(fs.readFileSync(p)).digest('hex'),sourceSha256=hash(source);
 const {SplatCapture}=await import(pathToFileURL(source));
 const c=new SplatCapture();c._anchors=Array.from({length:32},(_,i)=>({pose:{x:i*.001,y:0,theta:i*.01}}));c._kfArr=c._anchors;
 const bytes=()=>['lx','ly','z','r','g','b','w','anchor'].reduce((n,k)=>n+c.points[k].byteLength,0)+(c._worldCache?.points.buffer.byteLength||0);
 for(let i=0;i<200000;i++)c.points.add(i%32,(i%500)*.02-5+(i%2?30:0),Math.floor(i/500)*.02-4,.1,i%256,80,120,1);
 const before=c._worldPoints(.4).slice(),initial={points:c.points.n,capacity:c.points.cap,bytes:bytes()};
 const expected=[];for(let i=0;i<200000;i+=197)expected.push(...before.subarray(i*6,i*6+6));
 const removed=c.points.retain(i=>i%197===0),after=c._worldPoints(.4);
 assert.equal(after.length,expected.length);assert(after.every((v,i)=>Object.is(v,expected[i])),'retirement/resize cannot change a surviving point');
 const trimmed={points:c.points.n,capacity:c.points.cap,bytes:bytes(),removed,exact:true};
 const survivorCount=c.points.n;
 for(let i=0;i<6000;i++)c.points.add(0,100+i*.02,100,.1,30,40,50,1);
 const grown=c._worldPoints(.4);assert(grown.subarray(0,expected.length).every((v,i)=>Object.is(v,expected[i])));
 assert.equal(c.points.n,survivorCount+6000);const reuse={points:c.points.n,capacity:c.points.cap,bytes:bytes(),survivorsExact:true};
 const buffer=c.points.lx;assert.equal(c.points.retain(()=>true),0);assert.equal(c.points.lx,buffer,'no-op retention must not churn buffers');
 c.points.retain(()=>false);c._worldPoints(.4);const empty={points:c.points.n,capacity:c.points.cap,bytes:bytes()};
 assert.equal(hash(source),sourceSha256,'source changed during retirement profile');
 const report={sourceSha256,testSha256:hash(__filename),initial,trimmed,reuse,empty};fs.mkdirSync('runs',{recursive:true});fs.writeFileSync('runs/paint-retirement-memory.json',JSON.stringify(report,null,2));console.log(JSON.stringify(report));
 assert.equal(trimmed.capacity,4096,'sparse survivors must not retain peak-sized buffers');assert.equal(empty.capacity,4096);assert.equal(empty.points,0);
 console.log('PASS retirement compaction, unused-buffer reclamation, no-op stability and subsequent regrowth');
})().catch(e=>{console.error(e);process.exitCode=1;});
