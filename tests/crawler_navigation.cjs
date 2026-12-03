// End-to-end phone inputs: firmware twin, camera latency, noisy depth/rolling lidar and MuJoCo.
const {execFileSync}=require('node:child_process'),fs=require('node:fs'),assert=require('node:assert/strict');
const base=process.argv[2]||'http://127.0.0.1:18081',seeds=process.argv.slice(3).map(Number);
for(const seed of seeds.length?seeds:[1,7,29]) {
 const out=`runs/crawler-final-${seed}.json`;
 execFileSync(process.execPath,['tests/browser_bench.cjs',base+'/navbench.html?'+
  `physics=1&suite=crawler&premap=0&inputs=phone&camera=1&cameraHz=15&cameraDelay=50&geometry=mesh&lidarReal=1&sensors=d500,tof8&seed=${seed}&trace=1&timeout=35`,out],{stdio:'pipe',timeout:300000});
 const r=JSON.parse(fs.readFileSync(out,'utf8'));
 assert(r.physics);assert.deepEqual(r.localSource.changedDuringRun,[]);
 assert.equal(r.results.length,5);
 for(const t of r.results){assert(t.ok,`seed ${seed}: ${t.id}: ${t.navigationResult}`);assert.equal(t.contactS,0,t.id);assert(t.maxBodyRollDeg<25,t.id);}
 const ramp=r.results.find(t=>t.id==='ramp-up-down'),states=ramp.estimatorTrace.map(t=>t.actual);
 assert(Math.max(...states.map(t=>t.z))>.045,'physically ascend ramp');
 assert(Math.max(...states.map(t=>t.pitch))>.10&&Math.min(...states.map(t=>t.pitch))<-.10,'ascend and descend');
 const end=id=>r.results.find(t=>t.id===id).estimatorTrace.at(-1).actual.y;
 assert(end('wood-rug')>-.9&&end('thick-rug')>3.0&&end('threshold')>2.12&&end('ramp-up-down')>4.26&&end('ramp-return')<3.23,'cross the physical fixtures');
 console.log(`PASS crawler navigation seed ${seed}: 5/5, no wall/rock contacts; actual ramp ascent/descent`);
}
