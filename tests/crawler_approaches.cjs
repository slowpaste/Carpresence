const {execFileSync}=require('node:child_process'),fs=require('node:fs'),assert=require('node:assert/strict');
const base=process.argv[2]||'http://127.0.0.1:18081';
for(const inputs of ['phone','cockpit'])for(const seed of [1,7,29]) {
 const out=`runs/crawler-approaches-${inputs}-${seed}.json`;
 execFileSync(process.execPath,['tests/browser_bench.cjs',base+'/navbench.html?'+
  `physics=1&suite=crawler&approaches=1&tasks=threshold-oblique-left,threshold-oblique-right,threshold-close&premap=0&inputs=${inputs}&camera=1&cameraHz=15&cameraDelay=50&geometry=mesh&lidarReal=1&sensors=d500,tof8&seed=${seed}&trace=1&timeout=35`,out],{stdio:'pipe',timeout:300000});
 const r=JSON.parse(fs.readFileSync(out,'utf8'));assert(r.physics);assert.equal(r.results.length,3);
 assert.deepEqual(r.localSource.changedDuringRun,[]);
 for(const t of r.results){assert(t.ok,`${inputs}/${seed}/${t.id}: ${t.navigationResult}`);
  assert(t.terrainRecoveries<=1,`${t.id}: repeated retreats`);assert.equal(t.contactS,0,t.id);
  if(t.id==='threshold-close')assert(!t.states.COLLISION_REVERSE,`${t.id}: unnecessary straight-on retreat`);
  assert(t.estimatorTrace.at(-1).actual.y>2.12,`${t.id}: actual crossing`);
 }
 console.log(`PASS ${inputs} seed ${seed}: three autonomous crossings; retreats ${r.results.map(t=>t.terrainRecoveries).join('/')}`);
}
