// Exercise the injected accumulator independently of the browser scorer wrapper.
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const source=require('./colour-only-confidence.cjs')(fs.readFileSync(require.resolve('../public/js/splat-capture.js'),'utf8'));
const code=source.slice(source.indexOf('class Accum {'),source.indexOf('export class SplatCapture'))+';globalThis.Accum=Accum;';
const ctx={};vm.createContext(ctx);vm.runInContext(code,ctx);
const a=new ctx.Accum(.02);
a.add(0,0,0,0,0,0,0,1,1);a.add(0,.002,0,0,100,100,100,1,.1);
assert.equal(a.w[0],2,'image quality must not remove geometric support');
assert(Math.abs(a.lx[0]/a.w[0]-.001)<1e-12);
assert(Math.abs(a.r[0]/a.w[0]-100/11)<1e-9,'RGB needs independent confidence weights');
for(let i=0;i<100;i++)a.add(0,0,0,0,10,10,10,1,.1);
assert(a.w[0]<14&&a.cw[0]<14,'both histories must remain bounded');
a.add(0,.04,0,0,30,30,30,1,.2);a.retain(i=>i===1);
assert.equal(a.n,1);assert(Math.abs(a.cw[0]-.2)<1e-12,'compaction preserves color weight');
a.clear();assert.equal(a.cw[0],0);assert.equal(a.n,0);
console.log('PASS experimental color-only weight, geometry, cap, compaction and reset');
