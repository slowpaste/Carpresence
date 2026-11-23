const assert=require('node:assert/strict');
const {chromium}=require('playwright');
const fs=require('node:fs'),path=require('node:path');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try {
    const page=await browser.newPage();
    await page.route('**/__test_measured_floor.mjs',route=>route.fulfill({contentType:'application/javascript',body:fs.readFileSync(path.join(__dirname,'measured-floor.mjs'),'utf8')}));
    await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const r=await page.evaluate(async()=>{
      const {SplatCapture}=await import('/js/splat-capture.js');
      const {installMeasuredFloorProjection}=await import('/__test_measured_floor.mjs');
      const {PaintDepth}=await import('/js/paint-depth.js');
      const {distortToPixel}=await import('/js/camera-model.js');
      const canvas=document.createElement('canvas');canvas.width=240;canvas.height=150;
      const scan=[],raw=[];
      for(let row=0;row<8;row++)for(let col=0;col<8;col++){
        const p=[.3+row*.04,(col-3.5)*.04,.004+.003*Math.sin(row*13+col*7)];
        raw.push(p);scan.push(...p,0,2);
      }
      const v={pose:{x:0,y:0,z:0,theta:0},attitude:{pitch:0,roll:0},
        keyframes:[{pose:{x:0,y:0,theta:0}}],lastScanWorld:scan};
      const initialScan=scan.slice(),c=new SplatCapture();
      const projected=[];c._colourAt=(x,y,z)=>{projected.push([x,y,z]);return [100,120,140,1];};
      installMeasuredFloorProjection(c,{PaintDepth,distortToPixel});
      c.update(canvas,v,{t:0,frameId:1});
      const stored=[];c.forEachColoured(-8,-8,8,8,(x,y,z)=>stored.push([x,y,z]));
      return {count:stored.length,adjusted:c.stats.denoisedHits,
        allRaw:stored.every(p=>raw.some(q=>Math.hypot(...p.map((x,i)=>x-q[i]))<1e-7)),
        changedProjection:projected.filter((p,i)=>Math.abs(p[2]-raw[i][2])>1e-6).length,
        inputUnchanged:scan.every((x,i)=>x===initialScan[i])};
    });
    assert.equal(r.count,64);assert(r.adjusted>20&&r.changedProjection>20);assert(r.allRaw&&r.inputUnchanged);
    console.log('PASS floor colour projection leaves stored XYZ and navigation inputs unchanged',r);
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
