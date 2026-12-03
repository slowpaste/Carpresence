// Encoded depth must agree with independent CPU triangle intersections at pixel centres.
const assert = require('node:assert/strict');
const {chromium} = require('playwright');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  try {
    const page=await browser.newPage();
    await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const results=await page.evaluate(async()=>{
      const {SyntheticSCX30World,CAM_FOV_H_DEG}=await import('/js/sim-world.js');
      const {cameraPose,simCameraCal,setCameraCalOverride}=await import('/js/camera-model.js');
      setCameraCalOverride(simCameraCal());
      const sim=new SyntheticSCX30World(), canvas=document.createElement('canvas');
      const ctx=canvas.getContext('2d',{willReadFrequently:true}), results=[];
      for(const [width,height] of [[160,100],[320,200],[640,400],[127,79]]) {
        canvas.width=width;canvas.height=height;
        for(const pose of [{x:-1.18,y:-1.05,theta:.58,pitch:0,roll:0},{x:.4,y:1.4,theta:2.7,pitch:.03,roll:-.04}]) {
          Object.assign(sim.vehicle,pose,{z:0});
          sim.renderOnboardCamera(ctx,width,height,{groundTruth:true});
          const pixels=ctx.getImageData(0,0,width,height).data;
          const labels=new Set();
          for(let i=0;i<pixels.length;i+=4) labels.add(pixels[i]);
          const camera=cameraPose(sim.vehicle,pose), focal=width/2/Math.tan(CAM_FOV_H_DEG*Math.PI/360);
          let count=0,maxErrorM=0,semanticErrors=0,maxEnvelopeErrorM=0;
          const errors=[];
          const subpixelBits=sim.gl.getParameter(sim.gl.SUBPIXEL_BITS), subpixel=2**-subpixelBits;
          for(let v=3;v<height-3;v+=7) for(let u=3;u<width-3;u+=7) {
            const x=(u+.5-width/2)/focal,y=(v+.5-height/2)/focal;
            const ray=camera.fwd.map((a,i)=>a+x*camera.right[i]+y*camera.down[i]),length=Math.hypot(...ray);
            const direction=ray.map(a=>a/length), forward=direction.reduce((s,a,i)=>s+a*camera.fwd[i],0);
            const hit=sim._traceSensorMesh(camera.C,direction,14/forward,.04/forward);
            const i=(v*width+u)*4,label=pixels[i];
            if(!hit) { if(label!==128) semanticErrors++; continue; }
            const expected=hit.distance*forward,actual=(pixels[i+1]*256+pixels[i+2])/1000;
            const error=Math.abs(expected-actual);
            errors.push(error);
            maxErrorM=Math.max(maxErrorM,error);count++;
            // Raster vertices are snapped to the implementation's subpixel grid.
            // At silhouettes a 1/16-pixel shift can choose an entirely different surface.
            let lo=expected,hi=expected;
            if(error>.001) for(const du of [-subpixel,0,subpixel]) for(const dv of [-subpixel,0,subpixel]) {
              const xx=(u+.5+du-width/2)/focal,yy=(v+.5+dv-height/2)/focal;
              const rr=camera.fwd.map((a,k)=>a+xx*camera.right[k]+yy*camera.down[k]),ll=Math.hypot(...rr);
              const neighbour=sim._traceSensorMesh(camera.C,rr.map(a=>a/ll),14*ll,.04*ll);
              if(neighbour) {lo=Math.min(lo,neighbour.distance/ll);hi=Math.max(hi,neighbour.distance/ll);}
            }
            maxEnvelopeErrorM=Math.max(maxEnvelopeErrorM,lo-actual,actual-hi);
            if(label!==(hit.kind==='floor'?255:0)) semanticErrors++;
          }
          // A truth pass must not alter an ordinary RGB render or the canvas smoothing setting.
          sim.renderOnboardCamera(ctx,width,height);
          const before=ctx.getImageData(0,0,width,height).data;
          sim.renderOnboardCamera(ctx,width,height,{groundTruth:true});
          sim.renderOnboardCamera(ctx,width,height);
          const after=ctx.getImageData(0,0,width,height).data;
          errors.sort((a,b)=>a-b);
          results.push({width,height,labels:[...labels],count,maxCentreErrorM:maxErrorM,maxEnvelopeErrorM,
            p95CentreErrorM:errors[Math.floor(errors.length*.95)],subpixelBits,
            semanticErrors,rgbPreserved:before.every((v,i)=>v===after[i])});
        }
      }
      return results;
    });
    for(const r of results) {
      assert(r.labels.every(v=>[0,128,255].includes(v)),'truth labels must never be interpolated');
      assert(r.count>100 && r.maxEnvelopeErrorM<.0015,JSON.stringify(r));
      assert.equal(r.semanticErrors,0,JSON.stringify(r));
      assert(r.rgbPreserved,'truth rendering must preserve ordinary camera output');
    }
    console.log('PASS single-sample truth at native, resized and odd resolutions',JSON.stringify(results));
  } finally {await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
