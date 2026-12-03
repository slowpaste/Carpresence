// Verify measured hardware geometry and distorted rendering against independent mesh rays.
const { chromium } = require('playwright');
const assert = require('node:assert/strict');
(async () => {
  const browser = await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  try {
    const page = await browser.newPage(), errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.goto(process.argv[2] || 'http://127.0.0.1:18081/');
    await page.waitForFunction(()=>window.__SCX30_APP__?.simWorld && window.__SCX30_APP__.simSensors.stats.depth>0);
    const result=await page.evaluate(async()=>{
      const {LAYOUT,CAMERA_CAL}=await import('/js/vehicle-spec.js');
      const {SyntheticSCX30World}=await import('/js/sim-world.js');
      const {cameraPose}=await import('/js/splat-capture.js');
      const {simCameraCal,setCameraCalOverride,forFrame,pixelToNormalised}=await import('/js/camera-model.js');
      const {TriangleScene}=await import('/js/ray-scene.js');
      const app=window.__SCX30_APP__, sim=new SyntheticSCX30World();
      sim.sensorGeometry='mesh'; sim.cameraModel='real'; setCameraCalOverride(simCameraCal('real'));
      const perimeter=sim.samplePerimeterToF3();
      const scene=new TriangleScene([{...sim.batchFloor,kind:'floor'},{...sim.batchRug,kind:'floor'},
        {...sim.batchRoom,kind:'wall'},{...sim.batchRocks,kind:'rock'}]);
      const w=320,h=200,canvas=document.createElement('canvas');canvas.width=w;canvas.height=h;
      const ctx=canvas.getContext('2d',{willReadFrequently:true}),k=forFrame(simCameraCal('real'),w,h);
      const depthErrors=[];let labelsWrong=0,checked=0;
      for(const [x,y,theta] of [[-1.18,-1.05,.3],[.8,.3,2.1],[-.8,2.9,-.7]]){
        Object.assign(sim.vehicle,{x,y,theta,z:0,pitch:0,roll:0,R:null});
        sim.renderOnboardCamera(ctx,w,h,{groundTruth:true});
        const pixels=ctx.getImageData(0,0,w,h).data,cam=cameraPose(sim.vehicle,{pitch:0,roll:0});
        for(let v=8;v<h-8;v+=7)for(let u=8;u<w-8;u+=7){
          const [nx,ny]=pixelToNormalised(u,v,k);
          const d=cam.fwd.map((a,i)=>a+nx*cam.right[i]+ny*cam.down[i]),len=Math.hypot(...d);
          const hit=scene.trace(cam.C,d.map(a=>a/len),15,.001);if(!hit)continue;
          const expected=hit.distance/len,idx=(v*w+u)*4,label=pixels[idx];
          // Skip silhouettes, where the finite raster footprint spans two surfaces.
          const neighbours=[idx-4,idx+4,idx-w*4,idx+w*4];
          const depths=neighbours.map(j=>(pixels[j+1]*256+pixels[j+2])/1000);
          if(neighbours.some(j=>pixels[j]!==label)||Math.max(...depths)-Math.min(...depths)>.06)continue;
          if(label!==0&&label!==255)continue;
          checked++;if((label===255)!==(hit.kind==='floor'))labelsWrong++;
          depthErrors.push(Math.abs(expected-(pixels[idx+1]*256+pixels[idx+2])/1000));
        }
      }
      depthErrors.sort((a,b)=>a-b);
      return {enabled:app.vslam.sensorConfig.frontTof8x8,model:app.simWorld.cameraModel,
        height:LAYOUT.tof8x8Z,pitch:LAYOUT.tof8x8PitchDownRad*180/Math.PI,
        source:CAMERA_CAL.source,perimeter:Object.keys(perimeter),
        heights:Object.entries(perimeter).map(([id,p])=>[p.mountZ,LAYOUT.tofs[id].z]),
        checked,labelsWrong,p95:depthErrors[Math.floor(depthErrors.length*.95)]};
    });
    assert(result.enabled); assert.equal(result.model,'real');
    assert.equal(result.height,.053);assert(Math.abs(result.pitch-6.9)<1e-10);
    assert.equal(result.source,'calibrate.html 2026-11-23');
    assert.deepEqual(result.perimeter,['left','right','rear']);
    for(const [actual,expected] of result.heights)assert.equal(actual,expected);
    assert(result.checked>1000,JSON.stringify(result));
    assert(result.labelsWrong/result.checked<.01,JSON.stringify(result));
    assert(result.p95<.015,JSON.stringify(result));
    assert.deepEqual(errors,[]);
    console.log('PASS measured truck loadout, mount heights and distorted camera mesh-ray agreement',JSON.stringify(result));
  } finally {await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
