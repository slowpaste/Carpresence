const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
const {startServer}=require('./isolated_server.cjs');
(async()=>{
 const server=await startServer();let browser;
 try{
  browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader','--disable-background-timer-throttling']});
  const context=await browser.newContext({viewport:{width:1440,height:1000}}),errors=[];
  await context.addInitScript(()=>Object.defineProperty(navigator,'getGamepads',{value:()=>[],configurable:true}));
  const cockpit=await context.newPage();cockpit.on('pageerror',e=>errors.push(e.message));
  await cockpit.goto(server.url+'/');await cockpit.waitForFunction(()=>window.__SCX30_APP__?.camNav?.()?.frame);
  await cockpit.locator('#chk-sim-share').check({force:true});
  const vr=await context.newPage();vr.on('pageerror',e=>errors.push(e.message));
  await vr.goto(server.url+'/vr.html?test=1');
  await vr.waitForFunction(()=>window.__VR__?.link.capture.points.n>20,{},{timeout:30000});
  assert.equal(await vr.evaluate(()=>window.__VR__.dash.buttons.find(b=>b.id==='view').label()),'View\nFused');
  const initial=await vr.evaluate(()=>{
   const v=window.__VR__,t=v._test;return{...v.stats(),ui:{...v.ui},raw:v.link.capture.points.n,
    shownCamera:v.dash.camMesh.visible,opacity:t.proj.material.opacity,surface:t.proj._surfaceKey,
    calibration:v.link.cameraCalibration,feed:{...v.link.colourFeed.stats},floorDepthWrite:v.cloud.floorMaterial.depthWrite,
    legacyPaint:typeof v.cloud.setPaint,shader:v.consoleErrors};
  });
  assert.equal(initial.ui.view,'map');assert.equal(initial.ui.colour,'camera');assert.equal(initial.shownCamera,false);
  assert.equal(initial.opacity,.85);assert.equal(initial.surface,'sphere:1.5');assert(initial.cloud.coloured>0);
  assert.equal(initial.floorDepthWrite,false);assert.equal(initial.legacyPaint,'undefined');assert(initial.feed.exposureMatched>0);
  assert(initial.calibration.source.includes('2026-11-23'));assert.deepEqual(initial.shader,[]);
  fs.mkdirSync('runs',{recursive:true});await vr.screenshot({path:'runs/vr-parity-map.png'});
  const controls=await vr.evaluate(async()=>{
   const v=window.__VR__,click=id=>{const b=v.dash.buttons.find(b=>b.id===id);return v.dash.clickAt({x:b.x+b.w/2,y:b.y+b.h/2});};
   click('view');await new Promise(r=>setTimeout(r,150));const split={view:v.ui.view,cam:v.dash.camMesh.visible,proj:v._test.proj.group.visible};
   click('proj');await new Promise(r=>setTimeout(r,100));const enabled=v._test.proj.group.visible;
   click('tof');const off=!v.ui.tof;click('tof');const on=v.ui.tof;
   click('colour');await new Promise(r=>setTimeout(r,100));const height=v.ui.colour;click('colour');
   v.setMode('driver','locked');await new Promise(r=>setTimeout(r,150));
   const driver={head:v.stats().headToCamM,outline:v._test.truck.footprint.visible,frustum:v._test.proj.lines.visible};
   return{split,enabled,off,on,height,driver};
  });
  assert.deepEqual(controls.split,{view:'split',cam:true,proj:false});assert(controls.enabled&&controls.off&&controls.on);
  assert.equal(controls.height,'height');assert(controls.driver.head<.001&&controls.driver.outline&&!controls.driver.frustum);
  await vr.screenshot({path:'runs/vr-parity-driver-split.png'});
  const overlay=await vr.evaluate(()=>{
   const v=window.__VR__,t=v._test;
   v.link.vslam.projectedTofZones=[{uNorm:.4,vNorm:.4,wNorm:.15,hNorm:.15,distM:.12,isObstacle:true},
    {uNorm:.6,vNorm:.4,wNorm:.15,hNorm:.15,distM:2,isObstacle:false}];
   v.link.tofAt=performance.now();
   const diff=()=>{const f=t.getShownFrame(),c=document.createElement('canvas');c.width=f.w;c.height=f.h;
    c.getContext('2d').drawImage(f.bmp,0,0);const a=c.getContext('2d').getImageData(0,0,f.w,f.h).data;
    const b=t.frameCanvas.getContext('2d').getImageData(0,0,f.w,f.h).data;
    let n=0;for(let i=0;i<a.length;i+=4)if(a[i]!==b[i]||a[i+1]!==b[i+1]||a[i+2]!==b[i+2])n++;return n;};
   v.ui.tof=true;v.snapshot();const on=diff();v.ui.tof=false;v.snapshot();const off=diff();
   v.ui.tof=true;v.link.tofAt=performance.now()-700;v.snapshot();return{on,off,expired:diff()};
  });
  assert(overlay.on>100);assert.equal(overlay.off,0);assert.equal(overlay.expired,0);
  // Independently exercise measured floors and vertical voxel color addresses.
  const geometry=await vr.evaluate(async()=>{
   const {PointCloud}=await import('/js/vr-cloud.js'),{MonocularIMUVSLAM}=await import('/js/vslam.js');
   const {surfaceCell}=await import('/js/mapping.js');
   const s=new MonocularIMUVSLAM(),vm=s.voxelMap;
   const points=[[0,0,-.01,true],[0,0,.1,false],[0,0,.2,false]];
   vm.forEachOccupied=(a,b,c,d,fn)=>{for(const [x,y,z,f] of points)fn(x,y,z,1,f,surfaceCell(vm,x,y,z));};
   const paint={forEachColoured(a,b,c,d,fn){fn(0,0,-.01,255,0,0);fn(0,0,.1,0,255,0);}};
   const cloud=new PointCloud();cloud.rebuild(s,{floor:false,colours:paint});
   const rgb=Array.from(cloud.points.geometry.attributes.aColor.array);
   const result={vox:cloud.nVox,direct:cloud.directPaint,floor:cloud.nFloor,rgb,depthWrite:cloud.floorMaterial.depthWrite};
   cloud.rebuild(s,{floor:false});result.heightRGB=Array.from(cloud.points.geometry.attributes.aColor.array);
   return result;
  });
  assert.equal(geometry.vox,3);assert.equal(geometry.direct,2);assert.equal(geometry.floor,0);
  assert.deepEqual(geometry.rgb.slice(0,6),[1,0,0,0,1,0]);assert(geometry.rgb[6]>.4&&geometry.rgb[6]<.5);
  assert(geometry.heightRGB.some(n=>n>0&&n<1),'height palette retains fractional RGB channels');
  const beforeKey=await vr.evaluate(()=>({crawl:window.__VR__.driver.crawl,mode:window.__VR__.ui.mode,view:window.__VR__.ui.view}));
  await vr.keyboard.press('m');await vr.waitForTimeout(100);
  const afterMap=await vr.evaluate(()=>({crawl:window.__VR__.driver.crawl,mode:window.__VR__.ui.mode,view:window.__VR__.ui.view}));
  assert.equal(afterMap.crawl,beforeKey.crawl);assert.equal(afterMap.mode,beforeKey.mode);assert.notEqual(afterMap.view,beforeKey.view);
  await vr.keyboard.press('v');await vr.waitForTimeout(100);
  const afterView=await vr.evaluate(()=>({mode:window.__VR__.ui.mode,view:window.__VR__.ui.view}));
  assert.notEqual(afterView.mode,afterMap.mode);assert.equal(afterView.view,afterMap.view);
  await vr.evaluate(()=>window.__VR__.driver.follow());
  await cockpit.waitForFunction(()=>window.__SCX30_APP__.follower.active,{},{timeout:5000});
  await vr.waitForFunction(()=>window.__VR__.link.brain?.follow?.active,{},{timeout:5000});
  await vr.evaluate(()=>window.__VR__.driver.tick(performance.now(),.4,0,'test'));
  await cockpit.waitForFunction(()=>!window.__SCX30_APP__.follower.active,{},{timeout:5000});
  assert.deepEqual(errors,[]);assert.deepEqual(await vr.evaluate(()=>window.__VR__.consoleErrors),[]);
  console.log('PASS VR measured painting, calibrated exposure matching, Map/Split, sphere, layers, driver pose and shader',JSON.stringify({initial,controls,overlay,geometry}));
 }finally{await browser?.close();await server.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
