const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
(async()=>{
 const base=process.argv[2]||'http://127.0.0.1:18081';
 const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 try{
  const errors=[],results=[];fs.mkdirSync('runs',{recursive:true});
  for(const [name,width,height,mobile] of [['desktop',1440,1000,false],['phone-wide',844,390,true],['phone-tall',390,844,true]]){
   const page=await browser.newPage({viewport:{width,height},hasTouch:mobile,isMobile:mobile});
   page.on('pageerror',e=>errors.push(e.message));
   await page.goto(base+'/?mobile='+(mobile?'1':'0'));
   await page.waitForFunction(()=>window.__SCX30_APP__?.camNav?.()?.frame);
   assert.equal((await page.locator('#btn-mview-map').innerText()).trim(),'Fused');
   const state=()=>page.evaluate(()=>{
    const a=window.__SCX30_APP__,rect=id=>{const e=document.getElementById(id),r=e.getBoundingClientRect();return {x:r.x,y:r.y,w:r.width,h:r.height,visible:!!(r.width&&r.height)&&getComputedStyle(e).display!=='none'}};
    return {mode:a.state.viewMode,projection:a.state.mapLayers.camProject,camera:rect('view-camera-box'),map:rect('view-map-box'),
      button:rect('btn-map-projection'),stage:rect('pip-stage'),pressed:document.getElementById('btn-map-projection').getAttribute('aria-pressed'),goal:a.vslam.goal};
   });
   const initial=await state();assert.equal(initial.mode,'map');assert.equal(initial.projection,'sphere');assert(!initial.camera.visible&&!initial.button.visible);
   assert(Math.abs(initial.map.w-initial.stage.w)<3&&Math.abs(initial.map.h-initial.stage.h)<3,JSON.stringify(initial));
   if(mobile)await page.locator('#btn-mbar').click();
   await page.locator('#btn-mview-split').click();
   if(mobile)await page.locator('#btn-mbar').click();
   const split=await state();assert(split.camera.visible&&split.map.visible&&split.button.visible);assert.equal(split.projection,'off');
   if(width>height)assert(split.camera.x+split.camera.w<=split.map.x+2,JSON.stringify(split));
   else assert(split.camera.y+split.camera.h<=split.map.y+2,JSON.stringify(split));
   const goal=split.goal;await page.locator('#btn-map-projection').click();
   assert.equal((await state()).projection,'sphere');assert.equal((await state()).pressed,'true');assert.deepEqual((await state()).goal,goal);
   await page.screenshot({path:'runs/view-'+name+'-split.png'});
   if(mobile)await page.locator('#btn-mbar').click();
   await page.locator('#btn-mview-map').click();
   if(mobile)await page.locator('#btn-mbar').click();
   assert.equal((await state()).projection,'sphere');assert(!(await state()).camera.visible);
   if(!mobile){
    await page.keyboard.press('v');await page.waitForFunction(()=>window.__SCX30_APP__.state.viewMode==='split');
    assert.equal((await state()).projection,'sphere','split preference survives map switch');
    await page.locator('#btn-map-projection').click();assert.equal((await state()).projection,'off');
    await page.keyboard.press('v');await page.waitForFunction(()=>window.__SCX30_APP__.state.viewMode==='map');
   }
   const zoom=await page.evaluate(()=>{
    const a=window.__SCX30_APP__,s=a.vslam;s.setMapViewMode('follow');s.zoomMap(.0001);
    const c=document.getElementById('map-canvas'),p=s.pose,cam=s._get3DCameraParams(c.width,c.height);
    cam.cx=p.x;cam.cy=p.y;
    const corners=[];for(const x of [-.081,.081])for(const y of [-.036,.036])for(const z of [0,.12]){
      const q=s._project3D(p.x+x*Math.cos(p.theta)-y*Math.sin(p.theta),p.y+x*Math.sin(p.theta)+y*Math.cos(p.theta),z,cam);if(q)corners.push(q);
    }
    const span=Math.max(...corners.map(p=>p.px))-Math.min(...corners.map(p=>p.px));
    return {spanM:s.mapView.spanM,carFraction:span/Math.min(c.width,c.height),distance:cam.dist};
   });
   assert.equal(zoom.spanM,.35);assert(zoom.carFraction>.3,JSON.stringify(zoom));
   await page.waitForTimeout(200);await page.screenshot({path:'runs/view-'+name+'-close.png'});
   results.push({name,initial,split,zoom});await page.close();
  }
  assert.deepEqual(errors,[]);console.log('PASS map/split layouts, projected defaults, corner toggle, keyboard, touch and close zoom',JSON.stringify(results));
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
