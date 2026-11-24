const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{const b=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});try{
 const p=await b.newPage({viewport:{width:1200,height:900},hasTouch:true}),errors=[];
 p.on('pageerror',e=>errors.push(e.message));await p.goto(process.argv[2]||'http://127.0.0.1:18081/');
 await p.waitForFunction(()=>window.__SCX30_APP__?.capture);
 await p.waitForTimeout(1000); // Let the responsive canvas finish its first layout/resize.
 await p.evaluate(()=>{const a=window.__SCX30_APP__;window.driveTaps=0;
  window.pointerLog=[];for(const name of ['pointerdown','pointerup','pointermove','pointercancel','lostpointercapture'])
   document.getElementById('map-canvas').addEventListener(name,e=>window.pointerLog.push([name,e.pointerId,e.clientX,e.clientY]));
  a.vslam.pickNavigationGoal=()=>({x:.5,y:.2});a.vslam.planPathTo=()=>window.driveTaps++;
 });
 const reset=async(is3D=true)=>p.evaluate(is3D=>{const a=window.__SCX30_APP__;a.applyInputProfile('desk',{force:true});
  Object.assign(a.vslam.mapView,{is3D,orient:'map',mode:'manual',cx:0,cy:0,spanM:3,spanTarget:null,
   orbitYaw:-.4,orbitPitch:.7,rot2D:0,userRot2D:0,rotVel:0});window.driveTaps=0;
 },is3D);
 const state=()=>p.evaluate(()=>({...window.__SCX30_APP__.vslam.mapView,taps:window.driveTaps}));
 const box=await p.locator('#map-canvas').boundingBox(),x=Math.round(box.x+box.width*.52),y=Math.round(box.y+box.height*.66);
 const world=(x,y)=>p.evaluate(({x,y})=>{const c=document.getElementById('map-canvas'),r=c.getBoundingClientRect();
  return window.__SCX30_APP__.vslam.canvasToWorld((x-r.left)*c.width/r.width,(y-r.top)*c.height/r.height,c.width,c.height);
 },{x,y});
 for(const is3D of [true,false]){
  await reset(is3D);const old=await state(),ground=await world(x,y);
  await p.mouse.move(x,y);await p.mouse.down();await p.mouse.move(x+60,y+35,{steps:5});await p.mouse.up();
  const a=await state(),grab=await world(x+60,y+35);
  assert(Math.hypot(a.cx-old.cx,a.cy-old.cy)>.05,'left drag pans');assert.equal(a.orbitYaw,old.orbitYaw);assert.equal(a.orbitPitch,old.orbitPitch);
  assert(Math.hypot(grab.x-ground.x,grab.y-ground.y)<1e-5,JSON.stringify({is3D,grab,ground,a,old}));assert.equal(a.taps,0);
  await p.mouse.move(x,y);const anchor=await world(x,y);await p.mouse.wheel(0,-100);await p.waitForTimeout(100);
  const z=await state(),after=await world(x,y);assert(z.spanM<a.spanM,'wheel zoom');
  assert(Math.hypot(anchor.x-after.x,anchor.y-after.y)<1e-5,JSON.stringify({is3D,anchor,after,z,a}));
 }
 await reset();const old=await state();await p.mouse.move(x,y);await p.mouse.down({button:'right'});
 await p.mouse.move(x+50,y+20,{steps:4});await p.mouse.up({button:'right'});
 let a=await state();assert(Math.abs(a.orbitYaw-old.orbitYaw)>.1&&Math.abs(a.orbitPitch-old.orbitPitch)>.05);
 assert.equal(a.cx,old.cx);assert.equal(a.cy,old.cy);assert.equal(a.taps,0);
 await p.keyboard.down('Shift');await p.mouse.down();await p.mouse.move(x+75,y+35);await p.mouse.up();await p.keyboard.up('Shift');
 assert.equal((await state()).taps,0,'shift orbit cannot drive');
 await p.mouse.click(x,y,{button:'right'});await p.mouse.click(x,y,{button:'middle'});
 assert.equal((await state()).taps,0,'secondary clicks cannot drive');
 await p.mouse.click(x,y);assert.equal((await state()).taps,1,'ordinary click still selects goal');
 const cdp=await p.context().newCDPSession(p);
 const touch=(type,points)=>cdp.send('Input.dispatchTouchEvent',{type,touchPoints:points.map(([id,x,y])=>({id,x,y}))});
 await reset();await touch('touchStart',[[1,x,y]]);await touch('touchMove',[[1,x+55,y+25]]);await touch('touchEnd',[]);
 a=await state();assert(Math.hypot(a.cx,a.cy)>.05,'one finger pans');assert.equal(a.orbitYaw,-.4);assert.equal(a.taps,0);
 for(const [dx,dy] of [[40,0],[30,35]]){
  await reset();await touch('touchStart',[[1,x-40,y],[2,x+40,y]]);
  await touch('touchMove',[[1,x-40+dx,y+dy],[2,x+40+dx,y+dy]]);
  await touch('touchEnd',[]);a=await state();
  assert(Math.hypot(a.cx,a.cy)>.05,'two-finger horizontal/diagonal slide pans');
  assert.equal(a.orbitYaw,-.4);assert.equal(a.orbitPitch,.7);assert.equal(a.spanM,3);assert.equal(a.taps,0);
 }
 await reset();await touch('touchStart',[[1,x-40,y],[2,x+40,y]]);
 await touch('touchMove',[[1,x-65,y+35],[2,x+65,y+35]]);await touch('touchEnd',[]);
 a=await state();assert(a.spanM<2.5,'moving pinch zooms');assert.equal(a.orbitPitch,.7,'moving pinch must not tilt');
 assert(Math.hypot(a.cx,a.cy)>.05,'moving pinch pans');
 await reset();await touch('touchStart',[[1,x-40,y],[2,x+40,y]]);
 await touch('touchMove',[[1,x-40,y+35],[2,x+40,y+35]]);
 await p.waitForFunction(()=>window.__SCX30_APP__.vslam.mapView.orbitPitch>.8);
 a=await state();assert(a.orbitPitch>.8,'parallel two-finger drag tilts');assert(Math.hypot(a.cx,a.cy)<1e-6,'two-finger orbit does not pan');
 await touch('touchMove',[[1,x-10,y+35],[2,x+70,y+35]]);
 await p.waitForFunction(()=>Math.hypot(window.__SCX30_APP__.vslam.mapView.cx,window.__SCX30_APP__.vslam.mapView.cy)>.03);
 a=await state();assert.equal(a.orbitYaw,-.4,'horizontal slide after tilt pans without yaw orbit');
 await touch('touchMove',[[1,x-65,y+20],[2,x+65,y+50]]);
 await p.waitForFunction(()=>window.__SCX30_APP__.vslam.mapView.spanM<2.5);
 a=await state();assert(a.spanM<2.5,'pinch zoom');assert(Math.abs(a.orbitYaw+.4)>.1,'twist rotates');
 await touch('touchEnd',[[1,x-65,y+20]]);const before=await state();
 await touch('touchMove',[[2,x+90,y+50]]);await touch('touchEnd',[]);
 a=await state();assert(Math.hypot(a.cx-before.cx,a.cy-before.cy)>.01,JSON.stringify({a,before,log:await p.evaluate(()=>window.pointerLog.slice(-15))}));assert.equal(a.taps,0,'pinch release never drives');
 await touch('touchStart',[[3,x,y]]);await touch('touchCancel',[]);assert.equal((await state()).taps,0,'cancel never drives');
 await touch('touchStart',[[4,x,y]]);await touch('touchEnd',[]);assert.equal((await state()).taps,1,'tap still drives');
 assert.deepEqual(errors,[]);console.log('PASS mouse/touch pan, orbit, anchored perspective zoom, gesture transitions, cancellation and drive click/tap isolation');
}finally{await b.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
