// Real live cockpit + phone brain on an ephemeral relay; no vehicle is connected.
const {chromium}=require('playwright'),{once}=require('node:events'),assert=require('node:assert/strict');
const {startServer}=require('./isolated_server.cjs');
const fs=require('node:fs');
const delay=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{
 const server=await startServer();let browser,phone,operator,imuTimer,lidarTimer;
 try{
  const states=[],controls=[],errors=[];
  operator=new WebSocket(server.url.replace('http','ws')+'/ws?role=operator');await once(operator,'open');
  operator.addEventListener('message',e=>{if(typeof e.data==='string'){const m=JSON.parse(e.data);if(m.type==='brain_state')states.push(m.data);}});
  phone=new WebSocket(server.url.replace('http','ws')+'/ws?role=phone');await once(phone,'open');
  phone.addEventListener('message',e=>{if(typeof e.data==='string'){const m=JSON.parse(e.data);if(m.type==='control')controls.push(m.packet);}});
  const send=m=>phone.send(JSON.stringify(m)),cmd=m=>operator.send(JSON.stringify({type:'brain_cmd',...m}));
  browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const phoneContext=await browser.newContext(),cockpitContext=await browser.newContext();
  if(process.argv.includes('--legacy')){
   await phoneContext.route('**/js/brain.js',r=>r.fulfill({contentType:'application/javascript',body:fs.readFileSync(require.resolve('../public/js/brain.js'),'utf8').replaceAll('      stopForCalibration();','      // Legacy calibration control.')}));
   await cockpitContext.route('**/js/vslam.js',r=>r.fulfill({contentType:'application/javascript',body:fs.readFileSync(require.resolve('../public/js/vslam.js'),'utf8').replace('tofZones || this._clockS - this._tofOverlayAt','this._clockS - this._tofOverlayAt')}));
  }
  await phoneContext.addInitScript(()=>{
   window.__calibrationSnapshots=[];const send=WebSocket.prototype.send;let lastControl=null;
   WebSocket.prototype.send=function(data){
    try{const m=JSON.parse(data);if(m.type==='control')lastControl=m.packet;
     if(m.type==='brain_event'&&m.event==='mapCleared'&&window.__BRAIN__){
      const {st,vslam}=window.__BRAIN__;window.__calibrationSnapshots.push({frame:st.mapFrame,drive:st.drive,driving:st.driving,autonomy:vslam.autonomyActive,lastControl});
     }
    }catch{}return send.call(this,data);
   };
  });
  const brain=await phoneContext.newPage(),cockpit=await cockpitContext.newPage();
  for(const p of [brain,cockpit])p.on('pageerror',e=>errors.push(e.message));
  await brain.goto(server.url+'/brain.html');await brain.waitForFunction(()=>window.__BRAIN__?.st.ws?.readyState===1);
  imuTimer=setInterval(()=>send({type:'imu',data:{t:1000+performance.now()/1000,gyro:{x:0,y:0,z:0},accel:{x:0,y:0,z:9.81}}}),16);
  lidarTimer=setInterval(()=>send({type:'lidar',t:1000+performance.now()/1000,dur:.1,
    a:Array.from({length:450},(_,i)=>i*80),d:Array(450).fill(1000),i:Array(450).fill(220)}),100);
  await cockpit.goto(server.url+'/');await cockpit.locator('#btn-mode-live').click();
  await cockpit.waitForFunction(()=>window.__SCX30_APP__?.state.phoneTofCalKey);
  await cockpit.locator('#options-menu > summary').click();
  await cockpit.locator('.section:has(#slider-tof-yaw) > summary').click();
  assert(await cockpit.locator('#slider-tof-yaw').isVisible(),'alignment must be available live');
  assert(await cockpit.locator('#chk-tof-overlay').evaluate(el=>!el.closest('.sim-only')));
  const depth=valid=>({type:'tof8x8',data:{seq:valid?1:2,xiaoMs:1000,t:1000+performance.now()/1000,fovDeg:60,
    distancesMm:Array(64).fill(1000),status:Array.from({length:64},(_,i)=>valid&&i===36?5:255)}});
  send(depth(true));await cockpit.waitForFunction(()=>window.__SCX30_APP__.vslam.projectedTofZones.length===1);
  const projected=await cockpit.evaluate(()=>window.__SCX30_APP__.vslam.projectedTofZones[0]);
  assert(Number.isFinite(projected.uNorm)&&Number.isFinite(projected.vNorm));
  send(depth(false));await delay(150);
  const invalidClears=await cockpit.evaluate(()=>window.__SCX30_APP__.vslam.projectedTofZones.length===0);
  operator.send(JSON.stringify({type:'drive',v:.12,k:0,steering:0,crawl:true,t:Date.now()}));
  await brain.waitForFunction(()=>window.__BRAIN__.st.drive&&window.__BRAIN__.st.driving);
  const old=await brain.evaluate(()=>window.__BRAIN__.st.mapFrame),before=controls.length;
  await cockpit.locator('#slider-tof-yaw').focus();await cockpit.locator('#slider-tof-yaw').press('ArrowRight');
  await brain.waitForFunction(old=>window.__BRAIN__.st.mapFrame!==old,old);
  const snapshot=await brain.evaluate(()=>window.__calibrationSnapshots.at(-1));
  const stopped=!snapshot.drive&&!snapshot.driving&&!snapshot.autonomy;
  const yaw=await brain.evaluate(()=>window.__BRAIN__.vslam.tofCalibration.yawDeg);
  await cockpit.waitForFunction(yaw=>window.__SCX30_APP__.vslam.tofCalibration.yawDeg===yaw,yaw);
  console.log(JSON.stringify({invalidClears,stopped,yaw,controlsAfter:controls.length-before}));
  assert(invalidClears,'an explicit all-invalid depth frame must clear old live zones');
  assert(stopped,'applying ToF calibration must stop and discard cached manual intent');
  assert(snapshot.lastControl?.slice(2,6).every(v=>v===0),'phone sends neutral before publishing reset');
  const saved=await brain.evaluate(()=>JSON.parse(localStorage.getItem('carpresence.tof8Cal.phone.v1')));
  assert.equal(saved.yawDeg,yaw);assert.equal(saved.autoFov,false);
  await brain.reload();await brain.waitForFunction(()=>window.__BRAIN__?.st.ws?.readyState===1);
  await brain.waitForFunction(()=>window.__BRAIN__.st.lidarUsableMs!==null);
  assert.equal(await brain.evaluate(()=>window.__BRAIN__.vslam.tofCalibration.yawDeg),yaw);
  // Follow must not resume into a freshly reset map after either kind of calibration.
  for(const kind of ['tofCalibration','cameraCalibration']){
   cmd({cmd:'follow'});await cockpit.waitForFunction(()=>window.__SCX30_APP__.state.brainFollow?.active);
   const epoch=await brain.evaluate(()=>window.__BRAIN__.st.mapFrame);
   const current=kind==='tofCalibration'?saved:states.at(-1).cameraCalibration;
   if(kind==='tofCalibration'){
    cmd({cmd:kind,cal:{...current,offsetMm:999}});await delay(120);
    assert.equal(await brain.evaluate(()=>window.__BRAIN__.st.mapFrame),epoch,'invalid calibration cannot reset mapping');
    assert(await cockpit.evaluate(()=>window.__SCX30_APP__.state.brainFollow?.active),'invalid calibration cannot change follow');
   }
   cmd({cmd:kind,cal:current});await brain.waitForFunction(epoch=>window.__BRAIN__.st.mapFrame!==epoch,epoch);
   await cockpit.waitForFunction(()=>!window.__SCX30_APP__.state.brainFollow?.active);
  }
  const absent=await cockpit.evaluate(async()=>{
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');const s=new MonocularIMUVSLAM();s._clockS=0;
   const z=[{row:4,col:4,distM:1,hitType:'tof8'}];s.projectToFZones(z);s.projectToFZones(null);
   const held=s.projectedTofZones.length===1;s._clockS+=.31;s.projectToFZones(null);
   return {held,expired:s.projectedTofZones.length===0};
  });
  assert(absent.held&&absent.expired,'missing inter-frame ticks retain the existing bounded hold');
  assert.deepEqual(errors,[]);console.log('PASS live ToF alignment, invalid-zone clearing, neutral/reset, follow cancellation, sync and persistence');
 }finally{clearInterval(imuTimer);clearInterval(lidarTimer);operator?.close();phone?.close();await browser?.close();await server.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
