// Real relay and phone brain, fake sensors/motor receiver only. No physical vehicle.
const {chromium}=require('playwright');
const {once}=require('node:events');
const {pathToFileURL}=require('node:url');
const path=require('node:path');
const assert=require('node:assert/strict');
const {startServer}=require('./isolated_server.cjs');
const delay=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{
  const server=await startServer();
  let browser,phone,operator;
  const timers=[];
  try{
    const {decodeControlPacket}=await import(pathToFileURL(path.resolve(__dirname,'../public/js/protocol.js')));
    const controls=[],errors=[];
    operator=new WebSocket(server.url.replace('http','ws')+'/ws?role=operator');await once(operator,'open');
    phone=new WebSocket(server.url.replace('http','ws')+'/ws?role=phone');await once(phone,'open');
    phone.addEventListener('message',e=>{
      if(typeof e.data!=='string')return;
      const m=JSON.parse(e.data);
      if(m.type==='control')controls.push(decodeControlPacket(Uint8Array.from(m.packet)));
    });
    browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
    const context=await browser.newContext();
    if(process.argv.includes('--legacy'))await context.route('**/js/brain.js',async route=>{
      const response=await route.fetch(),source=await response.text();
      const needle='if (vslam.autonomyActive || follower.active) {';
      assert(source.includes(needle));
      await route.fulfill({response,body:source.replace(needle,'if (false && (vslam.autonomyActive || follower.active)) {')});
    });
    const brain=await context.newPage();brain.on('pageerror',e=>errors.push(e.message));
    await brain.goto(server.url+'/brain.html');await brain.waitForFunction(()=>window.__BRAIN__?.st.ws?.readyState===1);
    let lidar=false,depth=false,invalidDepth=false,partial=false,seq=0;
    const start=performance.now(),time=()=>1000+(performance.now()-start)/1000;
    const send=m=>phone.send(JSON.stringify(m));
    timers.push(setInterval(()=>send({type:'imu',data:{t:time(),gyro:{x:0,y:0,z:0},accel:{x:0,y:0,z:9.81}}}),16));
    timers.push(setInterval(()=>{
      if(!lidar)return;
      const n=partial?50:450;
      send({type:'lidar',t:time(),dur:.1,a:Array.from({length:n},(_,i)=>i*80),d:Array(n).fill(1000),i:Array(n).fill(220)});
    },100));
    timers.push(setInterval(()=>{
      if(!depth)return;
      send({type:'tof8x8',data:{seq:++seq%256,xiaoMs:Math.round((time()-1000)*1000),t:time(),fovDeg:60,
        distancesMm:Array(64).fill(2400),status:Array(64).fill(invalidDepth?0:5)}});
    },150));
    const command=(cmd,extra={})=>operator.send(JSON.stringify({type:'brain_cmd',cmd,...extra}));
    const goal=()=>command('goto',{x:.6,y:0});
    const stopped=async reason=>{
      await brain.waitForFunction(reason=>window.__BRAIN__.vslam.navigationResult===reason&&!window.__BRAIN__.vslam.autonomyActive,reason,{timeout:3500});
      const state=await brain.evaluate(()=>{
        const {st,vslam:s}=window.__BRAIN__;
        return {active:s.autonomyActive,explore:s.autoExplore,throttle:s.lastCmdThrottle,
          search:s._navSearch,path:s.plannedPath.length,state:s.maneuverState,drive:st.drive,driving:st.driving};
      });
      assert.deepEqual(state,{active:false,explore:false,throttle:0,search:null,path:0,state:'RANGE_UNAVAILABLE',drive:null,driving:false});
      await delay(80);assert(controls.length&&controls.at(-1).throttle===0,'neutral packet must reach fake motor receiver');
      const count=controls.length;await delay(120);
      assert(controls.slice(count).every(p=>p.throttle===0),'no residual intent may drive after stop');
    };
    if(!process.argv.includes('--legacy')){goal();await stopped('lidar-unavailable');}
    lidar=true;
    await brain.waitForFunction(()=>window.__BRAIN__.st.lidarUsableMs!==null);
    goal();await brain.waitForFunction(()=>window.__BRAIN__.vslam.lastCmdThrottle>.02,null,{timeout:3500});
    assert.equal(await brain.evaluate(()=>window.__BRAIN__.st.tof8UsableMs),null,'lidar-only startup remains supported');
    // Incomplete revolutions keep arriving but cannot sustain a localization source.
    partial=true;
    await stopped('lidar-unavailable');
    partial=false;
    await brain.waitForFunction(()=>performance.now()-window.__BRAIN__.st.lidarUsableMs<150);
    await delay(200);
    assert.equal(await brain.evaluate(()=>window.__BRAIN__.vslam.autonomyActive),false,'restored scan cannot resume old goal');
    goal();await brain.waitForFunction(()=>window.__BRAIN__.vslam.lastCmdThrottle>.02,null,{timeout:3500});
    depth=true;
    await brain.waitForFunction(()=>window.__BRAIN__.st.tof8UsableMs!==null);
    invalidDepth=true;
    // A recent packet is insufficient: ST-invalid zones must not refresh usable depth.
    await stopped('depth-unavailable');
    const invalid=await brain.evaluate(()=>({arrival:performance.now()-window.__BRAIN__.st.tof8Ms,
      usable:performance.now()-window.__BRAIN__.st.tof8UsableMs}));
    assert(invalid.arrival<400&&invalid.usable>600,JSON.stringify(invalid));
    command('reset');
    await brain.waitForFunction(()=>window.__BRAIN__.vslam.rangeStats.frames<3);
    goal();await stopped('depth-unavailable');
    invalidDepth=false;
    await brain.waitForFunction(()=>performance.now()-window.__BRAIN__.st.tof8UsableMs<150);
    await delay(200);assert.equal(await brain.evaluate(()=>window.__BRAIN__.vslam.autonomyActive),false);
    goal();await brain.waitForFunction(()=>window.__BRAIN__.vslam.lastCmdThrottle>.02,null,{timeout:3500});
    // Stop before pending search, reverse recovery or follow can issue motion.
    depth=false;lidar=false;
    await stopped('depth-unavailable');
    await delay(1050);
    for(const mode of ['search','reverse','explore','follow']){
      await brain.evaluate(mode=>{
        const {vslam:s,st}=window.__BRAIN__;
        st.drive=mode==='follow'?null:{v:.15,k:0};st.driveMs=performance.now();st.driving=mode!=='follow';
        s.navigationResult=null;
        s.goal=mode==='follow'?null:{x:.6,y:0};s.autonomyActive=mode!=='follow';s.autoExplore=mode==='explore';
        if(mode==='search')s._navSearch={};
        if(mode==='reverse'){s.maneuverState='COLLISION_REVERSE';s.maneuverTimer=1;}
        // Any call would be an error: the phone must guard before the tracker/search.
        s.computeAutonomyCommand=()=>{throw Error('range stop reached controller');};
      },mode);
      if(mode==='follow')command('follow');
      await stopped('lidar-unavailable');
    }
    const cockpit=await context.newPage();cockpit.on('pageerror',e=>errors.push(e.message));
    await cockpit.goto(server.url+'/');await cockpit.locator('#btn-mode-live').click();
    await cockpit.waitForFunction(()=>document.getElementById('val-autonomy').textContent.includes('Lidar unavailable'));
    assert((await cockpit.locator('#sub-autonomy').innerText()).includes('restore sensor readings'));
    assert.deepEqual(errors,[]);
    console.log('PASS missing/partial lidar, invalid/lost depth, reset persistence, neutral wire output, no auto resume, pending/reverse/explore/follow stops and cockpit message',JSON.stringify({controls:controls.length,invalid}));
  }finally{
    for(const t of timers)clearInterval(t);
    phone?.close();operator?.close();await browser?.close();await server.close();
  }
})().catch(e=>{console.error(e);process.exitCode=1;});
