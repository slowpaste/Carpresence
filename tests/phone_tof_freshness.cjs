// Real relay and phone brain; fake ranges and motor receiver, never a vehicle.
const {chromium}=require('playwright'),{once}=require('node:events'),assert=require('node:assert/strict');
const {pathToFileURL}=require('node:url'),path=require('node:path');
const {startServer}=require('./isolated_server.cjs');
const delay=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{
  const server=await startServer();let browser,phone,operator;const timers=[];
  try{
    const {decodeControlPacket}=await import(pathToFileURL(path.resolve(__dirname,'../public/js/protocol.js')));
    const controls=[],states=[],errors=[];
    operator=new WebSocket(server.url.replace('http','ws')+'/ws?role=operator');await once(operator,'open');
    operator.addEventListener('message',e=>{if(typeof e.data==='string'){const m=JSON.parse(e.data);if(m.type==='brain_state')states.push(m.data);}});
    phone=new WebSocket(server.url.replace('http','ws')+'/ws?role=phone');await once(phone,'open');
    phone.addEventListener('message',e=>{if(typeof e.data==='string'){const m=JSON.parse(e.data);if(m.type==='control')controls.push(decodeControlPacket(Uint8Array.from(m.packet)));}});
    browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});const context=await browser.newContext();
    if(process.argv.includes('--legacy'))await context.route('**/js/brain.js',async route=>{
      const response=await route.fetch(),body=await response.text();
      const needle='!depthFrames.accept(data, motionHist.latest)';assert(body.includes(needle));
      // Preserve the former immediate-previous-ID check, bypass only the new gate.
      await route.fulfill({response,body:body.replace(needle,"(()=>{const key=String(data?.xiaoMs)+':'+String(data?.seq);if(st.testLastDepthKey===key)return true;st.testLastDepthKey=key;return false;})()")});
    });
    const brain=await context.newPage();brain.on('pageerror',e=>errors.push(e.message));
    await brain.goto(server.url+'/brain.html');await brain.waitForFunction(()=>window.__BRAIN__?.st.ws?.readyState===1);
    let mode='healthy',seq=0,last=null,previous=null,held=null,replayIndex=0;
    const started=performance.now(),time=()=>1000+(performance.now()-started)/1000,send=m=>phone.send(JSON.stringify(m));
    timers.push(setInterval(()=>send({type:'imu',data:{t:time(),gyro:{x:0,y:0,z:0},accel:{x:0,y:0,z:9.81}}}),16));
    timers.push(setInterval(()=>send({type:'lidar',t:time(),dur:.1,a:Array.from({length:450},(_,i)=>i*80),d:Array(450).fill(1000),i:Array(450).fill(220)}),100));
    // 10 Hz synthetic depth intentionally puts multiple replays inside the age gate.
    timers.push(setInterval(()=>{
      if(mode==='none')return;
      if(mode.endsWith('Replay')){
        const data={...held[(replayIndex++)%2]};
        if(mode==='clockReplay')data.t=time();
        send({type:'tof8x8',data});return;
      }
      if(performance.now()-(last?.sentAt??-1e9)<100)return;
      const data={t:time(),seq:++seq%256,xiaoMs:Math.round((time()-1000)*1000),fovDeg:60,
        distancesMm:Array(64).fill(500),status:Array(64).fill(mode==='invalid'?255:5)};
      if(mode==='legacy')delete data.t;
      previous=last;last={data,sentAt:performance.now()};send({type:'tof8x8',data});
    },25));
    const command=(cmd,extra={})=>operator.send(JSON.stringify({type:'brain_cmd',cmd,...extra}));
    const counts=()=>brain.evaluate(()=>({depth:window.__BRAIN__.vslam.rangeStats.depth,lidar:window.__BRAIN__.vslam.rangeStats.lidar,
      rejected:window.__BRAIN__.st.rangeInput.rejected.depth,usable:window.__BRAIN__.st.tof8UsableMs}));
    const drive=async()=>{command('goto',{x:.25,y:0});await brain.waitForFunction(()=>window.__BRAIN__.vslam.lastCmdThrottle>.02,null,{timeout:3500});};
    const stop=async()=>{
      await brain.waitForFunction(()=>window.__BRAIN__.vslam.navigationResult==='depth-unavailable'&&!window.__BRAIN__.vslam.autonomyActive,null,{timeout:2500});
      await delay(100);assert.equal(controls.at(-1)?.throttle,0);
    };
    const freeze=async()=>{
      mode='none';held=[previous.data,last.data];
      await brain.waitForFunction(id=>window.__BRAIN__.st.tof8Data?.xiaoMs===id&&!window.__BRAIN__.st.tof8Fresh,last.data.xiaoMs);
    };
    await brain.waitForFunction(()=>window.__BRAIN__.vslam.rangeStats.depth>=4);
    const cockpit=await context.newPage();cockpit.on('pageerror',e=>errors.push(e.message));
    await cockpit.goto(server.url+'/');await cockpit.locator('#btn-mode-live').click();
    await cockpit.waitForFunction(()=>window.__SCX30_APP__.vslam.projectedTofZones.length>0);
    await drive();await freeze();const before=await counts();mode='clockReplay';
    await delay(200);const replay=await counts();assert.equal(replay.depth,before.depth,'alternating raw IDs with recomputed clocks cannot add depth evidence');
    assert(replay.rejected>before.rejected);assert(replay.lidar>before.lidar,'lidar remains healthy');await stop();
    assert(await cockpit.evaluate(()=>performance.now()-window.__SCX30_APP__.state.liveTof8Ms>600),'raw cockpit overlay cannot stay fresh on replay');
    const paintedDepth=()=>states.flatMap(s=>s.paintScans||[]).reduce((n,s)=>n+s.points.filter((_,i)=>i%5===4&&s.points[i]===2).length,0);
    const painted=paintedDepth();await delay(250);assert.equal(paintedDepth(),painted,'replay cannot publish more source-depth paint points');
    mode='healthy';const old=(await counts()).depth;
    await brain.waitForFunction(n=>window.__BRAIN__.vslam.rangeStats.depth>n,old);
    assert.equal(await brain.evaluate(()=>window.__BRAIN__.vslam.autonomyActive),false);await drive();
    mode='invalid';await brain.waitForFunction(()=>window.__BRAIN__.st.tof8Zones.length===0);
    await stop();assert.equal(await brain.evaluate(()=>window.__BRAIN__.vslam.tof8Stats.valid),0,'new invalid frames still clear valid-zone state');
    mode='none';await delay(50);const queuedBefore=await counts();
    await brain.evaluate(()=>{
      const {st}=window.__BRAIN__;
      st.tof8Data={...st.tof8Data,t:st.lastImu.t-.4,status:Array(64).fill(5)};
      st.tof8Fresh=true;st.tof8Ms=performance.now();st.rangeInput.received.depth++;
    });
    await delay(100);const queuedAfter=await counts();
    assert.equal(queuedAfter.depth,queuedBefore.depth);assert.equal(queuedAfter.rejected,queuedBefore.rejected+1);
    assert.equal(queuedAfter.usable,queuedBefore.usable);
    const epoch=await brain.evaluate(()=>window.__BRAIN__.st.mapFrame);
    mode='clockReplay';command('reset');await brain.waitForFunction(e=>window.__BRAIN__.st.mapFrame!==e,epoch);
    await delay(200);assert.equal((await counts()).depth,0,'map reset cannot admit old hardware frames');
    mode='none';await brain.reload();await brain.waitForFunction(()=>window.__BRAIN__?.st.ws?.readyState===1);
    await cockpit.reload();await cockpit.locator('#btn-mode-live').click();
    mode='legacy';await brain.waitForFunction(()=>window.__BRAIN__.vslam.rangeStats.depth>=4);
    await cockpit.waitForFunction(()=>window.__SCX30_APP__.vslam.projectedTofZones.length>0);
    await drive();await freeze();const legacyBefore=await counts();mode='legacyReplay';
    await delay(200);const legacyAfter=await counts();assert.equal(legacyAfter.depth,legacyBefore.depth,'legacy raw-ID replay is bounded too');
    await stop();assert.deepEqual(errors,[]);
    console.log('PASS depth replay with recomputed clocks, lidar-independent stop, invalid-zone clearing, queued age, paint freeze, reset identity and legacy raw-ID controls',JSON.stringify({replay,queuedAfter,legacyAfter,controls:controls.length}));
  }finally{for(const t of timers)clearInterval(t);phone?.close();operator?.close();await browser?.close();await server.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
