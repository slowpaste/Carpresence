// Fake ranges -> actual relay/phone brain -> fake motor receiver. No vehicle access.
const {chromium}=require('playwright'),{once}=require('node:events');
const assert=require('node:assert/strict'),path=require('node:path');
const {pathToFileURL}=require('node:url');
const {startServer}=require('./isolated_server.cjs');
const delay=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{
  const server=await startServer();let browser,phone,operator;const timers=[];
  try{
    const {decodeControlPacket}=await import(pathToFileURL(path.resolve(__dirname,'../public/js/protocol.js')));
    const controls=[],errors=[],states=[];
    operator=new WebSocket(server.url.replace('http','ws')+'/ws?role=operator');await once(operator,'open');
    operator.addEventListener('message',e=>{if(typeof e.data==='string'){const m=JSON.parse(e.data);if(m.type==='brain_state')states.push(m.data);}});
    phone=new WebSocket(server.url.replace('http','ws')+'/ws?role=phone');await once(phone,'open');
    phone.addEventListener('message',e=>{if(typeof e.data==='string'){const m=JSON.parse(e.data);if(m.type==='control')controls.push(decodeControlPacket(Uint8Array.from(m.packet)));}});
    browser=await chromium.launch({channel:'chrome',headless:true});
    const context=await browser.newContext();
    if(process.argv.includes('--legacy'))await context.route('**/js/brain.js',async route=>{
      const response=await route.fetch();let body=await response.text();
      body=body.replace('scan && lidarFrames.accept(msg, motionHist.latest)','scan');
      body=body.replace('st.lidarFresh && st.lidarScan.t !== null && !currentLidarStamp(st.lidarScan.t, motionHist.latest)','false');
      await route.fulfill({response,body});
    });
    const brain=await context.newPage();brain.on('pageerror',e=>errors.push(e.message));
    await brain.goto(server.url+'/brain.html');await brain.waitForFunction(()=>window.__BRAIN__?.st.ws?.readyState===1);
    const start=performance.now(),time=()=>1000+(performance.now()-start)/1000;
    const send=m=>phone.send(JSON.stringify(m));
    const command=(cmd,extra={})=>operator.send(JSON.stringify({type:'brain_cmd',cmd,...extra}));
    let mode='healthy',seq=0,last=null,previous=null,held=null;
    timers.push(setInterval(()=>send({type:'imu',data:{t:time(),gyro:{x:0,y:0,z:0},accel:{x:0,y:0,z:9.81}}}),16));
    timers.push(setInterval(()=>{
      if(mode==='none')return;
      if(mode==='duplicate'){send(held);return;}
      if(mode==='legacyReplay'){send(held[(seq++)%2]);return;}
      let t=time();
      if(mode==='stale')t-=.8;
      if(mode==='future')t+=5;
      if(mode==='outOfOrder')t=held.t-.01;
      const m={type:'lidar',seq:++seq,t,dur:.1,a:Array.from({length:450},(_,i)=>i*80),d:Array(450).fill(1000),i:Array(450).fill(220)};
      if(mode==='legacy'||mode==='missingStamp')delete m.t;
      previous=last;last=m;send(m);
    },100));
    const counts=()=>brain.evaluate(()=>({mapped:window.__BRAIN__.vslam.rangeStats.lidar,
      rejected:window.__BRAIN__.st.rangeInput.rejected.lidar,usable:window.__BRAIN__.st.lidarUsableMs}));
    const drive=async()=>{
      command('goto',{x:.6,y:0});
      await brain.waitForFunction(()=>window.__BRAIN__.vslam.lastCmdThrottle>.02,null,{timeout:3500});
    };
    const stop=async()=>{
      await brain.waitForFunction(()=>!window.__BRAIN__.vslam.autonomyActive&&window.__BRAIN__.vslam.navigationResult==='lidar-unavailable',null,{timeout:3000});
      await delay(100);assert(controls.at(-1)?.throttle===0,'neutral reaches fake motor receiver');
    };
    await brain.waitForFunction(()=>window.__BRAIN__.vslam.rangeStats.lidar>=3);
    await drive();held=last;mode='duplicate';
    await delay(150);const before=await counts();
    await delay(350);const repeated=await counts();
    assert.equal(repeated.mapped,before.mapped,'replaying one revolution must not repeatedly map/paint it');
    assert(repeated.rejected>before.rejected);await stop();
    const paintCount=states.at(-1).paintStreamStats.collected;
    await delay(250);assert.equal(states.at(-1).paintStreamStats.collected,paintCount,'replay cannot publish new painted observations');
    for(const rejectedMode of ['outOfOrder','stale','future','missingStamp']){
      mode=rejectedMode;const a=await counts();await delay(350);const b=await counts();
      assert.equal(b.mapped,a.mapped,rejectedMode+' input cannot be inserted');
      assert(b.rejected>a.rejected,rejectedMode+' is counted as rejected');
    }
    mode='healthy';const old=(await counts()).mapped;
    await brain.waitForFunction(old=>window.__BRAIN__.vslam.rangeStats.lidar>old,old);
    assert.equal(await brain.evaluate(()=>window.__BRAIN__.vslam.autonomyActive),false,'fresh data does not restart old goal');
    await drive();command('clearGoal');
    // Model a scan that was current at receipt but expired while queued for a tick.
    mode='none';await delay(120);
    const queuedBefore=await counts();
    await brain.evaluate(()=>{
      const {st}=window.__BRAIN__,scan=st.lidarScan.slice();
      Object.assign(scan,{t:st.lastImu.t-.8,count:st.lidarScan.count,maxGapRad:st.lidarScan.maxGapRad});
      st.lidarScan=scan;st.lidarFresh=true;st.rangeInput.received.lidar++;
    });
    await delay(120);const queuedAfter=await counts();
    assert.equal(queuedAfter.mapped,queuedBefore.mapped);assert.equal(queuedAfter.rejected,queuedBefore.rejected+1);
    assert.equal(queuedAfter.usable,queuedBefore.usable,'queued expiry cannot refresh health');
    // Resetting geometry retains the identity watermark.
    held=last;mode='duplicate';const epoch=await brain.evaluate(()=>window.__BRAIN__.st.mapFrame);
    command('reset');await brain.waitForFunction(e=>window.__BRAIN__.st.mapFrame!==e,epoch);
    await delay(250);assert.equal((await counts()).mapped,0,'map reset cannot replay the old measurement');
    mode='none';await brain.reload();await brain.waitForFunction(()=>window.__BRAIN__?.st.ws?.readyState===1);
    mode='legacy';await brain.waitForFunction(()=>window.__BRAIN__.vslam.rangeStats.lidar>=3);
    await drive();held=[previous,last];mode='legacyReplay';
    await delay(150);const legacyBefore=await counts();await delay(350);const legacyAfter=await counts();
    assert.equal(legacyAfter.mapped,legacyBefore.mapped,'alternating recent seq-only frames cannot bypass deduplication');
    await stop();assert.deepEqual(errors,[]);
    console.log('PASS live lidar replay/order/age/future/clock downgrade, queued expiry, paint publication freeze, reset watermark, fresh recovery and seq-only legacy controls',JSON.stringify({repeated,queuedAfter,legacyAfter,controls:controls.length}));
  }finally{
    for(const t of timers)clearInterval(t);
    phone?.close();operator?.close();await browser?.close();await server.close();
  }
})().catch(e=>{console.error(e);process.exitCode=1;});
