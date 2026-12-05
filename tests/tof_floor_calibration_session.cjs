// Real phone brain + cockpit on an isolated relay. Synthetic ranges/telemetry only.
const {chromium}=require('playwright'),{once}=require('node:events'),assert=require('node:assert/strict');
const {startServer}=require('./isolated_server.cjs');
const delay=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{
  const server=await startServer();let browser,phone;const timers=[];
  try{
    phone=new WebSocket(server.url.replace('http','ws')+'/ws?role=phone');await once(phone,'open');
    browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
    const context=await browser.newContext();
    if(process.argv.includes('--legacy'))await context.route('**/js/app.js',async route=>{
      const response=await route.fetch(),body=await response.text();
      assert(body.includes('if (moving) return'));
      await route.fulfill({response,body:body.replace('if (moving) return','if (false && moving) return')});
    });
    const brain=await context.newPage(),cockpit=await context.newPage(),errors=[];
    for(const p of [brain,cockpit])p.on('pageerror',e=>errors.push(e.message));
    await brain.goto(server.url+'/brain.html');await brain.waitForFunction(()=>window.__BRAIN__?.st.ws?.readyState===1);
    const floor=await brain.evaluate(async()=>{
      const {tof8ToVehicle}=await import('/js/tof8-floor-cal.js'),{LAYOUT}=await import('/js/vehicle-spec.js');
      const distancesMm=Array(64).fill(2400),status=Array(64).fill(255),fov=Math.PI/3;
      for(let row=0;row<8;row++)for(let col=0;col<8;col++){
        const x=Math.tan(((col+.5)/8-.5)*fov),y=Math.tan(((row+.5)/8-.5)*fov),n=Math.hypot(x,y,1);
        const v=tof8ToVehicle([x/n,y/n,1/n],0,3.5*Math.PI/180);
        const d=(LAYOUT.tof8x8Z+.009)/-v.up;
        if(v.up<0&&d>=.06&&d<2.4){distancesMm[row*8+col]=Math.round(d*1000);status[row*8+col]=5;}
      }
      return {distancesMm,status};
    });
    let esc=1500,roll=0,seq=0,duplicate=false,lag=0,lastDepth;
    const start=performance.now(),time=()=>1000+(performance.now()-start)/1000;
    const send=m=>phone.send(JSON.stringify(m));
    timers.push(setInterval(()=>send({type:'imu',data:{t:time(),gyro:{x:0,y:0,z:0},accel:{x:0,y:9.81*Math.sin(roll),z:9.81*Math.cos(roll)}}}),16));
    timers.push(setInterval(()=>send({type:'ble_telemetry',data:{escPwmUs:esc,servoPwmUs:1500,leftCm:255,rightCm:255,rearCm:255,frontCm:255}}),50));
    timers.push(setInterval(()=>send({type:'lidar',t:time(),dur:.1,a:Array.from({length:450},(_,i)=>i*80),d:Array(450).fill(1000),i:Array(450).fill(220)}),100));
    timers.push(setInterval(()=>{
      if(!duplicate)lastDepth={type:'tof8x8',data:{...floor,fovDeg:60,t:time()-lag,seq:++seq%256,xiaoMs:Math.round((time()-lag-1000)*1000)}};
      if(lastDepth)send(lastDepth);
    },200));
    await cockpit.goto(server.url+'/');await cockpit.locator('#btn-mode-live').click();
    await cockpit.waitForFunction(()=>window.__SCX30_APP__.state.liveTof8RxMs&&window.__SCX30_APP__.aids.brain?.sensorTimeMs);
    await cockpit.locator('#options-menu > summary').click();
    await cockpit.locator('.section:has(#btn-tof-floor-cal) > summary > span').first().click();
    const button=cockpit.locator('#btn-tof-floor-cal');
    const saved=()=>brain.evaluate(()=>({frame:window.__BRAIN__.st.mapFrame,cal:{...window.__BRAIN__.vslam.tofCalibration}}));
    let initial=await saved();
    const unchanged=async()=>assert.deepEqual(await saved(),initial,'rejected collection must preserve calibration and map');
    const waitIdle=()=>cockpit.waitForFunction(()=>{
      const a=window.__SCX30_APP__,b=a.aids.brain;
      return a.state.liveTelemetry?.escPwmUs===1500&&Math.abs(b.pose.v)<.015&&Math.hypot(b.attitude.pitch,b.attitude.roll)<.002;
    },null,{timeout:10000});
    const startCollection=async()=>{
      await waitIdle();await button.click();
      await cockpit.waitForFunction(()=>window.__SCX30_APP__.state.tofFloorCal?.cal.frames>=2,null,{timeout:3500});
    };
    esc=1600;
    await cockpit.waitForFunction(()=>window.__SCX30_APP__.state.liveTelemetry?.escPwmUs===1600);
    await button.click();await delay(100);
    assert.equal(await cockpit.evaluate(()=>window.__SCX30_APP__.state.tofFloorCal===null),true,'non-neutral motor output must refuse collection even over a constant flat floor');
    assert((await cockpit.locator('#tof-cal-status').innerText()).includes('stop driving'));await unchanged();
    esc=1500;await startCollection();
    esc=1600;
    await cockpit.waitForFunction(()=>!window.__SCX30_APP__.state.tofFloorCal);
    assert((await cockpit.locator('#tof-cal-status').innerText()).includes('stop driving'));await unchanged();
    esc=1500;await startCollection();roll=.03;
    await cockpit.waitForFunction(()=>!window.__SCX30_APP__.state.tofFloorCal);
    assert((await cockpit.locator('#tof-cal-status').innerText()).includes('attitude changed'));await unchanged();
    roll=0;await startCollection();
    // A brain-state pause under 2 s only skips frames (relay hiccups); a longer one aborts
    await brain.evaluate(()=>{window.__BRAIN__.st.lastStateMs=performance.now()+3500;});
    await cockpit.waitForFunction(()=>!window.__SCX30_APP__.state.tofFloorCal);
    assert((await cockpit.locator('#tof-cal-status').innerText()).includes('current vehicle motion'));await unchanged();
    await brain.evaluate(()=>{window.__BRAIN__.st.lastStateMs=0;});await delay(200);
    await startCollection();
    await cockpit.evaluate(()=>window.__SCX30_APP__.state.ws.send(JSON.stringify({type:'brain_cmd',cmd:'reset'})));
    await cockpit.waitForFunction(()=>!window.__SCX30_APP__.state.tofFloorCal);
    assert((await cockpit.locator('#tof-cal-status').innerText()).includes('mapping frame or alignment changed'));
    assert.deepEqual((await saved()).cal,initial.cal);initial=await saved();
    await waitIdle();duplicate=true;await button.click();await delay(1000);
    assert((await cockpit.evaluate(()=>window.__SCX30_APP__.state.tofFloorCal?.cal.frames))<2,'repeated depth cannot become fifteen samples');
    await cockpit.waitForFunction(()=>!window.__SCX30_APP__.state.tofFloorCal,null,{timeout:9000});
    assert((await cockpit.locator('#tof-cal-status').innerText()).includes('frames stopped'));await unchanged();
    // Frames arriving 0.9 s late (relay, a backed-up link): too old for the overlay, still counted
    duplicate=false;lag=.9;await delay(250);await startCollection();
    await brain.evaluate(()=>{window.__BRAIN__.st.lastStateMs=performance.now()+1000;}); // 1 s pause: rides it out
    await cockpit.waitForFunction(()=>document.getElementById('tof-cal-status').textContent.startsWith('Calibrated from'),null,{timeout:6000});
    await brain.waitForFunction(old=>window.__BRAIN__.st.mapFrame!==old,initial.frame);
    const applied=await saved();assert(Math.abs(applied.cal.pitchDeg-3.5)<.3,JSON.stringify(applied));
    assert(Math.abs(applied.cal.offsetMm-9)<=2,JSON.stringify(applied));
    assert.equal(applied.cal.yawDeg,initial.cal.yawDeg);
    await waitIdle();await button.click();
    await cockpit.waitForFunction(()=>!!window.__SCX30_APP__.state.tofFloorCal);
    await cockpit.locator('#btn-mode-sim').click();
    assert.equal(await cockpit.evaluate(()=>window.__SCX30_APP__.state.tofFloorCal),null);
    assert((await cockpit.locator('#tof-cal-status').textContent()).includes('view mode changed'));   // the Options panel closed with the click outside it
    assert.deepEqual(await saved(),applied,'switching view cannot apply a mixed calibration to the phone');
    assert.deepEqual(errors,[]);
    console.log('PASS floor calibration refuses driving, aborts motion/attitude/stale-state/map/mode changes, rejects repeated frames, accepts late frames, rides out a short brain pause, and applies stationary pitch/height through real phone',JSON.stringify(applied.cal));
  }finally{
    for(const timer of timers)clearInterval(timer);
    phone?.close();await browser?.close();await server.close();
  }
})().catch(e=>{console.error(e);process.exitCode=1;});
