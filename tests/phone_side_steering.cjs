// Actual phone mapper -> relay -> decoded fake motor receiver. No physical vehicle.
const {chromium}=require('playwright'),{once}=require('node:events'),assert=require('node:assert/strict');
const {startServer}=require('./isolated_server.cjs');
const delay=ms=>new Promise(r=>setTimeout(r,ms));
(async()=>{
 const {decodeControlPacket}=await import('../public/js/protocol.js');
 const {curvatureForSteering}=await import('../public/js/navigation.js');
 const server=await startServer();let browser,phone,operator;const timers=[];
 try{
  phone=new WebSocket(server.url.replace('http','ws')+'/ws?role=phone');await once(phone,'open');
  operator=new WebSocket(server.url.replace('http','ws')+'/ws?role=operator');await once(operator,'open');
  const controls=[],errors=[];
  phone.addEventListener('message',e=>{if(typeof e.data!=='string')return;try{const m=JSON.parse(e.data);if(m.type==='control')controls.push(decodeControlPacket(Uint8Array.from(m.packet)));}catch{}});
  browser=await chromium.launch({channel:'chrome',headless:true});const p=await browser.newPage();p.on('pageerror',e=>errors.push(e.message));
  await p.goto(server.url+'/brain.html');await p.waitForFunction(()=>window.__BRAIN__?.st.ws?.readyState===1);
  let left=6,right=255,steering=0,speed=.08,telemetry=true;const t0=performance.now();
  timers.push(setInterval(()=>phone.send(JSON.stringify({type:'imu',data:{t:1000+(performance.now()-t0)/1000,gyro:{x:0,y:0,z:0},accel:{x:0,y:0,z:9.81}}})),16));
  timers.push(setInterval(()=>{if(telemetry)phone.send(JSON.stringify({type:'ble_telemetry',data:{escPwmUs:1500,servoPwmUs:1500,leftCm:left,rightCm:right,rearCm:255,frontCm:255}}));},50));
  timers.push(setInterval(()=>operator.send(JSON.stringify({type:'drive',v:speed,k:curvatureForSteering(steering),steering,crawl:true})),33));
  const sample=async()=>{await delay(600);return controls.slice(-4).map(p=>p.steeringRaw);};
  const awayLeft=await sample();assert(awayLeft.every(v=>v>80&&v<=180),JSON.stringify(awayLeft));
  steering=-.3;const counter=await sample();assert(counter.every(v=>v<0),'driver overcomes the wall push');
  steering=-1;const full=await sample();assert(full.every(v=>v===-1000),'full lock reaches motor receiver');
  steering=0;left=255;right=6;const awayRight=await sample();assert(awayRight.every(v=>v< -80&&v>=-180),JSON.stringify(awayRight));
  telemetry=false;const expired=await sample();assert(expired.every(v=>v===0),'stale telemetry cannot keep steering');
  telemetry=true;right=255;left=6;speed=0;const stopped=await sample();assert(stopped.every(v=>v===0),'no steering correction when stopped');
  assert.deepEqual(errors,[]);console.log('PASS real phone wire output: left/right push, counter-steer, full lock, expiry and stopped behavior',JSON.stringify({awayLeft,counter,full,awayRight,expired}));
 }finally{for(const t of timers)clearInterval(t);phone?.close();operator?.close();await browser?.close();await server.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
