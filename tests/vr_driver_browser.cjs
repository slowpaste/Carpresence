const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{const b=await chromium.launch({channel:'chrome',headless:true});try{
 const p=await b.newPage();await p.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
 const r=await p.evaluate(async()=>{
  const {VrDriver}=await import('/js/vr-drive.js'),{MonocularIMUVSLAM}=await import('/js/vslam.js');
  const {decodeControlPacket}=await import('/js/protocol.js');
  const run=(tof,steer)=>{
   const messages=[],s=new MonocularIMUVSLAM(),link={vslam:s,brain:{sim:true},ws:{readyState:1,send:t=>messages.push(JSON.parse(t))}};
   const d=new VrDriver(link);d.aids.settings.assist=true;const now=performance.now();
   d.onMessage({type:'brain_state',data:{sim:true,pose:s.pose,tof}});
   for(let i=0;i<14;i++)d.tick(now+i*20,steer,.35,'test');
   const packet=()=>decodeControlPacket(Uint8Array.from(messages.filter(m=>m.type==='control').at(-1).packet)).steeringRaw;
   const active=packet();d.tick(now+800,0,.35);const stale=packet();
   d.estop=true;const blockedGoal=!d.goTo(1,2),blockedFollow=!d.follow();d.tick(now+830,1,1);
   const stop=decodeControlPacket(Uint8Array.from(messages.filter(m=>m.type==='control').at(-1).packet));
   return{active,stale,blockedGoal,blockedFollow,stop};
  };
  const messages=[],s=new MonocularIMUVSLAM(),link={vslam:s,brain:{follow:{active:true}},ws:{readyState:1,send:t=>messages.push(JSON.parse(t))}};
  const d=new VrDriver(link);d.tick(performance.now(),.5,0);d.tick(performance.now()+40,.5,0);
  const cancels=messages.filter(m=>m.type==='brain_cmd'&&m.cmd==='clearGoal').length;
  const invalidGoal=!d.goTo(NaN,2);
  d.onMessage({type:'brain_state',data:{caps:['drive'],autonomyActive:false}});link.brain={autonomyActive:false};
  d.tick(performance.now()+80,0,.3);const intent=messages.find(m=>m.type==='drive');
  link.brain={navigationResult:'depth-unavailable'};d.tick(performance.now()+600,0,0);
  return{left:run({left:.035},0),right:run({right:.035},0),counter:run({left:.035},-.3),
   full:run({left:.035},-1),cancels,invalidGoal,intent,label:d.label};
 });
 assert(r.left.active>100&&r.right.active< -100);assert.equal(r.left.stale,0);assert.equal(r.right.stale,0);
 assert(r.counter.active<0);assert.equal(r.full.active,-1000);
 assert(r.left.blockedGoal&&r.left.blockedFollow&&r.left.stop.estop);assert.equal(r.left.stop.throttleRaw,0);
 assert.equal(r.cancels,1);assert(r.invalidGoal);assert.equal(r.intent.steering,0);assert(r.intent.v>0);
 assert.equal(r.label,'Front depth unavailable — stopped');
 console.log('PASS VR side steering, override, stale sensor expiry, phone assist requests, Follow cancellation and E-STOP',JSON.stringify(r));
}finally{await b.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
