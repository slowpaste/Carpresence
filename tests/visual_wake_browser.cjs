const assert=require('node:assert/strict');
const {chromium}=require('playwright');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try{
    const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const r=await page.evaluate(async()=>{
      const {MonocularIMUVSLAM}=await import('/js/vslam.js');
      const run=(motion,enabled=true)=>{
        const s=new MonocularIMUVSLAM();s.sensorConfig.nx1Camera=enabled;s.sensorConfig.nx1Compass=false;
        Object.assign(s.pose,{x:0,y:0,theta:0,v:.01,bOmega:0});s._clockS=1;
        s.lastVisualMotion=motion;
        const wakes=s._hasRecentVisualMotion();
        s._updateVIO([],{gyro:{z:.01},accel:{x:0}},{v:0,omega:0},1/30);
        return {wakes,v:s.pose.v,x:s.pose.x,theta:s.pose.theta,bias:s.pose.bOmega};
      };
      const good={accepted:true,velocity:.03,sigma:.005,atS:.9};
      const recovered=new MonocularIMUVSLAM();recovered._clockS=1;recovered.lastVisualMotion=good;
      recovered.levelFromImu({accel:{x:0,y:0,z:9.81}});
      const recoveryWake=recovered._hasRecentVisualMotion();
      const scan=Array.from({length:450},(_,i)=>{const a=i*Math.PI*2/450;
        return {relAngle:a,distM:1/Math.max(Math.abs(Math.cos(a)),Math.abs(Math.sin(a))),hit:true};});
      const matcher=new MonocularIMUVSLAM();matcher.reset({x:0,y:0,theta:0});
      matcher.sensorConfig.nx1Camera=true;matcher.sensorConfig.frontTof8x8=false;matcher.sensorConfig.tof400c3x=false;
      matcher.lastControlPrior={v:0,omega:0};matcher._clockS=1;
      matcher.lastD500Scan=scan;
      for(let i=0;i<3;i++)matcher._updateRangeMapping(.1,null,null,scan,0,0);
      const parkedMatch=matcher.scanMatch.attempted;
      matcher.lastVisualMotion=good;matcher._updateRangeMapping(.1,null,null,scan,0,0);
      const awakeMatch=matcher.scanMatch.attempted;
      const staticImage=document.createElement('canvas');staticImage.width=240;staticImage.height=150;
      const ctx=staticImage.getContext('2d'),image=ctx.createImageData(240,150);
      let seed=71;
      for(let i=0;i<image.data.length;i+=4){seed=(Math.imul(seed,1664525)+1013904223)>>>0;
        image.data[i]=image.data[i+1]=image.data[i+2]=seed>>>24;image.data[i+3]=255;}
      ctx.putImageData(image,0,0);
      const parked=new MonocularIMUVSLAM();parked.reset({x:0,y:0,theta:0});
      parked.sensorConfig.nx1Camera=true;parked.sensorConfig.nx1Compass=false;
      parked.pose.v=.01;parked.lastVisualMotion={...good,atS:0};
      let maxDrift=0,maxTracks=0;
      for(let i=0;i<300;i++){
        parked.processFrame(staticImage,{t:i/30,gyro:{x:0,y:0,z:.005},accel:{x:0,y:0,z:9.81}},
          {v:0,omega:0},1/30,null,{id:Math.floor(i/2),clock:'sensor',timeMs:Math.floor(i/2)*2000/30,ageMs:i%2*1000/30});
        maxDrift=Math.max(maxDrift,Math.hypot(parked.pose.x,parked.pose.y));maxTracks=Math.max(maxTracks,parked.trackedCount);
      }
      return {recoveryWake,parkedMatch,awakeMatch,parkedImage:{maxDrift,maxTracks,bias:parked.pose.bOmega,wakes:parked._hasRecentVisualMotion()},
        forward:run(good),reverse:run({...good,velocity:-.03}),
        parked:run(null),stale:run({...good,atS:.7}),future:run({...good,atS:2}),
        uncertain:run({...good,sigma:.025}),local:run({...good,accepted:false}),
        small:run({...good,velocity:.005}),noCamera:run(good,false),
        invalid:run({...good,sigma:NaN})};
    });
    for(const k of ['forward','reverse']){
      assert(r[k].wakes&&r[k].v>0&&r[k].x>0);
      assert.equal(r[k].bias,0,'moving observations must not be learned as gyro bias');
    }
    for(const k of ['parked','stale','future','uncertain','local','small','noCamera','invalid']){
      assert(!r[k].wakes);assert.equal(r[k].v,0);assert.equal(r[k].x,0);
      assert(r[k].bias>0,'stationary calibration still operates without trustworthy motion');
    }
    assert(r.parkedImage.maxTracks>10,'stationary check needs real tracked image features');
    assert(r.parkedImage.maxDrift<.002&&!r.parkedImage.wakes,'fresh static images must settle after the previous motion expires');
    assert(Math.abs(r.parkedImage.bias-.005)<.0001,'stationary gyro calibration must recover');
    assert(!r.parkedMatch&&r.awakeMatch,'fresh visual movement must wake real lidar scan matching despite zero prior speed');
    assert(!r.recoveryWake,'recovery must discard motion evidence from before a fall/reposition');
    console.log('PASS visual wake: fresh confidence prevents false ZUPT; parked/stale/local/uncertain/disabled observations retain stationary behavior');
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
