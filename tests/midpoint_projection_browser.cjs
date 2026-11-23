const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try{
    const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const r=await page.evaluate(async()=>{
      const {MonocularIMUVSLAM}=await import('/js/vslam.js');
      const {setCameraCalOverride,simCameraCal}=await import('/js/camera-model.js');
      const {SPEC}=await import('/js/vehicle-spec.js');setCameraCalOverride(simCameraCal());
      const rows=[],o=SPEC.wheelbaseM/2;
      for(const velocity of [-.2,.2])for(const yaw of [-.05,.05]){
        const s=new MonocularIMUVSLAM();s.sensorConfig.nx1Compass=false;
        Object.assign(s.pose,{x:0,y:0,theta:0,v:velocity,bOmega:0});
        const camera=s._cameraAt({pitch:0,roll:0}),c=Math.cos(yaw),sn=Math.sin(yaw),travel=velocity*.1;
        // Independent rear-axle circle followed by translating the body origin.
        const radius=travel/yaw,dx=radius*sn+o*(c-1),dy=radius*(1-c)+o*sn;
        const pairs=Array.from({length:18},(_,i)=>{
          const x=camera.C[0]+[.3,.55,.85][i%3],y=i%2?-.12:.12;
          const a=s._projectLocal3DToPixel(x,y,0,camera);
          const b=s._projectLocal3DToPixel((x-dx)*c+(y-dy)*sn,-(x-dx)*sn+(y-dy)*c,0,camera);
          return {prevX:a.u,prevY:a.v,x:b.u,y:b.v,dx:b.u-a.u,dy:b.v-a.v};
        });
        s._updateVIO(pairs,{gyro:{z:yaw/.1},accel:{x:0}},{v:velocity,omega:yaw/.1},1/30,
          {dt:.1,yaw,attitude:{pitch:0,roll:0},previousAttitude:{pitch:0,roll:0}});
        const a=yaw/3,expectedX=radius*Math.sin(a)+o*(Math.cos(a)-1),expectedY=radius*(1-Math.cos(a))+o*Math.sin(a);
        rows.push({velocity,yaw,motion:s.visualMotion,poseError:Math.hypot(s.pose.x-expectedX,s.pose.y-expectedY)});
      }
      return rows;
    });
    for(const x of r){assert(x.motion.accepted);assert(Math.abs(x.motion.velocity-x.velocity)<1e-7);assert(x.poseError<1e-7);}
    console.log('PASS midpoint camera velocity and VIO prediction across both gears/yaw directions',JSON.stringify(r));
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
