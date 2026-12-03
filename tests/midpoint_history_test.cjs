const assert=require('node:assert/strict');
(async()=>{
  const {MotionHistory,deskewScan}=await import('../public/js/lidar-prep.js');
  const {LagPredictor}=await import('../public/js/predict.js');
  const {LAYOUT,SPEC}=await import('../public/js/vehicle-spec.js');
  const o=SPEC.wheelbaseM/2;
  const expected=(v,w,t)=>{
    const a=w*t;
    return {x:Math.abs(w)<1e-10?v*t:v/w*Math.sin(a)+o*(Math.cos(a)-1),
      y:Math.abs(w)<1e-10?0:v/w*(1-Math.cos(a))+o*Math.sin(a),th:a};
  };
  for(const v of [-.2,.2])for(const w of [-.6,.6]){
    const h=new MotionHistory();h.push(0,w,v);h.push(1,w,v);
    const p=h.relPose(1,0),q=expected(v,w,1);
    assert(Math.hypot(p.x-q.x,p.y-q.y)<1e-10);
    const back=h.relPose(0,1),c=Math.cos(q.th),s=Math.sin(q.th);
    assert(Math.hypot(q.x+back.x*c-back.y*s,q.y+back.x*s+back.y*c)<1e-10);
    const target=[1.5,.8],mount=LAYOUT.d500Centre[0];
    const ray={relAngle:Math.atan2(target[1],target[0]-mount),distM:Math.hypot(target[0]-mount,target[1]),hit:true,tOff:-1};
    const corrected=deskewScan([ray],h,1,1)[0];
    const x=(target[0]-q.x)*c+(target[1]-q.y)*s-mount;
    const y=-(target[0]-q.x)*s+(target[1]-q.y)*c;
    assert(Math.hypot(corrected.distM*Math.cos(corrected.relAngle)-x,corrected.distM*Math.sin(corrected.relAngle)-y)<1e-9);
    const predictor=new LagPredictor(),state={x:0,y:0,th:0,v,k:w/v};
    for(let i=0;i<100;i++)predictor._step(state,{v,k:w/v},.01);
    assert(Math.hypot(state.x-q.x,state.y-q.y)<1e-9);
  }
  console.log('PASS midpoint motion history: inverse poses, sensor lever arm, deskew and lag prediction in both gears/turn directions');
})().catch(e=>{console.error(e);process.exitCode=1;});
