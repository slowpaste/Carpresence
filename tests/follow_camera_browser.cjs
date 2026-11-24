const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 try {
  const page=await browser.newPage({viewport:{width:1440,height:1000}});
  await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/');
  await page.waitForFunction(()=>window.__SCX30_APP__?.vslam);
  await page.evaluate(()=>{
   navigator.getGamepads=()=>[{index:0,id:'Synthetic controller',connected:true,mapping:'standard',
    axes:[.6,0,0,0],buttons:Array.from({length:17},()=>({pressed:false,value:0}))}];
  });
  await page.waitForFunction(()=>window.__SCX30_APP__.state.inputProfile==='gamepad'
   &&window.__SCX30_APP__.vslam.mapView.orient==='car');
  const results=await page.evaluate(()=>{
   const s=window.__SCX30_APP__.vslam,m=s.mapView,results=[];
   const settle=(w,h)=>{for(let i=0;i<600;i++){m.lastT=performance.now()-1000/60;s._updateMapCamera(w,h);}};
   for(const [w,h] of [[1440,900],[844,390],[390,700]])for(const span of [.35,1,4.3])for(const pitch of [.4,.7,1.2]) {
    Object.assign(m,{orient:'car',mode:'follow',is3D:true,orbitPitch:pitch,orbitYaw:s.pose.theta-Math.PI/2,
      carYawOffset:0,rotVel:0,spanM:span,spanTarget:null,cx:s.pose.x,cy:s.pose.y,velX:0,velY:0});
    settle(w,h);
    const cam=s._get3DCameraParams(w,h),body=s._project3D(s.pose.x,s.pose.y,.06,cam);
    let clipped=0;for(const x of [-.081,.081])for(const y of [-.036,.036])for(const z of [0,.12])
      if(!s._project3D(s.pose.x+x*Math.cos(s.pose.theta)-y*Math.sin(s.pose.theta),s.pose.y+x*Math.sin(s.pose.theta)+y*Math.cos(s.pose.theta),z,cam))clipped++;
    const wx=s.pose.x+Math.cos(s.pose.theta)*span*.2,wy=s.pose.y+Math.sin(s.pose.theta)*span*.2;
    const p=s._project3D(wx,wy,0,cam),world=s.canvasToWorld(p.px,p.py,w,h);
    const old={...cam,cx:s.pose.x+Math.cos(s.pose.theta)*span*.16,cy:s.pose.y+Math.sin(s.pose.theta)*span*.16};
    results.push({w,h,span,pitch,bodyY:body.py/h,oldBodyY:s._project3D(s.pose.x,s.pose.y,.06,old).py/h,clipped,pickingError:Math.hypot(world.x-wx,world.y-wy)});
   }
   m.orient='map';m.mode='follow';settle(1440,900);
   results.push({northUpError:Math.hypot(m.cx-s.pose.x,m.cy-s.pose.y)});
   m.mode='manual';m.cx+=1;m.cy-=2;const before=[m.cx,m.cy];settle(1440,900);
   results.push({manualShift:Math.hypot(m.cx-before[0],m.cy-before[1])});
   for(const theta of [0,1.7,-2.8]){
    s.pose.theta=theta;
    Object.assign(m,{orient:'car',mode:'follow',is3D:false,rot2D:theta-Math.PI/2,
      spanM:1,spanTarget:null,rotVel:0});settle(390,700);
    const p=s.worldToCanvas(s.pose.x,s.pose.y,390,700),world=s.canvasToWorld(p.px,p.py,390,700);
    results.push({twoDY:p.py/700,twoDX:p.px/390,twoDPick:Math.hypot(world.x-s.pose.x,world.y-s.pose.y)});
   }
   Object.assign(m,{orient:'car',mode:'follow',is3D:true,orbitPitch:.7,orbitYaw:s.pose.theta-Math.PI/2,
      spanM:1,spanTarget:null,carYawOffset:0});settle(1440,900);
   return results;
  });
  for(const r of results){
   if('bodyY' in r){assert(r.bodyY>r.oldBodyY&&r.bodyY<=.701,JSON.stringify(r));if(r.pitch>=.7)assert(r.bodyY>.56,JSON.stringify(r));assert.equal(r.clipped,0,JSON.stringify(r));assert(r.pickingError<1e-6,JSON.stringify(r));}
   if('northUpError' in r)assert(r.northUpError<1e-6);
   if('manualShift' in r)assert.equal(r.manualShift,0);
   if('twoDY' in r){assert(Math.abs(r.twoDY-.7)<1e-6);assert(Math.abs(r.twoDX-.5)<1e-6);assert(r.twoDPick<1e-6);}
  }
  await page.waitForTimeout(100);await page.screenshot({path:'runs/follow-camera-ahead.png'});
  console.log('PASS forward framing, near-plane clearance, picking, manual pan and map follow',JSON.stringify(results));
 } finally {await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
