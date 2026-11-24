const assert=require('node:assert/strict');
(async()=>{
 const {AssistDriver,ASSIST,intentFromStick}=await import('../public/js/assist.js');
 const {ObstacleField,freeDistance,BODY_HALF_WIDTH}=await import('../public/js/proximity.js');
 const {curvatureForSteering}=await import('../public/js/navigation.js');
 const {advanceMidpoint}=await import('../public/js/vehicle-kinematics.js');
 const points=gap=>[[0,BODY_HALF_WIDTH+gap,'left']];
 const settle=(driver,steer,pts,v=.08)=>{let out;for(let i=0;i<40;i++)out=driver.step({v,k:curvatureForSteering(steer),steering:steer},{points:pts,dt:.033});return out;};
 const left=settle(new AssistDriver(),0,points(.04));
 assert(left.steering>0&&left.steering<=ASSIST.sideMaxSteer);
 const right=settle(new AssistDriver(),0,[[0,-BODY_HALF_WIDTH-.04,'right']]);assert(right.steering<0);
 assert(Math.abs(left.steering+right.steering)<1e-10);
 assert(Math.abs(settle(new AssistDriver(),0,[...points(.04),[0,-BODY_HALF_WIDTH-.04,'right']]).steering)<1e-10);
 assert(settle(new AssistDriver(),0,points(.04),-.08).steering<0,'reverse changes the lateral push direction');
 assert(settle(new AssistDriver(),-.2,points(.04)).steering<0,'moderate counter-steer overcomes the push');
 for(const s of [-1,1])assert.equal(settle(new AssistDriver(),s,points(.01)).steering,s,'full steering authority');
 assert.equal(settle(new AssistDriver(),0,points(.3)).steering,0);
 const d=new AssistDriver();settle(d,0,points(.04));assert.equal(d.step({v:0,k:0,steering:0},{points:points(.04)}).steering,0);
 const obs=new ObstacleField(),pose={x:0,y:0,theta:0};obs.setToF({left:.05},pose,0);
 settle(d,0,obs.bodyPoints(pose,0));assert.equal(d.step({v:.08,k:0,steering:0},{points:obs.bodyPoints(pose,351)}).steering,0,'expired points cannot keep pushing');
 const stepper=new AssistDriver(),first=stepper.step({v:.08,k:0,steering:0},{points:points(.01),dt:.033});assert(first.steering>0&&first.steering<.05,'gradual engagement');
 assert.equal(left.free,freeDistance(points(.04),curvatureForSteering(left.steering),1,ASSIST.maxLook),'stop prediction follows corrected steering');
 // Independent wall sensor: drive north beside x=0, requesting a gentle left turn.
 const run=assisted=>{
  const a=new AssistDriver();let x=.15,y=0,theta=Math.PI/2,minGap=Infinity;
  for(let i=0;i<300;i++){
   const c=Math.cos(theta),s=Math.sin(theta),pts=[];
   for(let dy=-.12;dy<=.12;dy+=.03){const dx=-x,wy=dy;pts.push([dx*c+wy*s,-dx*s+wy*c,'lidar']);}
   const raw=-.12,intent=intentFromStick(raw,.4,true),out=assisted?a.step(intent,{points:pts,dt:.033}):{steering:raw};
   [x,y,theta]=advanceMidpoint(x,y,theta,.08*.033,curvatureForSteering(out.steering)*.08*.033);
   const gap=x-.081*Math.abs(Math.cos(theta))-.036*Math.abs(Math.sin(theta));minGap=Math.min(minGap,gap);
   if(gap<0)break;
  }
  return {minGap,x,y};
 };
 const raw=run(false),assisted=run(true);assert(raw.minGap<0);assert(assisted.minGap>.02,JSON.stringify({raw,assisted}));
 console.log('PASS gentle side push, counter-steer/full lock, reverse, expiry, smoothing, corrected stop arc and synthetic wall approach',JSON.stringify({left:left.steering,raw,assisted}));
})().catch(e=>{console.error(e);process.exitCode=1;});
