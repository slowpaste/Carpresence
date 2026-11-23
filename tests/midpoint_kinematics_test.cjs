const assert=require('node:assert/strict');
(async()=>{
  const {advanceMidpoint,midpointGoalArc,MIDPOINT_OFFSET_M:o}=await import('../public/js/vehicle-kinematics.js');
  let worst=0,connectors=0;
  for(const theta of [0,.7,-2])for(const k of [-5,-.5,0,.5,5])for(const travel of [-.3,-.08,.08,.3]){
    const yaw=k*travel,p=advanceMidpoint(.4,-.7,theta,travel,yaw);
    let ex,ey;
    if(k===0){ex=.4+travel*Math.cos(theta);ey=-.7+travel*Math.sin(theta);}
    else {
      // Independently rotate the midpoint around the rear axle's instantaneous centre.
      const cx=-o,cy=1/k,c=Math.cos(yaw),s=Math.sin(yaw);
      const x=cx-c*cx+s*cy,y=cy-s*cx-c*cy;
      ex=.4+x*Math.cos(theta)-y*Math.sin(theta);ey=-.7+x*Math.sin(theta)+y*Math.cos(theta);
    }
    worst=Math.max(worst,Math.hypot(p[0]-ex,p[1]-ey));
    const back=advanceMidpoint(...p,-travel,-yaw);
    assert(Math.hypot(back[0]-.4,back[1]+.7)<1e-10);
    const half=advanceMidpoint(.4,-.7,theta,travel/2,yaw/2),two=advanceMidpoint(...half,travel/2,yaw/2);
    assert(Math.hypot(two[0]-p[0],two[1]-p[1])<1e-10);
    if(Math.abs(travel)<.1){
      const q=advanceMidpoint(0,0,0,travel,yaw),arc=midpointGoalArc(q[0],q[1],Math.sign(travel),6);
      assert(arc);assert(Math.abs(arc.k-k)<1e-8);assert(Math.abs(arc.distance-Math.abs(travel))<1e-8);connectors++;
    }
  }
  assert(worst<1e-10);assert.equal(advanceMidpoint(0,0,0,1,0)[0],1);
  assert.equal(midpointGoalArc(.02,.1,1,1),null,'unrealizable lateral goal cannot become a straight chord');
  assert.equal(midpointGoalArc(-2*o,0,-1,6).k,0,'straight reverse is valid at the circular formula singularity');
  console.log('PASS midpoint circle geometry, inverse/half steps and forward/reverse goal connectors',{worst,connectors});
})().catch(e=>{console.error(e);process.exitCode=1;});
