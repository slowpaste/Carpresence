// Scorer-only replay of recorded physical poses; never feeds truth to navigation.
const {chromium}=require('playwright');
const fs=require('node:fs');
const assert=require('node:assert/strict');
(async()=>{
  const input=process.argv[3]||'runs/navigation-loss-write-front.json';
  const recorded=JSON.parse(fs.readFileSync(input,'utf8'));
  const task=recorded.results.find(t=>t.id==='between-rocks');
  assert(task?.estimatorTrace?.length,'recorded physical trajectory required');
  const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  try{
    const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const result=await page.evaluate(async(samples)=>{
      const {SyntheticSCX30World,TOF8X8_PITCH_DOWN}=await import('/js/sim-world.js');
      const {SPEC,LAYOUT}=await import('/js/vehicle-spec.js');
      const sim=new SyntheticSCX30World();sim.sensorGeometry='mesh';
      const rock=sim.obstacles.find(o=>o.id==='rock-7');
      const bodyFrame=sim._bodyFrame.bind(sim),rows=[];
      for(const sample of samples){
        const a=sample.actual;Object.assign(sim.vehicle,a,{z:a.z??0});
        sim._bodyFrame=()=>a.R||bodyFrame();
        const R=sim._bodyFrame(),origin=sim._toWorldPt(R,...LAYOUT.tof8x8);
        let hits=0,bandHits=0;const heights=[];
        for(const zone of sim.sampleToFGrid8x8()){
          const tx=Math.tan(((zone.col+.5)/8-.5)*SPEC.tof8FovDeg*Math.PI/180);
          const ty=Math.tan(((zone.row+.5)/8-.5)*SPEC.tof8FovDeg*Math.PI/180);
          const norm=Math.hypot(tx,ty,1),c=Math.cos(TOF8X8_PITCH_DOWN),s=Math.sin(TOF8X8_PITCH_DOWN);
          const d=sim._toWorldDir(R,(c-ty*s)/norm,-tx/norm,(-s-ty*c)/norm);
          const p=origin.map((v,i)=>v+zone.distM*d[i]);
          if(zone.hitType==='rock'&&Math.hypot(p[0]-rock.x,p[1]-rock.y)<=rock.radius+.001){
            hits++;heights.push(p[2]);if(p[2]>.025)bandHits++;
          }
        }
        const dx=rock.x-origin[0],dy=rock.y-origin[1];
        const bearing=Math.atan2(Math.sin(Math.atan2(dy,dx)-a.theta),Math.cos(Math.atan2(dy,dx)-a.theta));
        rows.push({t:sample.t,x:a.x,y:a.y,bearingDeg:bearing*180/Math.PI,
          circleClearanceCm:100*(Math.hypot(a.x-rock.x,a.y-rock.y)-rock.radius-.11),
          hits,bandHits,heights,exactRecordedBodyPose:Array.isArray(a.R)&&Number.isFinite(a.z)});
      }
      return {target:rock.id,horizontalFovDeg:SPEC.tof8FovDeg,note:'Half-second pose samples, not every sensor exposure. Conservative circle clearance is not rigid-body contact.',rows};
    },task.estimatorTrace);
    result.input=input;
    fs.writeFileSync('runs/front-observability.json',JSON.stringify(result,null,2));
    console.log(JSON.stringify({...result,rows:result.rows.filter(r=>r.t<7).map(r=>({...r,x:+r.x.toFixed(3),y:+r.y.toFixed(3),bearingDeg:+r.bearingDeg.toFixed(1),circleClearanceCm:+r.circleClearanceCm.toFixed(1)}))},null,2));
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
