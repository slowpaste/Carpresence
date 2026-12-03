// Scorer only: recover exact sensor/mesh identities at recorded poses, outside navigation.
const {chromium}=require('playwright');
const fs=require('node:fs');
const assert=require('node:assert/strict');
(async()=>{
  const input=process.argv[3]||'runs/navigation-front-seed1-depth.json';
  const run=JSON.parse(fs.readFileSync(input,'utf8'));
  const trace=run.results.find(t=>t.id==='between-rocks')?.depthTrace;
  assert(trace?.length,'run navbench with depthTrace=1 first');
  const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  try{
    const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const r=await page.evaluate(async(trace)=>{
      const {SyntheticSCX30World,TOF8X8_PITCH_DOWN}=await import('/js/sim-world.js');
      const {LAYOUT,SPEC}=await import('/js/vehicle-spec.js');
      const sim=new SyntheticSCX30World();sim.sensorGeometry='mesh';
      const rock=sim.obstacles.find(o=>o.id==='rock-7'),rows=[];
      for(const d of trace){
        if(!Array.isArray(d.actual.R)||!Number.isFinite(d.actual.z))throw Error('exact recorded pose required');
        Object.assign(sim.vehicle,d.actual);sim._bodyFrame=()=>d.actual.R;
        const origin=sim._toWorldPt(d.actual.R,...LAYOUT.tof8x8),ideal=sim.sampleToFGrid8x8();
        const measured=d.raw.filter(z=>z[2]<2);
        if(measured.length!==d.points.length)throw Error('depth trace address mismatch');
        const samples=[];
        for(let j=0;j<measured.length;j++){
          const [row,col]=measured[j],zone=ideal[row*8+col];
          const tx=Math.tan(((col+.5)/8-.5)*SPEC.tof8FovDeg*Math.PI/180);
          const ty=Math.tan(((row+.5)/8-.5)*SPEC.tof8FovDeg*Math.PI/180),norm=Math.hypot(tx,ty,1);
          const c=Math.cos(TOF8X8_PITCH_DOWN),s=Math.sin(TOF8X8_PITCH_DOWN);
          const dir=sim._toWorldDir(d.actual.R,(c-ty*s)/norm,-tx/norm,(-s-ty*c)/norm);
          const actual=origin.map((v,i)=>v+zone.distM*dir[i]);
          if(zone.hitType==='rock'&&Math.hypot(actual[0]-rock.x,actual[1]-rock.y)<=rock.radius+.001)
            samples.push({row,col,actualHeight:actual[2],estimatedHeight:d.points[j].z,
              estimatedGround:d.points[j].ground,aboveGround:d.points[j].aboveGround,
              guardEligible:d.points[j].aboveGround>=.025&&d.points[j].aboveGround<=.165});
        }
        if(samples.length)rows.push({t:d.t,samples});
      }
      return {target:rock.id,rows};
    },trace);
    r.input=input;r.noiseSeeds=run.noiseSeeds;r.note='Exact recorded body pose and original noiseless mesh identify the return; estimated classifications remain separate.';
    fs.writeFileSync('runs/front-depth-classification.json',JSON.stringify(r,null,2));
    console.log(JSON.stringify(r,null,2));
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
