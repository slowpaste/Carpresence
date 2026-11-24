// Experimental scorer, never imported by navigation. Fit uses measured points only;
// exact mesh labels are joined afterwards to expose floor false positives.
const fs = require('node:fs');
const assert = require('node:assert/strict');
const {createHash} = require('node:crypto');
const {chromium} = require('playwright');
const hash = data => createHash('sha256').update(data).digest('hex');
function fitPlane(points, pose) {
  const p = points.filter(p => p.row >= 4 && Math.abs(p.z-pose.z)<.06 &&
    Math.hypot(p.x-pose.x,p.y-pose.y)<.8).map(p=>
      ({x:p.x-pose.x,y:p.y-pose.y,z:p.z-pose.z,row:p.row,col:p.col}));
  if(p.length<12) return null;
  let best=null;
  for(let i=0;i<p.length;i++) for(let j=i+1;j<p.length;j++) for(let k=j+1;k<p.length;k++) {
    const u=p[i],v=p[j],w=p[k],dx=v.x-u.x,dy=v.y-u.y,ex=w.x-u.x,ey=w.y-u.y;
    const det=dx*ey-dy*ex;
    if(Math.abs(det)<.0002)continue;
    const a=((v.z-u.z)*ey-(w.z-u.z)*dy)/det;
    const b=(dx*(w.z-u.z)-ex*(v.z-u.z))/det;
    if(Math.hypot(a,b)>.25)continue;
    const c=u.z-a*u.x-b*u.y;
    const support=p.filter(q=>Math.abs(q.z-a*q.x-b*q.y-c)<.006);
    const error=support.reduce((s,q)=>s+Math.abs(q.z-a*q.x-b*q.y-c),0);
    if(!best||support.length>best.n||(support.length===best.n&&error<best.error))
      best={a,b,c,n:support.length,error,support};
  }
  if(!best||best.n<12||best.n<p.length*.6)return null;
  const q=best.support;
  if(new Set(q.map(p=>p.row)).size<2||new Set(q.map(p=>p.col)).size<4||
    Math.max(...q.map(p=>p.x))-Math.min(...q.map(p=>p.x))<.08||
    Math.max(...q.map(p=>p.y))-Math.min(...q.map(p=>p.y))<.10)return null;
  return {a:best.a,b:best.b,c:best.c,n:best.n,candidates:p.length};
}
function syntheticControls() {
  const controls={};
  for(const mode of ['level','slope','sideRock','raisedSurface']) {
    const points=[];
    for(let row=4;row<8;row++)for(let col=0;col<8;col++) {
      const x=.12+(7-row)*.06,y=(col-3.5)*.035;
      const rock=mode==='sideRock'&&col===7&&row<7;
      const noise=.002*Math.sin(row*31+col*17);
      const z=noise+(mode==='slope'?.08*x-.05*y:0)+(rock?.02:0)+(mode==='raisedSurface'?.04:0);
      points.push({x,y,z,row,col,rock});
    }
    const plane=fitPlane(points.map(({x,y,z,row,col})=>({x,y,z,row,col})),{x:0,y:0,z:0});
    assert(plane,'synthetic support unexpectedly rejected: '+mode);
    const positives=points.filter(p=>p.z-plane.a*p.x-plane.b*p.y-plane.c>=.015);
    controls[mode]={plane,falseObstacle:positives.filter(p=>!p.rock).length,
      detectedRock:positives.filter(p=>p.rock).length,rock:points.filter(p=>p.rock).length};
  }
  assert.equal(controls.level.falseObstacle,0);
  assert.equal(controls.slope.falseObstacle,0);
  assert.equal(controls.sideRock.detectedRock,3);
  controls.raisedSurface.note='A whole raised patch is also a plane: accepted with zero obstacle residual. This fit alone cannot certify traversable ground.';
  return controls;
}
(async()=>{
  const base=process.argv[2]||'http://127.0.0.1:18081';
  const input=process.argv[3]||'runs/navigation-front-seed1-depth.json';
  const output=process.argv[4]||'runs/depth-plane-diagnostic.json';
  const bytes=fs.readFileSync(input),run=JSON.parse(bytes);
  assert(run.results.some(t=>t.depthTrace?.length),'depthTrace=1 recording required');
  assert.equal(run.geometry,'mesh','mesh recording required');
  assert.equal(run.fixtureVersion,'room-solids-v2','unsupported recorded fixture');
  const sourceNames=['sim-world.js','vehicle-spec.js'];
  const sources=Object.fromEntries(sourceNames.map(n=>[n,hash(fs.readFileSync('public/js/'+n))]));
  if(run.localSource){
    assert.deepEqual(run.localSource.changedDuringRun,[],'recording changed source');
    for(const n of sourceNames)assert.equal(run.localSource.sha256[n],sources[n],'recorded mesh source differs: '+n);
  }
  const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  try {
    const page=await browser.newPage();await page.goto(base+'/brain.html');
    const served=await page.evaluate(async names=>Object.fromEntries(await Promise.all(names.map(async n=>
      [n,await(await fetch('/js/'+n)).text()]))),sourceNames);
    for(const n of sourceNames)assert.equal(hash(served[n]),sources[n],'served source mismatch: '+n);
    const labelled=await page.evaluate(async tasks=>{
      const {SyntheticSCX30World,TOF8X8_PITCH_DOWN,TOF8X8_MOUNT_Z}=await import('/js/sim-world.js');
      const {LAYOUT,SPEC}=await import('/js/vehicle-spec.js');
      const sim=new SyntheticSCX30World();sim.sensorGeometry='mesh';
      return tasks.flatMap(task=>(task.depthTrace||[]).map(d=>{
        if(!d.actual.R||!Number.isFinite(d.actual.z))throw Error('exact body pose missing');
        Object.assign(sim.vehicle,d.actual);sim._bodyFrame=()=>d.actual.R;
        const ideal=sim.sampleToFGrid8x8(),raw=d.raw.filter(z=>z[2]<2);
        if(raw.length!==d.points.length)throw Error('raw/point mismatch');
        const origin=sim._toWorldPt(d.actual.R,LAYOUT.tof8x8[0],0,TOF8X8_MOUNT_Z);
        return {task:task.id,t:d.t,pose:d.pose,mapLost:d.mapLost,
          points:d.points.map((p,i)=>{
            const [row,col]=raw[i],zone=ideal[row*8+col];
            const tx=Math.tan(((col+.5)/8-.5)*SPEC.tof8FovDeg*Math.PI/180);
            const ty=Math.tan(((row+.5)/8-.5)*SPEC.tof8FovDeg*Math.PI/180),norm=Math.hypot(tx,ty,1);
            const c=Math.cos(TOF8X8_PITCH_DOWN),s=Math.sin(TOF8X8_PITCH_DOWN);
            const dir=sim._toWorldDir(d.actual.R,(c-ty*s)/norm,-tx/norm,(-s-ty*c)/norm);
            return {...p,row,col,label:zone.hitType,trueHeight:origin[2]+zone.distM*dir[2]};
          })};
      }));
    },run.results);
    const thresholds=[.01,.015,.02,.025];
    const scores={};
    for(const method of ['mappedGround','mappedGroundFitCohort','localPlane'])for(const threshold of thresholds)
      scores[method+':'+threshold]={floor:0,falseObstacle:0,rock:0,detectedRock:0,lowRock:0,detectedLowRock:0,frames:0,falseFloorFrames:0,rockFrames:0,detectedRockFrames:0};
    let fitted=0;
    const fitMs=[];
    const frames=[];
    for(const d of labelled) {
      // Deliberately discard all truth before fitting. No label or actual pose enters fitPlane.
      const start=performance.now();
      const plane=fitPlane(d.points.map(({x,y,z,row,col})=>({x,y,z,row,col})),d.pose);
      fitMs.push(performance.now()-start);
      if(plane)fitted++;
      const residual=p=>p.z-d.pose.z-plane.a*(p.x-d.pose.x)-plane.b*(p.y-d.pose.y)-plane.c;
      for(const method of ['mappedGround','mappedGroundFitCohort','localPlane'])for(const threshold of thresholds){
        if(method!=='mappedGround'&&!plane)continue;
        const score=scores[method+':'+threshold];score.frames++;
        let falseFloor=false,rock=false,detectedRock=false;
        for(const p of d.points){
          const above=method==='localPlane'?residual(p):p.aboveGround;
          const detected=above>=threshold&&above<=.165;
          if(p.label==='floor'){score.floor++;if(detected){score.falseObstacle++;falseFloor=true;}}
          if(p.label==='rock'){
            score.rock++;rock=true;if(detected){score.detectedRock++;detectedRock=true;}
            if(p.trueHeight<=.025){score.lowRock++;score.detectedLowRock+=+detected;}
          }
        }
        score.falseFloorFrames+=+falseFloor;score.rockFrames+=+rock;score.detectedRockFrames+=+detectedRock;
      }
      frames.push({task:d.task,t:d.t,mapLost:d.mapLost,plane,
        rock:d.points.filter(p=>p.label==='rock').map(p=>({row:p.row,col:p.col,mapped:p.aboveGround,local:plane?residual(p):null}))});
    }
    for(const n of sourceNames)assert.equal(hash(fs.readFileSync('public/js/'+n)),sources[n],'source changed');
    fitMs.sort((a,b)=>a-b);
    const result={input,inputSha256:hash(bytes),sources,recordedSourceVerified:!!run.localSource,
      fixtureVersion:run.fixtureVersion,noiseSeeds:run.noiseSeeds,
      diagnosticSha256:hash(fs.readFileSync(__filename)),
      frames:labelled.length,fitted,scores,controls:syntheticControls(),
      desktopNodeFitMs:{median:fitMs[Math.floor(fitMs.length*.5)],p95:fitMs[Math.floor(fitMs.length*.95)],max:fitMs.at(-1)},diagnostics:frames,
      note:'Exploratory local-plane consensus (6 mm, 60% support), not production. Recorded estimated points only enter fit; exact recorded body pose and mesh only label evaluation. No universal floor/obstacle separation or physical validation claimed.'};
    fs.writeFileSync(output,JSON.stringify(result,null,2));
    console.log(JSON.stringify({...result,diagnostics:undefined},null,2));
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
