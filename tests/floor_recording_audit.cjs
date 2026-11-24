// Internal-consistency audit of recorded data. No external floor/pose truth is available.
const {chromium}=require('playwright'),fs=require('node:fs'),crypto=require('node:crypto');
const {execFileSync}=require('node:child_process'),assert=require('node:assert/strict');
const hash=s=>crypto.createHash('sha256').update(s).digest('hex');
const base=process.argv[2]||'http://127.0.0.1:18081',output=process.argv[3]||'runs/floor-recording-audit.json';
const flag=process.argv.indexOf('--baseline-ref'),ref=flag>=0?process.argv[flag+1]:null;
const runFlag=process.argv.indexOf('--run'),runName=runFlag>=0?process.argv[runFlag+1]:'run-20261123-213717';
(async()=>{
 const names=['vslam.js','mapping.js','replay.js'];
 const sources=Object.fromEntries(names.map(n=>[n,ref&&n!=='replay.js'?execFileSync('git',['show',`${ref}:public/js/${n}`]):fs.readFileSync('public/js/'+n)]));
 const disk=Object.fromEntries(names.map(n=>[n,hash(fs.readFileSync('public/js/'+n))]));
 const browser=await chromium.launch({channel:'chrome',headless:true});
 try{
  const page=await browser.newPage();
  for(const n of names)await page.route('**/js/'+n,r=>r.fulfill({contentType:'application/javascript',body:sources[n]}));
  await page.goto(base+'/brain.html');
  const result=await page.evaluate(async(runName)=>{
   const {replayRun,drawGrid}=await import('/js/replay.js');
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   const {VoxelMap,Z_DIM,Z_MIN,Z_RES,OCC_Q,BAND_LO,BAND_HI}=await import('/js/mapping.js');
   let active=null,groundUpdates=0,belowSupportUpdates=0,below50mm=0,minResidual=Infinity;
   const update=MonocularIMUVSLAM.prototype._updateRangeMapping,setGround=VoxelMap.prototype.setGround;
   MonocularIMUVSLAM.prototype._updateRangeMapping=function(...args){active=this;try{return update.apply(this,args);}finally{active=null;}};
   VoxelMap.prototype.setGround=function(x,y,z,blend){
    if(active&&blend===.2){
     const p=active.pose,a=active.attitude,c=Math.cos(p.theta),s=Math.sin(p.theta);
     const dx=x-p.x,dy=y-p.y,bx=c*dx+s*dy,by=-s*dx+c*dy;
     const residual=-Math.sin(a.pitch)*Math.cos(a.roll)*bx-Math.sin(a.roll)*by+Math.cos(a.pitch)*Math.cos(a.roll)*(z-p.z);
     groundUpdates++;if(residual<-BAND_LO)belowSupportUpdates++;if(z-p.z<-.05)below50mm++;
     minResidual=Math.min(minResidual,residual);
    }
    return setGround.call(this,x,y,z,blend);
   };
   const events=(await(await fetch('/replays/'+runName+'/events.jsonl')).text()).trim().split('\n').map(JSON.parse);
   const {vslam,score}=await replayRun(events,async()=>null,{camera:false});
   const vm=vslam.voxelMap,g=[...vm.groundZ].filter(Number.isFinite).sort((a,b)=>a-b);
   let occupied=0,centroidMismatch=0;
   for(let col=0;col<vm.groundZ.length;col++){
    if(vm.logOdds2D[col]<=.75)continue;occupied++;
    let band=false;const ground=vm.groundAt(col);
    for(let l=0;l<Z_DIM;l++)if(vm.lo[col*Z_DIM+l]>OCC_Q){
     const z=Z_MIN+(l+vm.frac[col*Z_DIM+l]/255)*Z_RES;
     if(z>=ground+BAND_LO&&z<=ground+BAND_HI)band=true;
    }
    if(!band)centroidMismatch++;
   }
   return{groundUpdates,belowSupportUpdates,below50mm,minResidual,rejected:vslam.mapStats.tofBelowSupport||0,
    groundCells:g.length,groundPercentiles:[0,.1,.5,.9,1].map(q=>g[Math.floor((g.length-1)*q)]),
    occupied,centroidMismatch,score,image:drawGrid(vslam)};
  },runName);
  for(const n of names)assert.equal(hash(fs.readFileSync('public/js/'+n)),disk[n],'sources changed during replay');
  if(!ref)assert.equal(result.belowSupportUpdates,0,'deep below-support points must not establish ground');
  fs.writeFileSync(output.replace(/\.json$/,'.png'),Buffer.from(result.image.split(',')[1],'base64'));delete result.image;
  result.baselineRef=ref;result.sources=Object.fromEntries(names.map(n=>[n,hash(sources[n])]));
  result.eventsSha256=hash(fs.readFileSync('public/replays/'+runName+'/events.jsonl'));
  fs.writeFileSync(output,JSON.stringify(result,null,2)+'\n');console.log(JSON.stringify(result));
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
