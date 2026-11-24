// Synthetic depth-only threshold/noise diagnostic, without tyre/body contact physics.
const {chromium}=require('playwright'),fs=require('node:fs'),crypto=require('node:crypto'),assert=require('node:assert/strict');
(async()=>{const base=process.argv[2]||'http://127.0.0.1:18081',sources={};
for(const name of ['vslam.js','mapping.js','sim-world.js','vehicle-spec.js','crawler-traversability.js']){const local=fs.readFileSync('public/js/'+name),served=Buffer.from(await(await fetch(base+'/js/'+name)).arrayBuffer());assert(local.equals(served),'served/local source mismatch: '+name);sources[name]=crypto.createHash('sha256').update(local).digest('hex');}
const b=await chromium.launch({channel:'chrome',headless:true});try{const p=await b.newPage();await p.goto(base+'/brain.html');const result=await p.evaluate(async()=>{
 const {MonocularIMUVSLAM}=await import('/js/vslam.js');const {TOF8X8_MOUNT_Z}=await import('/js/sim-world.js');const {LAYOUT}=await import('/js/vehicle-spec.js');
 const cases=[];
 for(const height of [0,.01,.02,.03,.06])for(const noise of [0,.01,.02])for(const groundBias of [0,.01]){
  const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});Object.assign(s.sensorConfig,{d500Lidar360:false,frontTof8x8:true,tof400c3x:false});s.tofAssistEnabled=true;
  // A previously learned ground reference can differ from physical floor.
  s.voxelMap.groundZ.fill(-groundBias);
  const ox=LAYOUT.tof8x8[0],oz=TOF8X8_MOUNT_Z,step=.25;
  const directions=[];for(let row=0;row<8;row++)for(let col=0;col<8;col++){
   const q=s.projectToFZones([{row,col,distM:1}],0,0)[0];directions.push({row,col,dx:q.wx-ox,dz:q.worldZ-oz});
  }
  let seed=12345;const random=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};
  let guardFrames=0,blockedFrames=0,persistentFrames=0,maxGuard=0,bandHits=0,floorHits=0;
  for(let frame=0;frame<60;frame++){
   const zones=directions.map(({row,col,dx,dz})=>{
    let d=2.5;
    if(dz<-.0001){const floor=-oz/dz,top=(height-oz)/dz,side=(step-ox)/dx;
     if(ox+dx*floor<step)d=floor;
     else if(top>0&&ox+dx*top>=step)d=top;
     else if(side>0&&oz+dz*side>=0&&oz+dz*side<=height)d=side;
    }
    // Uniform range noise, fixed seed; the mapper receives only row/col/range.
    return {row,col,distM:d<2?Math.max(.02,d+(random()*2-1)*noise):2.5};
   });
   s._clockS=frame*.2;s._updateRangeMapping(.2,zones,null,null,0,0);
   const guard=s._frontRangeHits.size;if(guard)guardFrames++;maxGuard=Math.max(maxGuard,guard);
   const field=s._refreshNavField();if(Array.from({length:11},(_,i)=>.15+i*.04).some(x=>field.at(x,0)<s._navRequiredClearance()-.012))blockedFrames++;
   let occupied=0;s.voxelMap.forEachOccupied(.1,-.12,.6,.12,(x,y,z,q,floor)=>{if(!floor)occupied++;});if(occupied)persistentFrames++;
   for(let i=0;i<s.lastScanWorld.length;i+=5){if(s.lastScanWorld[i+3]===2)bandHits++;if(s.lastScanWorld[i+3]===1)floorHits++;}
  }
  cases.push({heightMm:height*1000,groundReferenceLowByMm:groundBias*1000,rangeNoisePlusMinusMm:noise*1000,frames:60,guardFrames,blockedFrames,persistentFrames,maxGuard,bandHits,floorHits});
 }return cases;
 });fs.writeFileSync('runs/threshold-noise-diagnostic.json',JSON.stringify({fixture:'analytic-depth-threshold-v1',sources,assumptions:'Stationary depth-only mapping; analytic sharp step, uniform range noise and specified prior ground error. No tyre/body physics or physical crossing truth.',rows:result},null,2));console.log(JSON.stringify(result));}finally{await b.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
