// Translation invariance of live measured painting, rolling-grid render and PLY export.
const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{const browser=await chromium.launch({channel:'chrome',headless:true});try{
 const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
 const r=await page.evaluate(async()=>{
  const {MonocularIMUVSLAM}=await import('/js/vslam.js');
  const {SplatCapture,cameraPose}=await import('/js/splat-capture.js');
  const {LiveColourFeed}=await import('/js/live-colour.js');
  const frame=document.createElement('canvas');frame.width=240;frame.height=150;
  const ctx=frame.getContext('2d');ctx.fillStyle='#e03020';ctx.fillRect(0,0,240,150);
  const rows=[];
  for(const [x,y] of [[0,0],[25,0],[-25,0],[0,25],[0,-25],[32,-32]]){
   const s=new MonocularIMUVSLAM();s.reset({x,y,theta:0});
   s.gridOriginX=x;s.gridOriginY=y;s.voxelMap.originX=x;s.voxelMap.originY=y;
   s.mapView.cx=x;s.mapView.cy=y;s.mapView.spanM=3;
   const c=new SplatCapture(),feed=new LiveColourFeed(c),cam=cameraPose(s.pose,s.attitude),p=cam.C.map((v,i)=>v+.8*cam.fwd[i]);
   const state=(t,paintScans=[])=>({pose:{x,y,z:0,theta:0},attitude:{pitch:0,roll:0},sensorTimeMs:1000+t,mapFrame:'extent',mapRevision:0,loopClosureCount:0,paintScans});
   feed.onState(0,state(0));feed.onState(100,state(100,[{seq:1,sensorTimeMs:1050,ageMs:50,points:[...p,0,2]}]));
   feed.onFrame(50,frame,{seq:1,sensorMs:1050,exposure:true});feed.tick(1000,s);
   const values=Array.from(c._worldPoints(.4)),list=c._pointList();let visible=0;
   c.forEachColoured(x-2,y-2,x+2,y+2,()=>visible++);
   const ply=c.buildMeta().find(f=>f.name==='points3D.ply').data;
   const end=new TextDecoder().decode(ply).indexOf('end_header\n')+'end_header\n'.length;
   const header=new TextDecoder().decode(ply.subarray(0,end));
   const exported=list.length?Array.from({length:3},(_,i)=>new DataView(ply.buffer,ply.byteOffset+end,ply.byteLength-end).getFloat32(i*4,true)):[];
   s.colorCloud=c;const out=document.createElement('canvas');out.width=600;out.height=450;
   s._render3DOrbitMap(out.getContext('2d'),600,450,{layers:{camColour:true,scan:false}});
   const depthPixels=s._splat.zbuf.reduce((n,z)=>n+Number(z<1e8),0);
   rows.push({x,y,points:c.points.n,visible,values,expected:p,headerHasVertex:header.includes('element vertex 1\n'),exported,depthPixels});
  }
  return rows;
 });
 console.log(JSON.stringify(r));
 for(const row of r){assert.equal(row.points,1,'live paint must retain the same measured point away from world origin');assert.equal(row.visible,1);assert(row.headerHasVertex&&row.depthPixels>0);
  for(let k=0;k<3;k++){assert(Math.abs(row.values[k]-row.expected[k])<3e-6);assert.equal(row.exported[k],row.values[k]);}
  assert.deepEqual(row.values.slice(3),[224,48,32]);
 }
 console.log('PASS live paint beyond packed coordinate limits, translated render and world-space PLY');
 }finally{await browser.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
