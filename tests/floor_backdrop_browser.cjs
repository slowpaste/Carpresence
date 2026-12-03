const {chromium}=require('playwright');
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path');
(async()=>{
 const legacy=process.argv.includes('--legacy-floor-occlusion');
 const browser=await chromium.launch({channel:'chrome',headless:true});
 try {
  const page=await browser.newPage();
  if(legacy){
   const source=fs.readFileSync(path.join(__dirname,'../public/js/vslam.js'),'utf8');
   const marker='zbuf.fill(1e9); // Free-floor backdrop is not measured occluding geometry.';
   assert(source.includes(marker),'legacy control must intercept the actual backdrop depth reset');
   await page.route('**/js/vslam.js',r=>r.fulfill({contentType:'application/javascript',body:source.replace(marker,'// Legacy: free-floor hint remains in the measured depth buffer.')}));
  }
  await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const r=await page.evaluate(async()=>{
   const {MonocularIMUVSLAM}=await import('/js/vslam.js');
   const render=(ground,point=true,obstacle=false)=>{
    const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});
    Object.assign(s.mapView,{cx:.25,cy:0,spanM:.6,orbitYaw:0,orbitPitch:.8});
    s.voxelMap.logOdds2D.fill(-1);s.voxelMap.groundZ.fill(ground);
    const p=[.225,.025,0],cam=s._get3DCameraParams(600,600);
    s.voxelMap.forEachOccupied=(x0,y0,x1,y1,cb)=>{
     if(obstacle)cb(p[0],p[1]-.1*cam.cosP,p[2]+.1*cam.sinP,4,false);
    };
    if(point)s.colorCloud={renderStamp:'fixed',forEachColoured:(x0,y0,x1,y1,cb)=>cb(...p,240,20,20,false)};
    const c=document.createElement('canvas');c.width=c.height=600;
    s._render3DOrbitMap(c.getContext('2d'),600,600,{layers:{camColour:point,scan:false}});
    const q=s._project3D(...p,cam),value=s._splat.pix[Math.round(q.py)*600+Math.round(q.px)];
    const rgb=[value&255,(value>>>8)&255,(value>>>16)&255];
    return {rgb,red:rgb[0]>2*rgb[1],pixels:s._splat.pix.reduce((n,v)=>n+Number(v!==0),0),
     depthPixels:s._splat.zbuf.reduce((n,z)=>n+Number(z<1e8),0)};
   };
   return {above:render(.015),below:render(-.02),blocked:render(.015,true,true),background:render(.015,false)};
  });
  assert.equal(r.above.red,!legacy,'estimated free-floor height must not bury a measured color');
  assert(r.below.red,'a color above the backdrop is a positive control in both versions');
  assert(!r.blocked.red,'measured occupied geometry still occludes a farther color');
  assert(r.background.pixels>1000,'the dim navigation backdrop must remain visible');
  assert.equal(r.background.depthPixels===0,!legacy,'depth buffer should describe measured geometry');
  console.log('PASS free-floor backdrop visibility and occupied-geometry occlusion',{legacy,...r});
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
