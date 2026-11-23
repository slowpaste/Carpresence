const {chromium}=require('playwright');
const assert=require('node:assert/strict');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try{
    const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const r=await page.evaluate(async()=>{
      const {MonocularIMUVSLAM}=await import('/js/vslam.js');
      const {surfaceCell}=await import('/js/mapping.js');
      const sample=(paintZ,targetZ,explicitCell=false)=>{
        const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});
        Object.assign(s.mapView,{cx:0,cy:0,spanM:.6,orbitYaw:0,orbitPitch:.8});
        const vm=s.voxelMap;
        vm.forEachOccupied=(x0,y0,x1,y1,cb)=>cb(.025,.025,targetZ,4,false,
          explicitCell?surfaceCell(vm,.025,.025,paintZ):undefined);
        s.colorCloud={renderStamp:'fixed',forEachColoured:(x0,y0,x1,y1,cb)=>cb(.025,.025,paintZ,240,40,20,false)};
        const c=document.createElement('canvas');c.width=600;c.height=600;
        const render=()=>{
          s._render3DOrbitMap(c.getContext('2d'),600,600,{layers:{camColour:true,scan:false}});
          const p=s._project3D(.025,.025,targetZ,s._get3DCameraParams(600,600));
          const value=s._splat.pix[Math.round(p.py)*600+Math.round(p.px)];
          return {r:value&255,g:(value>>>8)&255,b:(value>>>16)&255};
        };
        const before=render();vm.originX+=.05;const shifted=render();
        s.reset();return {before,shifted,cacheReset:s._paintColourCache===null};
      };
      const stored=new MonocularIMUVSLAM().voxelMap;
      stored.addHit(.025,.025,.179999,14);stored.updateDerived();
      let storageAddress=false,roundedIntoNextCell=false;
      stored.forEachOccupied(-1,-1,1,1,(x,y,z,q,floor,cell)=>{
        storageAddress=cell===surfaceCell(stored,.025,.025,.179999);
        roundedIntoNextCell=surfaceCell(stored,x,y,z)!==cell;
      });
      return {storageAddress,roundedIntoNextCell,adjacent:sample(.125,.145),sameCell:sample(.145,.165),roundedBoundary:sample(.179999,.18,true)};
    });
    assert(r.storageAddress&&r.roundedIntoNextCell,'real voxel traversal preserves the stored address despite rounded height');
    const red=p=>p.r>p.b*2;
    for(const k of ['adjacent','sameCell','roundedBoundary'])assert(r[k].cacheReset);
    assert(!red(r.adjacent.before),'paint must not bleed into the adjacent 4 cm height layer');
    for(const k of ['sameCell','roundedBoundary']){
      assert(red(r[k].before),k+' must inherit paint in its actual voxel');
      assert(red(r[k].shifted),k+' cache must follow a rolling-grid origin change');
    }
    console.log('PASS paint uses actual anisotropic voxel cells, rounded addresses and rolling-grid cache',r);
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
