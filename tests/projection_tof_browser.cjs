const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{
 const b=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 try{
  const p=await b.newPage({viewport:{width:1440,height:1000}}),errors=[];p.on('pageerror',e=>errors.push(e.message));
  await p.route('**/js/camera-nav.js',async route=>{const response=await route.fetch(),body=await response.text();
   const marker='if (!frame?.src || !frame.pose) return 0;';assert(body.includes(marker));
   await route.fulfill({response,body:body.replace(marker,marker+' window.__PROJECTED_FRAME__=frame;')});
  });
  await p.goto(process.argv[2]||'http://127.0.0.1:18081/');
  await p.waitForFunction(()=>window.__PROJECTED_FRAME__&&window.__SCX30_APP__.vslam.projectedTofZones.length>0);
  const check=()=>p.evaluate(()=>{
   const raw=window.__SCX30_APP__.camNav().frame,shown=window.__PROJECTED_FRAME__;
   const canvas=document.createElement('canvas');canvas.width=raw.sw;canvas.height=raw.sh;
   const ctx=canvas.getContext('2d',{willReadFrequently:true});ctx.drawImage(raw.src,0,0);
   const a=ctx.getImageData(0,0,raw.sw,raw.sh).data;
   ctx.clearRect(0,0,raw.sw,raw.sh);ctx.drawImage(shown.src,0,0);
   const z=ctx.getImageData(0,0,raw.sw,raw.sh).data;let different=0;
   for(let i=0;i<a.length;i+=4)if(a[i]!==z[i]||a[i+1]!==z[i+1]||a[i+2]!==z[i+2])different++;
   return {different,sameSource:shown.src===raw.src};
  });
  const on=await check();assert(!on.sameSource&&on.different>500,JSON.stringify(on));
  await p.screenshot({path:'runs/view-projected-tof.png'});
  await p.locator('#options-menu > summary').click();await p.locator('#layers-menu > summary').click();await p.locator('#chk-tof-overlay').uncheck();
  await p.waitForFunction(()=>window.__PROJECTED_FRAME__.src===window.__SCX30_APP__.camNav().frame.src);
  const off=await check();assert(off.sameSource&&off.different===0,JSON.stringify(off));
  await p.locator('#chk-tof-overlay').check();await p.waitForFunction(()=>window.__PROJECTED_FRAME__.src!==window.__SCX30_APP__.camNav().frame.src);
  assert((await check()).different>500);assert.deepEqual(errors,[]);
  console.log('PASS projected ToF layer on/off; overlay composites separately from raw painting source',JSON.stringify({on,off}));
 }finally{await b.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
