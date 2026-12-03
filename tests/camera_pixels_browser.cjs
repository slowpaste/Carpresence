// Canvas is the independent resize implementation: projected fiducials must stay centred.
const assert=require('node:assert/strict');
const {chromium}=require('playwright');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try {
    const page=await browser.newPage();
    await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const results=await page.evaluate(async()=>{
      const {forFrame}=await import('/js/camera-model.js');
      const cal={w:640,h:400,K:{fx:500,fy:510,cx:321,cy:198},dist:{}};
      const source=document.createElement('canvas'),out=document.createElement('canvas');
      source.width=640;source.height=400;
      const ctx=source.getContext('2d'),target=out.getContext('2d',{willReadFrequently:true}),results=[];
      for(const [x,y] of [[-.2,-.1],[.1,.15],[.3,-.2]]) {
        const u=cal.K.cx+cal.K.fx*x,v=cal.K.cy+cal.K.fy*y;
        ctx.clearRect(0,0,640,400);ctx.fillStyle='white';
        ctx.beginPath();ctx.arc(u+.5,v+.5,20,0,2*Math.PI);ctx.fill();
        for(const [w,h] of [[160,120],[320,200],[853,533]]) {
          out.width=w;out.height=h;target.drawImage(source,0,0,w,h);
          const pixels=target.getImageData(0,0,w,h).data;
          let sum=0,ux=0,vy=0;
          for(let j=0;j<h;j++)for(let i=0;i<w;i++) {
            const a=pixels[(j*w+i)*4+3];sum+=a;ux+=i*a;vy+=j*a;
          }
          const k=forFrame(cal,w,h),actual=[ux/sum,vy/sum];
          results.push({w,h,error:Math.hypot(actual[0]-(k.cx+k.fx*x),actual[1]-(k.cy+k.fy*y)),
            legacyError:Math.hypot(actual[0]-u*w/640,actual[1]-v*h/400)});
        }
      }
      return results;
    });
    assert(results.every(r=>r.error<.1),JSON.stringify(results));
    assert(results.filter(r=>r.w===160).every(r=>r.legacyError>.4),'control must expose old corner scaling');
    console.log('PASS actual Canvas fiducial resizing',JSON.stringify(results));
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
