// Profile exact world-point cache construction, outside camera tracking and driving.
const {chromium}=require('playwright'),fs=require('node:fs'),assert=require('node:assert/strict');
const source=fs.readFileSync(require.resolve('../public/js/splat-capture.js'),'utf8').replace(/\r\n/g,'\n');
const marker='points.set([ap.x+lx*ap.c-ly*ap.s,ap.y+lx*ap.s+ly*ap.c,acc.z[i]/w,acc.r[i]/w,acc.g[i]/w,acc.b[i]/w],n);';
const direct='points[n]=ap.x+lx*ap.c-ly*ap.s; points[n+1]=ap.y+lx*ap.s+ly*ap.c;\n      points[n+2]=acc.z[i]/w; points[n+3]=acc.r[i]/w; points[n+4]=acc.g[i]/w; points[n+5]=acc.b[i]/w;';
assert(source.includes(direct),'production must contain direct typed-buffer writes');
const legacy=source.replace(direct,marker);
const {createHash}=require('node:crypto');
const hash=s=>createHash('sha256').update(s).digest('hex');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true});
 try{
  const page=await browser.newPage();
  await page.route('**/js/splat-capture-candidate.js',r=>r.fulfill({contentType:'application/javascript',body:source}));
  await page.route('**/js/splat-capture-legacy.js',r=>r.fulfill({contentType:'application/javascript',body:legacy}));
  await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const result=await page.evaluate(async()=>{
   const {SplatCapture:Baseline}=await import('/js/splat-capture-legacy.js');
   const {SplatCapture:Candidate}=await import('/js/splat-capture-candidate.js');
   const percentile=(v,q)=>v.slice().sort((a,b)=>a-b)[Math.floor((v.length-1)*q)];
   const rows=[];
   for(const count of [5000,50000,200000]){
    const captures=[new Baseline(),new Candidate()];
    for(const c of captures){
     const anchors=Array.from({length:32},(_,i)=>({pose:{x:i*.001,y:-i*.001,theta:i*.03}}));
     c._anchors=anchors;c._kfArr=anchors;
     for(let i=0;i<count;i++)c.points.add(i%32,(i%500)*.02-5,Math.floor(i/500)*.02-4,(i%7)*.04,i%256,(i*3)%256,(i*7)%256,i%5===0?.2:1);
    }
    const a=captures[0]._worldPoints(.4),b=captures[1]._worldPoints(.4);
    if(a.length!==b.length||!a.every((v,i)=>Object.is(v,b[i])))throw Error('point data changed');
    const samples=[[],[]];
    for(let round=0;round<36;round++)for(const j of round%2?[1,0]:[0,1]){
     const c=captures[j];c.points.version++;const t=performance.now();c._worldPoints(.4);const elapsed=performance.now()-t;
     if(round>=6)samples[j].push(elapsed);
    }
    rows.push({stored:count,shown:a.length/6,exact:true,baseline:{medianMs:percentile(samples[0],.5),p95Ms:percentile(samples[0],.95)},candidate:{medianMs:percentile(samples[1],.5),p95Ms:percentile(samples[1],.95)}});
   }
   return rows;
  });
  const report={sourceSha256:hash(source),legacyModuleSha256:hash(legacy),testSha256:hash(fs.readFileSync(__filename)),rows:result};
  fs.mkdirSync('runs',{recursive:true});fs.writeFileSync('runs/paint-cache-profile.json',JSON.stringify(report,null,2));console.log(JSON.stringify(result));
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
