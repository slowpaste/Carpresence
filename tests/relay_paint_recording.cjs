// Actual stdio worker against the committed truck recording, checked against the cockpit painter.
const {spawn}=require('node:child_process'),{once}=require('node:events');
const fs=require('node:fs'),path=require('node:path'),readline=require('node:readline');
const crypto=require('node:crypto'),assert=require('node:assert/strict'),{chromium}=require('playwright');
const run=process.argv[3]||'run-20261123-213717';assert(/^[\w-]+$/.test(run));
const root=path.resolve('public/replays',run),base=process.argv[2]||'http://127.0.0.1:18081';
const sha=data=>crypto.createHash('sha256').update(data).digest('hex');
(async()=>{
 const events=fs.readFileSync(path.join(root,'events.jsonl'),'utf8').trim().split('\n').map(JSON.parse);
 const sources=Object.fromEntries(['public/js/relay-painter.js','public/js/paint-packet.js','public/js/live-colour.js',
  'public/js/splat-capture.js','public/js/camera-model.js','public/js/brain-link.js','public/js/vslam.js','relay/paint-worker.cjs']
  .map(file=>[file,sha(fs.readFileSync(file))]));
 const packetModule=await import('data:text/javascript;base64,'+fs.readFileSync('public/js/paint-packet.js').toString('base64'));
 const child=spawn(process.execPath,['relay/paint-worker.cjs'],{env:{...process.env,PAINT_BROWSER_CHANNEL:'chrome'},stdio:['pipe','pipe','pipe'],windowsHide:true});
 let errors='',pending=null,readyResolve,readyReject;
 const ready=new Promise((resolve,reject)=>{readyResolve=resolve;readyReject=reject;});
 const lines=readline.createInterface({input:child.stdout});
 lines.on('line',line=>{try{const msg=JSON.parse(line);if(msg.ready)readyResolve();else if(pending&&msg.id===pending.id){pending.resolve(msg);pending=null;}}catch(e){readyReject(e);pending?.reject(e);}});
 child.stderr.on('data',b=>{errors=(errors+b).slice(-5000);});
 child.on('error',e=>{readyReject(e);pending?.reject(e);});
 child.on('exit',code=>{if(code!==0){const e=Error(`Worker exited ${code}: ${errors}`);readyReject(e);pending?.reject(e);}});
 const timeout=setTimeout(()=>{const e=Error('Recording worker timed out');readyReject(e);pending?.reject(e);child.kill();},120000);
 let browser,final;
 try{
  await ready;let id=0;
  const request=(batch,snapshot=false)=>new Promise((resolve,reject)=>{
   const requestId=++id;pending={id:requestId,resolve,reject};child.stdin.write(JSON.stringify({id:requestId,events:batch,snapshot})+'\n',e=>{if(e)reject(e);});
  });
  let batch=[],seq=0;
  for(const e of events){
   if(e.m?.type==='brain_state'||e.m?.type==='brain_event')batch.push({kind:'text',now:e.t,message:e.m});
   else if(e.k==='frame'){
    const file=path.resolve(root,e.f);assert(file.startsWith(root+path.sep));
    batch.push({kind:'binary',now:e.t,data:fs.readFileSync(file).toString('base64'),
      recordedStamp:Number.isFinite(e.ts)?{seq:++seq,sensorMs:e.ts*1000,exposure:true}:null});
   }else batch.push({kind:'tick',now:e.t});
   if(batch.length>=128){await request(batch);batch=[];}
  }
  batch.push({kind:'tick',now:events.at(-1).t+1000});final=await request(batch,true);
  const packet=packetModule.decodePaintPacket(Buffer.from(final.packet,'base64'));
  browser=await chromium.launch({channel:'chrome',headless:true});const page=await browser.newPage();await page.goto(base+'/brain.html');
  const reference=await page.evaluate(async run=>{
   const {MonocularIMUVSLAM}=await import('/js/vslam.js'),{SplatCapture}=await import('/js/splat-capture.js');
   const {LiveColourFeed}=await import('/js/live-colour.js'),{makeReplica,applyBrainState}=await import('/js/brain-link.js');
   const {normalizeCameraCal,setCameraCalOverride}=await import('/js/camera-model.js');
   const {encodePaintPacket,decodePaintPacket}=await import('/js/paint-packet.js');
   const events=(await(await fetch(`/replays/${run}/events.jsonl`)).text()).trim().split('\n').map(JSON.parse);
   const capture=new SplatCapture(),feed=new LiveColourFeed(capture);let v=new MonocularIMUVSLAM();makeReplica(v);
   let calKey=null,lastState=null,seq=0;
   for(const e of events){
    if(e.m?.type==='brain_state'){
     const d=e.m.data;if(lastState&&d.mapFrame!==lastState.mapFrame){v=new MonocularIMUVSLAM();makeReplica(v);}
     const cal=normalizeCameraCal(d.cameraCalibration),key=JSON.stringify(cal);
     if(key!==calKey){setCameraCalOverride(cal);capture.clear();feed.reset();calKey=key;}
     feed.onState(e.t,d);applyBrainState(v,d);lastState=d;
    }else if(e.m?.type==='brain_event'){
     if(e.m.event==='rollover')feed.onRollover();
     else if(['mapCleared','stitched'].includes(e.m.event)){capture.clear();feed.reset();lastState=null;v=new MonocularIMUVSLAM();makeReplica(v);}
    }else if(e.k==='frame'){
     const bitmap=await createImageBitmap(await(await fetch(`/replays/${run}/${e.f}`)).blob());
     try{feed.onFrame(e.t,bitmap,Number.isFinite(e.ts)?{seq:++seq,sensorMs:e.ts*1000,exposure:true}:null);}finally{bitmap.close();}
    }
    feed.tick(e.t,v);
   }
   feed.tick(events.at(-1).t+1000,v);
   const points=decodePaintPacket(encodePaintPacket({stream:'reference',seq:1,mapFrame:lastState.mapFrame,mapRevision:lastState.mapRevision||0},capture._worldPoints(.4))).points;
   const digest=await crypto.subtle.digest('SHA-256',points);
   return{feed:feed.stats,capture:capture.stats,points:capture.points.n,hash:[...new Uint8Array(digest)].map(v=>v.toString(16).padStart(2,'0')).join('')};
  },run);
  assert.deepEqual(final.feed,reference.feed);assert.deepEqual(final.capture,reference.capture);
  assert.equal(final.points,reference.points);assert.equal(sha(Buffer.from(packet.points.buffer)),reference.hash,'packed coordinates/colors match cockpit');
  assert(final.feed.exposureMatched>0&&final.capture.colouredHits>0);assert(final.hist<=80&&final.scans<=64&&final.frames<=16);
  for(const [file,digest] of Object.entries(sources))assert.equal(sha(fs.readFileSync(file)),digest,'sources changed during replay');
  const result={run,sources,browser:browser.version(),eventSha256:sha(fs.readFileSync(path.join(root,'events.jsonl'))),worker:{...final,packet:undefined},
    packetBytes:Buffer.from(final.packet,'base64').length,pointSha256:reference.hash,reference};
  fs.writeFileSync('runs/relay-paint-recording.json',JSON.stringify(result,null,2)+'\n');
  console.log('PASS isolated worker matches cockpit exposure counts, painted hits and packed point/RGB digest',JSON.stringify(result));
 }finally{
  if(browser)await browser.close();clearTimeout(timeout);child.stdin.end();
  if(child.exitCode===null){const exited=once(child,'exit'),kill=setTimeout(()=>child.kill(),5000);await exited;clearTimeout(kill);}
  lines.close();
 }
})().catch(e=>{console.error(e);process.exitCode=1;});
