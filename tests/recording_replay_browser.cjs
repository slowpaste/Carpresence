// Replay an unpacked recording with and without camera evidence in fresh browser contexts.
// Unpack first with tests/replay_run.py; scores measure internal consistency, not ground truth.
const {chromium}=require('playwright');
const fs=require('node:fs'),crypto=require('node:crypto'),assert=require('node:assert/strict');
const base=process.argv[2]||'http://127.0.0.1:18081';
const run=process.argv[3]||'run-20261123-213717';
const output=process.argv[4]||'runs/recording-replay.json';
assert(/^[\w-]+$/.test(run),'recording directory must be a simple name');
const hash=path=>crypto.createHash('sha256').update(fs.readFileSync(path)).digest('hex');
(async()=>{
 const sources=Object.fromEntries(['replay','vslam','visual-frames','vehicle-spec'].map(n=>[n,hash(`public/js/${n}.js`)]));
 const browser=await chromium.launch({channel:'chrome',headless:true});
 const results=[];
 try{
  for(const camera of [true,false]){
   const context=await browser.newContext();
   try{
    const page=await context.newPage();await page.goto(base+'/brain.html');
    const result=await page.evaluate(async({run,camera})=>{
     const {replayRun}=await import('/js/replay.js');
     const response=await fetch(`/replays/${run}/events.jsonl`);
     if(!response.ok)throw Error(`recording fetch: ${response.status}`);
     const events=(await response.text()).trim().split('\n').map(JSON.parse);
     let decoded=0;const started=performance.now();
     const r=await replayRun(events,async path=>{
      const response=await fetch(`/replays/${run}/${path}`);
      if(!response.ok)throw Error(`frame fetch: ${response.status}`);
      decoded++;return createImageBitmap(await response.blob());
     },{camera});
     return{camera,events:events.length,decoded,wallS:(performance.now()-started)/1000,score:r.score,stats:r.stats,pose:r.vslam.pose,trail:r.trail};
    },{run,camera});
    results.push(result);console.log(JSON.stringify({camera,decoded:result.decoded,score:result.score}));
   }finally{await context.close();}
  }
  for(const [name,sha] of Object.entries(sources))assert.equal(hash(`public/js/${name}.js`),sha,'sources changed during replay');
  fs.writeFileSync(output,JSON.stringify({run,sources,results},null,2)+'\n');
 }finally{await browser.close();}
})().catch(error=>{console.error(error);process.exitCode=1;});
