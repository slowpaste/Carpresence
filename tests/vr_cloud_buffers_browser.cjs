// Dense-map CPU profiling and correctness of retained VR geometry buffers.
const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
const {createHash}=require('node:crypto');
const {startServer}=require('./isolated_server.cjs');
(async()=>{
 const server=await startServer();let browser;
 const baselinePath=process.argv[2],baseline=baselinePath&&fs.readFileSync(baselinePath,'utf8');
 try{
  browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
  const page=await browser.newPage();
  if(baseline)await page.route('**/js/vr-cloud-baseline.js',r=>r.fulfill({contentType:'application/javascript',body:baseline}));
  await page.goto(server.url+'/vr.html?test=1');
  const result=await page.evaluate(async paired=>{
   const {PointCloud}=await import('/js/vr-cloud.js'),{MonocularIMUVSLAM}=await import('/js/vslam.js');
   const {surfaceCell}=await import('/js/mapping.js'),s=new MonocularIMUVSLAM(),vm=s.voxelMap;
   const Baseline=paired?(await import('/js/vr-cloud-baseline.js')).PointCloud:null;
   const clouds=Baseline?[new Baseline(),new PointCloud()]:[new PointCloud()],rows=[];
   let points=[];
   vm.forEachOccupied=(a,b,c,d,fn)=>{for(const p of points)fn(p.x,p.y,p.z,1,false,surfaceCell(vm,p.x,p.y,p.z));};
   const colours={forEachColoured(a,b,c,d,fn){for(const p of points)fn(p.x,p.y,p.z,220,100,50);}};
   const used=(c,name)=>c.points.geometry.getAttribute(name).array.subarray(0,(c.n-c.nFloor)*(name==='aScale'?1:3));
   const equal=(a,b)=>a.length===b.length&&a.every((v,i)=>Object.is(v,b[i]));
   for(const count of [5000,50000,200000]){
    points=Array.from({length:count},(_,i)=>({x:(i%100)*.05-2.5,y:(Math.floor(i/100)%100)*.05-2.5,z:Math.floor(i/10000)*.04}));
    for(const c of clouds)c.rebuild(s,{floor:false,colours});
    if(paired){
     for(const name of ['position','aColor','aScale'])if(!equal(used(clouds[0],name),used(clouds[1],name)))throw Error('rendered '+name+' changed');
     for(const name of ['n','nVox','nFloor','coloured','directPaint','bounds'])if(JSON.stringify(clouds[0][name])!==JSON.stringify(clouds[1][name]))throw Error(name+' changed');
    }
    const candidate=clouds.at(-1),geometry=candidate.points.geometry,attr=geometry.getAttribute('position');
    const samples=clouds.map(()=>[]);
    for(let round=0;round<24;round++){
     const order=clouds.map((c,i)=>i);if(round%2)order.reverse();
     for(const i of order){const t=performance.now();clouds[i].rebuild(s,{floor:false,colours});if(round>=4)samples[i].push(performance.now()-t);}
    }
    if(candidate.points.geometry!==geometry||geometry.getAttribute('position')!==attr)throw Error('stable map replaced GPU attributes');
    if(geometry.drawRange.count!==candidate.n||candidate.pos.length!==candidate.n*3)throw Error('draw count mismatch');
    rows.push({count,rendered:candidate.n,exact:paired,profiles:samples.map(v=>{v.sort((a,b)=>a-b);return{medianMs:v[9],p95Ms:v[18]};})});
   }
   const c=clouds.at(-1),largeCapacity=c.points.geometry.getAttribute('position').count;
   points=[];c.rebuild(s,{floor:false,colours});
   const reset={n:c.n,draw:c.points.geometry.drawRange.count,capacity:c.points.geometry.getAttribute('position').count,largeCapacity};
   points=[{x:.25,y:-.1,z:.12}];c.rebuild(s,{floor:false,colours});
   const regrow={n:c.n,draw:c.points.geometry.drawRange.count,positions:Array.from(c.pos),rgb:Array.from(used(c,'aColor'))};
   return{rows,reset,regrow};
  },!!baseline);
  assert.equal(result.reset.n,0);assert.equal(result.reset.draw,0);assert(result.reset.capacity<=1024);
  assert.equal(result.regrow.n,2);assert.equal(result.regrow.draw,2);
  assert.deepEqual(result.regrow.positions,[.25,Math.fround(-.1),Math.fround(.12),.25,Math.fround(-.1),Math.fround(.12)]);
  assert.deepEqual(result.regrow.rgb,[...Array(2)].flatMap(()=>[Math.fround(220/255),Math.fround(100/255),Math.fround(50/255)]));
  const hash=s=>createHash('sha256').update(s).digest('hex');
  result.sourceSha256=hash(fs.readFileSync('public/js/vr-cloud.js'));result.baselineSha256=baseline?hash(baseline):null;
  fs.mkdirSync('runs',{recursive:true});fs.writeFileSync('runs/vr-cloud-buffers.json',JSON.stringify(result,null,2));
  console.log('PASS retained VR buffers, reset reclamation and exact regrowth',JSON.stringify(result));
 }finally{await browser?.close();await server.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
