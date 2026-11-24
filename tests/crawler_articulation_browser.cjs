// A climbing chassis is not a new floor plane; retain measured approach support briefly.
const {chromium}=require('playwright'),assert=require('node:assert/strict');
(async()=>{const b=await chromium.launch({channel:'chrome',headless:true});try{
 const p=await b.newPage();await p.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
 const r=await p.evaluate(async()=>{
  const {CrawlerTraversability}=await import('/js/crawler-traversability.js');
  const {MonocularIMUVSLAM}=await import('/js/vslam.js');
  const origin={x:0,y:0,z:0,theta:0};
  const grid=z=>Array.from({length:32},(_,i)=>({x:.15+Math.floor(i/8)*.05,y:(i%8-3.5)*.03,z,row:Math.floor(i/8),col:i%8}));
  const s=new CrawlerTraversability();s.observe(grid(.02),origin,0,0,0,.05);
  const initial=s.expectedContact(origin,0);
  const climbing={...origin,x:.06,z:.01};
  s.observe(grid(.02),climbing,-.20,.15,.2,.05);
  const floorPermitted=s.permits(.225,.025,.02,climbing,-.20,.15,.2,.05);
  const retained=s.expectedContact(climbing,2),expired=!s.expectedContact(climbing,3.1);
  const bounded=!s.expectedContact({...origin,x:.31},2);
  s.observe(grid(.09),origin,0,0,.3,.05);
  const tallBlocks=!s.permits(.225,.025,.09,origin,0,0,.3,.05);
  s.clear();const reset=!s.expectedContact(origin,.4);
  const steering=blocked=>{
   const a=new MonocularIMUVSLAM();a.reset(origin);a.sensorConfig.frontTof8x8=true;
   a._crawlerSupport.observe(grid(.02),origin,0,0,0,.05);a._clockS=0;
   a.goal={x:.4,y:.1};a.autonomyActive=true;a.pose.v=.1;a.attitude.roll=.15;
   const field={at:(x,y)=>blocked&&x>.06&&Math.abs(y)<.01?0:99};
   a._navField=field;a._refreshNavField=()=>field;
   a._setNavPlan({segments:[{dir:1,pts:[0,.1,.2,.3,.4].map(x=>({x,y:x/4,th:.245,k:0}))}]});
   return a.computeAutonomyCommand(.016).steering;
  };
  return {initial,floorPermitted,retained,expired,bounded,tallBlocks,reset,
   straightWhileClimbing:Math.abs(steering(false))<.001,retainObstacleAvoidance:Math.abs(steering(true))>.01};
 });for(const [k,v] of Object.entries(r))assert(v,k);
 console.log('PASS stable approach plane, brief support occlusion, time/travel bounds, tall-obstacle cost and reset',r);
}finally{await b.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
