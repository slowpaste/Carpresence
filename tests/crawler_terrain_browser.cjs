const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader']});
 try {
  const page=await browser.newPage();await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
  const result=await page.evaluate(async()=>{
   const {SyntheticSCX30World}=await import('/js/sim-world.js');
   const {traceTerrain}=await import('/js/sim-terrain.js');
   const sim=new SyntheticSCX30World();sim.sensorGeometry='mesh';
   if(!await sim.initPhysics())throw Error(sim.physicsError);
   const rows=[];
   for(const [id,x,y,end,duty] of [
    ['rug',-.9,-1.25,-.55,.5],['thick-rug',-1.3,2.1,3.12,.5],
    ['threshold',-.95,1.65,2.3,.5],['ramp',-1.4,3.02,4.4,.5]]) {
    sim.reset();Object.assign(sim.vehicle,{x,y,theta:Math.PI/2});
    for(let i=0;i<50;i++)sim.step(1500,1500,.02,{crawlMode:true});
    let peakZ=0,pitch=0,roll=0,belly=0,frontSideContacts=0;
    for(let i=0;i<600&&sim.vehicle.y<end;i++) {
     sim.step(1500+duty*500,1500,.02,{crawlMode:true});
     const v=sim.vehicle;peakZ=Math.max(peakZ,v.z);pitch=Math.max(pitch,Math.abs(v.pitch));roll=Math.max(roll,Math.abs(v.roll));belly+=+v.bellyContact;
     const contacts=sim.physics.data.contact;
     for(let k=0;k<sim.physics.data.ncon;k++) {
      const q=contacts.get(k),names=[sim.physics._geomName(q.geom1),sim.physics._geomName(q.geom2)];
      if(names.some(n=>n==='wheelFL'||n==='wheelFR')&&names.some(n=>n?.startsWith('fixture-'))&&Math.abs(q.frame[2])<.7)frontSideContacts++;
      q.delete?.();
     }contacts.delete?.();
    }
    rows.push({id,crossed:sim.vehicle.y>=end,endY:sim.vehicle.y,peakZ,pitchDeg:pitch*180/Math.PI,rollDeg:roll*180/Math.PI,belly,frontSideContacts});
   }
   // Sharp faces and slopes must be visible at their physical height to sensors.
   const geometry=sim.terrainFixtures.map(p=>{
    const x=(p.x0+p.x1)/2,y=(p.y0+p.y1)/2;
    const hit=sim._traceSensorMesh([x,y,.3],[0,0,-1],1,.001);
    const cpu=traceTerrain(sim.terrainFixtures,[x,y,.3],[0,0,-1],1,.001);
    return {id:p.id,expected:(p.h0+p.h1)/2,height:hit?.distance!=null?.3-hit.distance:null,
      cpuHeight:cpu?.distance!=null?.3-cpu.distance:null,ground:sim.getGroundElevation(x,y)};
   });
   return {rows,geometry};
  });
  fs.writeFileSync('runs/crawler-terrain-physics.json',JSON.stringify(result,null,2));console.log(JSON.stringify(result));
  for(const r of result.rows){assert(r.crossed,r.id+' must cross');assert(r.rollDeg<30,r.id+' must stay upright');}
  assert(result.rows.find(r=>r.id==='thick-rug').frontSideContacts>0,'front cylinder must contact the vertical rug edge');
  for(const r of result.geometry){assert(Math.abs(r.height-r.expected)<.001,r.id+' sensor geometry');assert(Math.abs(r.cpuHeight-r.expected)<.001,r.id+' CPU sensor geometry');assert(Math.abs(r.ground-r.expected)<.001,r.id+' ground geometry');}
 } finally {await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
