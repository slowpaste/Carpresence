const assert=require('node:assert/strict');
(async()=>{
 const {drawTofZoneOverlay}=await import('../public/js/tof-overlay.js');
 const radii=[],centres=[],ctx={save(){},restore(){},beginPath(){},fill(){},stroke(){},
   arc(x,y,r){centres.push([x,y]);radii.push(r);},fillText(){throw Error('ToF overlay must not draw distance text');}};
 const zones=[.1,.3,.8,2.4].map((distM,i)=>({uNorm:(i+.5)/4,vNorm:.5,wNorm:.12,hNorm:.2,distM,isObstacle:i<2}));
 const before=JSON.stringify(zones);drawTofZoneOverlay(ctx,zones,0,0,640,400);
 assert.equal(radii.length,4);for(let i=1;i<radii.length;i++)assert(radii[i]<radii[i-1]);
 assert(radii[0]>radii[3]*3);assert.equal(JSON.stringify(zones),before);
 assert.deepEqual(centres,[[80,200],[240,200],[400,200],[560,200]]);
 drawTofZoneOverlay(ctx,[{...zones[0],distM:NaN}],0,0,640,400);assert.equal(radii.length,4);
 console.log('PASS ToF overlay uses near-large/far-small circles without text or geometry mutation',JSON.stringify(radii));
})().catch(e=>{console.error(e);process.exitCode=1;});
