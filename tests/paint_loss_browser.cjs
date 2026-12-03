const assert=require('node:assert/strict');
const {chromium}=require('playwright');
const fs=require('node:fs');
const path=require('node:path');
(async()=>{
  const browser=await chromium.launch({channel:'chrome',headless:true});
  try {
    const page=await browser.newPage();
    const legacyWrites=process.argv.includes('--legacy-loss-writes');
    if(legacyWrites){
      let source=fs.readFileSync(path.join(__dirname,'../public/js/vslam.js'),'utf8');
      for(const [before,after] of [
        ['if (lost) vm.defaultGround = previousGround;',''],
        ['if (!lost && hit && cls[i] === CLS_FLOOR','if (hit && cls[i] === CLS_FLOOR'],
        ['if (trustedFootprint) this._applyFootprint(this.pose.x','this._applyFootprint(this.pose.x'],
      ]){assert(source.includes(before));source=source.replace(before,after);}
      await page.route('**/js/vslam.js',route=>route.fulfill({contentType:'application/javascript',body:source}));
    }
    await page.goto((process.argv[2]||'http://127.0.0.1:18081')+'/brain.html');
    const r=await page.evaluate(async()=>{
      const {MonocularIMUVSLAM}=await import('/js/vslam.js');
      const {SplatCapture,cameraPose}=await import('/js/splat-capture.js');
      const {LiveColourFeed}=await import('/js/live-colour.js');
      const {brainStateSnapshot,applyBrainState}=await import('/js/brain-link.js');
      const loss=new MonocularIMUVSLAM();
      loss.sensorConfig.d500Lidar360=true;loss._matchFailStreak=10;loss._clockS=0;
      const ray=[{relAngle:0,distM:1,hit:true}];
      loss.lastD500Scan=ray;
      loss._updateRangeMapping(.1,null,null,ray,0,0);const declared=loss.mapLost;
      loss._clockS=10;loss._updateRangeMapping(.1,null,null,ray,0,0);
      const persisted=loss.mapLost;
      loss._matchFailStreak=0;loss._updateRangeMapping(.1,null,null,ray,0,0);
      const recovered=!loss.mapLost;
      const frozen=new MonocularIMUVSLAM();
      frozen.sensorConfig.d500Lidar360=true;frozen.lastD500Scan=ray;frozen._matchFailStreak=10;
      frozen.tofAssistEnabled=true;
      frozen.voxelMap.addHit(0,0,.075,120);frozen.voxelMap.updateDerived();
      const vm=frozen.voxelMap,loBefore=vm.lo.slice(),groundBefore=vm.groundZ.slice();
      const versionBefore=vm.version,defaultBefore=vm.defaultGround;
      frozen.pose.z=.01;
      frozen._updateRangeMapping(.1,[{row:7,col:3,distM:.2},{row:2,col:3,distM:.35}],null,ray,0,0);
      const noLostWrites=frozen.mapLost&&frozen._frontRangeHits.size===0&&vm.version===versionBefore&&vm.defaultGround===defaultBefore&&
        loBefore.every((v,i)=>v===vm.lo[i])&&groundBefore.every((v,i)=>Object.is(v,vm.groundZ[i]));
      const s=new MonocularIMUVSLAM();s.reset({x:0,y:0,theta:0});
      const c=new SplatCapture(),canvas=document.createElement('canvas');canvas.width=240;canvas.height=150;
      const ctx=canvas.getContext('2d');ctx.fillStyle='#ff0000';ctx.fillRect(0,0,240,150);
      const cam=cameraPose(s.pose,s.attitude),p=cam.C.map((x,i)=>x+cam.fwd[i]);
      s.lastScanWorld=[...p,0,2];c.update(canvas,s,{t:0,frameId:1});
      const trusted=c.points.n;
      s.lastScanWorld=[...p.map((x,i)=>x+(i===0?.2:0)),0,2];
      c.update(canvas,s,{t:.03,frameId:1});const pending=c._pending.length;
      s.mapLost=true;c.update(null,s,{t:.05,frameId:2});
      const local={trusted,pending,after:c.points.n,queued:c._pending.length,lost:c.stats.lostFrames};
      const replica=new MonocularIMUVSLAM();applyBrainState(replica,brainStateSnapshot(s));
      const published=replica.mapLost;
      s.reset({x:0,y:0,theta:0});const reset=!s.mapLost;
      const calls=[];let clears=0;
      const feed=new LiveColourFeed({clear:()=>clears++,update:(frame,v,opts)=>calls.push({id:opts.frameId,points:v.lastScanWorld.length})});
      const state=(time,lost=false,scans=[])=>({pose:{x:0,y:0,z:0,theta:0},attitude:{pitch:0,roll:0},sensorTimeMs:time,
        mapLost:lost,mapRevision:0,loopClosureCount:0,paintScans:scans});
      feed.onState(0,state(0));feed.onState(100,state(100));
      feed.onFrame(50,canvas,{seq:1,sensorMs:50,exposure:true});
      feed.onState(200,state(200,true,[{seq:1,sensorTimeMs:200,ageMs:0,points:[...p,0,2]}]));
      feed.onFrame(250,canvas,{seq:2,sensorMs:250,exposure:true});feed.tick(1500,replica);
      const paused={frames:feed.frames.length,scans:feed.scans.length,history:feed.hist.length,calls:calls.length};
      feed.onState(1600,state(1600));
      feed.onState(1700,state(1700,false,[{seq:2,sensorTimeMs:1650,ageMs:50,points:[...p,0,2]}]));
      feed.onFrame(1650,canvas,{seq:3,sensorMs:1650,exposure:true});feed.tick(2600,replica);
      return {declared,persisted,recovered,noLostWrites,local,published,reset,paused,calls,clears,resumed:!feed.paused};
    });
    assert.equal(r.noLostWrites,!legacyWrites,'loss freeze must block writes that the legacy control permits');
    assert(r.declared&&r.persisted&&r.recovered,'loss cannot expire without successful matching/reset');
    assert(r.local.trusted>0&&r.local.pending>0);assert.equal(r.local.after,r.local.trusted);
    assert.equal(r.local.queued,0);assert.equal(r.local.lost,1);assert(r.published&&r.reset);
    assert.deepEqual(r.paused,{frames:0,scans:0,history:0,calls:0});
    assert.equal(r.clears,0,'keep established trustworthy colours');
    assert.equal(r.calls.length,1);assert.equal(r.calls[0].id,'3:1650');assert.equal(r.calls[0].points,5);assert(r.resumed);
    console.log('PASS loss write freeze/control, pending-frame discard, trusted history and fresh recovery',{legacyWrites,...r});
  }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
