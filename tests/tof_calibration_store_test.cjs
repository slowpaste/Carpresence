const assert=require('node:assert/strict');
(async()=>{
  const {pathToFileURL}=require('node:url'),path=require('node:path');
  const {loadTofCalibration,saveTofCalibration}=await import(pathToFileURL(path.resolve(__dirname,'../public/js/tof-calibration-store.js')));
  const memory=new Map(),storage={getItem:k=>memory.get(k)||null,setItem:(k,v)=>memory.set(k,v)};
  const key='carpresence.tof8Cal.phone.v1';
  assert.equal(loadTofCalibration(storage),null);
  storage.setItem(key,JSON.stringify({yawDeg:1,pitchDeg:-6.9,offsetMm:9,fovDeg:60,autoFov:false}));
  const migrated=loadTofCalibration(storage);
  assert(Math.abs(migrated.pitchDeg)<1e-10);assert(Math.abs(migrated.offsetMm)<1e-10);
  assert.equal(migrated.yawDeg,1);assert.equal(migrated.autoFov,false);
  assert.deepEqual(loadTofCalibration(storage),migrated,'migration must apply once');
  const zero={yawDeg:0,pitchDeg:0,offsetMm:0,fovDeg:60,autoFov:false};
  storage.setItem(key,JSON.stringify(zero));assert.deepEqual(loadTofCalibration(storage),zero,'already-reset unmarked trims stay zero');
  const current={yawDeg:2,pitchDeg:3.5,offsetMm:9,fovDeg:60,autoFov:true};
  saveTofCalibration(current,storage);assert.deepEqual(loadTofCalibration(storage),current);
  console.log('PASS old ToF trims preserve the physical mount and current trims survive reload');
})().catch(e=>{console.error(e);process.exitCode=1;});
