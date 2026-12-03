const assert=require('node:assert/strict');
const {pathToFileURL}=require('node:url');
const path=require('node:path');
(async()=>{
  const {forFrame,simCameraCal,setCameraCalOverride,cornerIntrinsics,undistortImage}=await import(pathToFileURL(path.resolve(__dirname,'../public/js/camera-model.js')));
  const {SplatCapture}=await import(pathToFileURL(path.resolve(__dirname,'../public/js/splat-capture.js')));
  const sim=simCameraCal();
  for(const [w,h] of [[640,400],[160,120],[853,533]]) {
    const k=forFrame(sim,w,h);
    assert(Math.abs(k.cx-(w-1)/2)<1e-10 && Math.abs(k.cy-(h-1)/2)<1e-10,'centred rays remain centred at every size');
    assert.equal(cornerIntrinsics(k).cx,w/2);
  }
  const custom={w:640,h:400,K:{fx:500,fy:510,cx:321,cy:198},dist:{}};
  const small=forFrame(custom,160,120),again=forFrame({w:160,h:120,K:small,dist:{}},640,400);
  for(const key of ['fx','fy','cx','cy']) assert(Math.abs(again[key]-custom.K[key])<1e-10);
  // Independent polynomial distortion on a linear image ramp gives exact bilinear values.
  const w=64,h=48,src={width:w,height:h,data:new Uint8ClampedArray(w*h*4)};
  for(let y=0;y<h;y++) for(let x=0;x<w;x++) src.data.set([3*x,4*y,0,255],(y*w+x)*4);
  const dst={width:w,height:h,data:new Uint8ClampedArray(src.data.length)};
  const k={fx:45,fy:43,cx:27.2,cy:20.3,k1:.25,k2:.03,k3:0,p1:.004,p2:-.003};
  undistortImage(src,dst,k);
  let maxError=0;
  for(let y=2;y<h-2;y++) for(let x=2;x<w-2;x++) {
    const nx=(x-k.cx)/k.fx,ny=(y-k.cy)/k.fy,r=nx*nx+ny*ny,rad=1+k.k1*r+k.k2*r*r;
    const u=k.cx+k.fx*(nx*rad+2*k.p1*nx*ny+k.p2*(r+2*nx*nx));
    const v=k.cy+k.fy*(ny*rad+k.p1*(r+2*ny*ny)+2*k.p2*nx*ny);
    const i=(y*w+x)*4;
    maxError=Math.max(maxError,Math.abs(dst.data[i]-3*Math.max(0,Math.min(w-1,u))),Math.abs(dst.data[i+1]-4*Math.max(0,Math.min(h-1,v))));
  }
  assert(maxError<=.50001,'undistortion must use integer pixel centres');
  undistortImage(src,dst,{...k,k1:0,k2:0,p1:0,p2:0});
  assert.deepEqual(dst.data,src.data,'identity warp must preserve edges');
  // Exercise actual dataset writers, including their binary byte layout.
  setCameraCalOverride({...sim,K:{...sim.K,cx:323.2,cy:195.4}});
  const capture=new SplatCapture();
  capture._anchors=[{pose:{x:0,y:0,theta:0}}];
  capture.keyframes=[{anchor:0,rel:{dx:0,dy:0,dth:0},z:0,pitch:0,roll:0,
    blob:new Blob(['test image']),name:'images/00001.jpg',w:320,h:200}];
  const meta=capture.buildMeta();
  const binary=meta.find(f=>f.name==='sparse/0/cameras.bin').data;
  const view=new DataView(binary.buffer,binary.byteOffset,binary.byteLength);
  const transforms=JSON.parse(new TextDecoder().decode(meta.find(f=>f.name==='transforms.json').data));
  const native=JSON.parse(new TextDecoder().decode(meta.find(f=>f.name==='capture.json').data)).camera.pinhole;
  assert.equal(view.getFloat64(48,true),native.cx+.5);
  assert.equal(view.getFloat64(56,true),native.cy+.5);
  assert.equal(transforms.cx,native.cx+.5);assert.equal(transforms.cy,native.cy+.5);
  setCameraCalOverride(null);
  console.log('PASS pixel-centre resizing, off-centre round trip, independent distortion ramp, image edges and dataset export',{maxError});
})().catch(e=>{console.error(e);process.exitCode=1;});
