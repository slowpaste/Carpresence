// Test-only image-space confidence. No labels, geometry oracle or inferred points.
import {sampleColour} from '../public/js/paint-depth.js';

export function imageColourConfidence(img,u,v) {
 const radius=2*img.w/240;
 if(u<radius+1||v<radius+1||u>=img.w-radius-2||v>=img.h-radius-2)return 1;
 const center=sampleColour(img,u,v);
 let sum=0;
 for(const [dx,dy] of [[-1,0],[1,0],[0,-1],[0,1],[-1,-1],[1,-1],[-1,1],[1,1]]){
  const c=sampleColour(img,u+dx*radius,v+dy*radius);
  sum+=Math.max(...c.map((value,k)=>Math.abs(value-center[k])))**2;
 }
 return Math.max(.05,1/(1+sum/(8*25**2)));
}

export function installImageColourConfidence(capture,{distortToPixel}) {
 const colourAt=capture._colourAt.bind(capture);
 capture._colourAt=(wx,wy,wz,cam,K,img,vslam,stop)=>{
  const color=colourAt(wx,wy,wz,cam,K,img,vslam,stop);
  if(!color)return color;
  const d=[wx-cam.C[0],wy-cam.C[1],wz-cam.C[2]],dot=a=>a.reduce((s,v,k)=>s+v*d[k],0);
  const z=dot(cam.fwd),[u,v]=distortToPixel(dot(cam.right)/z,dot(cam.down)/z,K);
  const quality=imageColourConfidence(img,u,v);
  capture.stats.confidenceSamples=(capture.stats.confidenceSamples||0)+1;
  capture.stats.confidenceSum=(capture.stats.confidenceSum||0)+quality;
  color[3]*=quality;
  return color;
 };
}
