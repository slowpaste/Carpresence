// Experimental paint-only denoising. Fits measured neighbors; never generates new points.
function fit(points) {
  const n=points.length;
  let x=0,y=0,z=0;
  for(const p of points){x+=p[0];y+=p[1];z+=p[2];}
  x/=n;y/=n;z/=n;
  let xx=0,yy=0,xy=0,xz=0,yz=0;
  for(const p of points){const dx=p[0]-x,dy=p[1]-y,dz=p[2]-z;xx+=dx*dx;yy+=dy*dy;xy+=dx*dy;xz+=dx*dz;yz+=dy*dz;}
  const det=xx*yy-xy*xy;
  if(det<1e-6 || Math.min(xx,yy)<.003)return null;
  const a=(xz*yy-yz*xy)/det,b=(yz*xx-xz*xy)/det;
  if(Math.hypot(a,b)>.2)return null;
  return {height:(px,py)=>z+a*(px-x)+b*(py-y)};
}
export function denoiseMeasuredFloor(packed,sources,groundZ=0) {
  const output=packed.slice(),candidates=[];
  for(let i=0;i<packed.length;i+=3)if(sources[i/3]===2&&Math.abs(packed[i+2]-groundZ)<.025)candidates.push(i);
  if(candidates.length>128)return {points:output,adjusted:0};
  let adjusted=0;
  for(const i of candidates){
    const x=packed[i],y=packed[i+1],z=packed[i+2];
    const neighbors=candidates.filter(j=>j!==i&&Math.hypot(packed[j]-x,packed[j+1]-y)<.35&&Math.abs(packed[j+2]-z)<.025)
      .map(j=>[packed[j],packed[j+1],packed[j+2]]);
    if(neighbors.length<6)continue;
    let plane=fit(neighbors);if(!plane)continue;
    const good=neighbors.filter(p=>Math.abs(p[2]-plane.height(p[0],p[1]))<.012);
    if(good.length<6||good.length<neighbors.length*.85)continue;
    plane=fit(good);if(!plane)continue;
    const rms=Math.sqrt(good.reduce((s,p)=>s+(p[2]-plane.height(p[0],p[1]))**2,0)/good.length);
    const height=plane.height(x,y);
    if(rms>.006||Math.abs(height-z)>.012)continue;
    output[i+2]=height;adjusted++;
  }
  return {points:output,adjusted};
}

/** Test-only interception: change colour projection, keep all raw XYZ/nav inputs. */
export function installMeasuredFloorProjection(capture,{PaintDepth,distortToPixel}) {
  const update=capture.update.bind(capture),colourAt=capture._colourAt.bind(capture);
  let index=0,refined=null,depth=null;
  capture.update=(...args)=>{index=0;refined=null;depth=null;return update(...args);};
  capture._colourAt=(x,y,z,cam,K,img,vslam,stop)=>{
    if(!refined){
      const result=denoiseMeasuredFloor(capture._pending,capture._pendingSources,vslam.pose.z||0);
      refined=result.points;
      capture.stats.denoisedHits=(capture.stats.denoisedHits||0)+result.adjusted;
      depth=new PaintDepth(img.w,img.h);
      for(let i=0;i<refined.length;i+=3){
        const d=[refined[i]-cam.C[0],refined[i+1]-cam.C[1],refined[i+2]-cam.C[2]];
        const dot=v=>d.reduce((s,x,k)=>s+x*v[k],0),zc=dot(cam.fwd);
        if(zc<=.06)continue;
        const [u,v]=distortToPixel(dot(cam.right)/zc,dot(cam.down)/zc,K);depth.add(u,v,zc);
      }
    }
    const projectionZ=refined[index++*3+2];
    if(projectionZ===z)return colourAt(x,y,z,cam,K,img,vslam,stop);
    const rawDepth=capture._depth;
    try{capture._depth=depth;return colourAt(x,y,projectionZ,cam,K,img,vslam,stop);}
    finally{capture._depth=rawDepth;}
  };
}
