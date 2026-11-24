// Simulator truth only. Navigation receives range/IMU packets, never these fixtures.
// Each convex prism is shared by camera/range meshes and MuJoCo collision geometry.
export const TERRAIN_VERSION = 'crawler-transitions-v1';
export function crawlerTerrain() {
  return [
    {id:'living-rug',x0:-1.15,x1:1.15,y0:-.95,y1:.95,h0:.012,h1:.012,rug:true,friction:1.05},
    {id:'thick-rug',x0:-1.75,x1:-.55,y0:2.4,y1:2.95,h0:.018,h1:.018,rug:true,friction:1.1},
    {id:'threshold-up',x0:-1.45,x1:-.45,y0:1.95,y1:1.96,h0:0,h1:.02},
    {id:'threshold',x0:-1.45,x1:-.45,y0:1.96,y1:2.04,h0:.02,h1:.02},
    {id:'threshold-down',x0:-1.45,x1:-.45,y0:2.04,y1:2.05,h0:.02,h1:0},
    {id:'ramp-up',x0:-1.75,x1:-1.05,y0:3.25,y1:3.65,h0:0,h1:.06},
    {id:'ramp-top',x0:-1.75,x1:-1.05,y0:3.65,y1:3.85,h0:.06,h1:.06},
    {id:'ramp-down',x0:-1.75,x1:-1.05,y0:3.85,y1:4.25,h0:.06,h1:0},
  ];
}
export function terrainHeight(fixtures,x,y) {
  let h=0;
  for(const p of fixtures) if(x>=p.x0&&x<=p.x1&&y>=p.y0&&y<=p.y1)
    h=Math.max(h,p.h0+(p.h1-p.h0)*(y-p.y0)/(p.y1-p.y0));
  return h;
}
export function prismVertices(p) {
  // A thin buried base avoids degenerate zero-height wedge endpoints.
  return [[p.x0,p.y0,-.003],[p.x1,p.y0,-.003],[p.x1,p.y1,-.003],[p.x0,p.y1,-.003],
    [p.x0,p.y0,p.h0],[p.x1,p.y0,p.h0],[p.x1,p.y1,p.h1],[p.x0,p.y1,p.h1]];
}
export const PRISM_FACES = [[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7],[3,2,1,0]];

// Convex clipping for the non-WebGL sensor fallback, including vertical faces.
export function traceTerrain(fixtures,origin,direction,maximum,minimum=.03) {
  let hit=null;
  for(const p of fixtures) {
    const v=prismVertices(p);let enter=minimum,exit=hit?.distance??maximum,valid=true;
    for(const face of PRISM_FACES) {
      const a=v[face[0]],b=v[face[1]],c=v[face[3]],u=b.map((x,i)=>x-a[i]),w=c.map((x,i)=>x-a[i]);
      const n=[u[1]*w[2]-u[2]*w[1],u[2]*w[0]-u[0]*w[2],u[0]*w[1]-u[1]*w[0]];
      const distance=n.reduce((s,x,i)=>s+x*(origin[i]-a[i]),0),rate=n.reduce((s,x,i)=>s+x*direction[i],0);
      if(Math.abs(rate)<1e-12){if(distance>1e-10){valid=false;break;}continue;}
      const t=-distance/rate;
      if(rate<0)enter=Math.max(enter,t);else exit=Math.min(exit,t);
      if(enter>exit){valid=false;break;}
    }
    if(valid&&enter<maximum&&enter<(hit?.distance??maximum))
      hit={distance:enter,kind:'floor',point:origin.map((x,i)=>x+enter*direction[i])};
  }
  return hit;
}
