// Scorer only. Euclidean distance to a finite triangle, independently of camera depth.
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);
const sub=(a,b)=>a.map((v,i)=>v-b[i]);
const add=(a,b,t)=>a.map((v,i)=>v+t*b[i]);
export function closestTriangle(p,a,b,c) {
  const ab=sub(b,a),ac=sub(c,a),ap=sub(p,a),d1=dot(ab,ap),d2=dot(ac,ap);
  const normal=[ab[1]*ac[2]-ab[2]*ac[1],ab[2]*ac[0]-ab[0]*ac[2],ab[0]*ac[1]-ab[1]*ac[0]];
  if(dot(normal,normal)<1e-24)return [[a,b],[a,c],[b,c]].map(([x,y])=>{
    const e=sub(y,x),t=Math.max(0,Math.min(1,dot(sub(p,x),e)/(dot(e,e)||1)));
    return add(x,e,t);
  }).sort((x,y)=>dot(sub(p,x),sub(p,x))-dot(sub(p,y),sub(p,y)))[0];
  if(d1<=0&&d2<=0)return a;
  const bp=sub(p,b),d3=dot(ab,bp),d4=dot(ac,bp);
  if(d3>=0&&d4<=d3)return b;
  const vc=d1*d4-d3*d2;
  if(vc<=0&&d1>=0&&d3<=0)return add(a,ab,d1/(d1-d3));
  const cp=sub(p,c),d5=dot(ab,cp),d6=dot(ac,cp);
  if(d6>=0&&d5<=d6)return c;
  const vb=d5*d2-d1*d6;
  if(vb<=0&&d2>=0&&d6<=0)return add(a,ac,d2/(d2-d6));
  const va=d3*d6-d5*d4;
  if(va<=0&&d4-d3>=0&&d5-d6>=0)return add(b,sub(c,b),(d4-d3)/(d4-d3+d5-d6));
  const den=va+vb+vc;
  return add(add(a,ab,vb/den),ac,vc/den);
}
export function nearestSurface(scene,p) {
  let best2=Infinity,point=null,kind=null;
  const stack=scene.root<0?[]:[scene.root],data=scene.data;
  while(stack.length) {
    const n=scene.nodes[stack.pop()];
    const lower=p.reduce((s,v,k)=>s+Math.max(n.lo[k]-v,0,v-n.hi[k])**2,0);
    if(lower>best2)continue;
    if(n.left>=0){stack.push(n.left,n.right);continue;}
    for(let i=n.start;i<n.end;i++) {
      const t=scene.order[i]*20,a=Array.from(data.subarray(t,t+3));
      const b=a.map((v,k)=>v+data[t+3+k]),c=a.map((v,k)=>v+data[t+6+k]);
      const q=closestTriangle(p,a,b,c),d=sub(p,q),distance2=dot(d,d);
      if(distance2<best2){best2=distance2;point=q;kind=scene.kinds[data[t+18]];}
    }
  }
  return {distance:Math.sqrt(best2),point,kind};
}
