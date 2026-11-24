// Short-lived, measured support for crossing low edges. This changes navigation
// cost only: raw surfaces, floor estimates, paint and scan matching stay intact.
export class CrawlerTraversability {
  constructor() { this.cells = new Map(); this.high = []; this.faces = new Set(); }
  clear() { this.cells.clear(); this.high = []; this.faces.clear(); this.contact=null; }

  observe(points, pose, pitch, roll, now, res) {
    this.res=res;this.attitude={pitch,roll};
    const reference=this.supportFrame(pose,pitch,roll,now);
    const nx=-Math.sin(pitch)*Math.cos(roll), ny=-Math.sin(roll), nz=Math.cos(pitch)*Math.cos(roll);
    const c=Math.cos(pose.theta), s=Math.sin(pose.theta);
    const samples=points.map(p=>{
      const dx=p.x-pose.x,dy=p.y-pose.y,x=dx*c+dy*s,y=-dx*s+dy*c;
      const h=nx*x+ny*y+nz*(p.z-pose.z);
      return {...p,xLocal:x,yLocal:y,h,refH:reference?this.height(p,reference.pose,reference.pitch,reference.roll):h};
    }).filter(p=>p.xLocal>.08&&p.xLocal<.85&&Math.abs(p.yLocal)<.35);
    this.faces.clear();
    // A face taller than the hood sensor can expose only its lower part. Do
    // not call it a small step unless a low top is actually measured behind it.
    for(const p of samples) {
      const face=samples.some(q=>q.row!==p.row&&Math.abs(q.yLocal-p.yLocal)<.035&&
        Math.abs(q.xLocal-p.xLocal)<.015&&Math.abs(q.refH-p.refH)>.020&&Math.max(p.refH,q.refH)>.035);
      const top=samples.some(q=>q.xLocal>p.xLocal+.035&&q.xLocal<p.xLocal+.5&&
        Math.abs(q.yLocal-p.yLocal)<.12&&q.refH>=p.refH-.01&&q.refH<=.045);
      if(face&&!top)this.faces.add(`${Math.floor(p.x/res)},${Math.floor(p.y/res)}`);
    }
    // Also recognise a connected gentle grade. Fit in the current body support
    // frame; its near end must join the ground under the front axle. A vertical
    // face cannot satisfy longitudinal extent, slope and residual together.
    const fitPoints=samples.filter(p=>p.h>=-.015&&p.h<.12);
    let grade=null;
    if(fitPoints.length>=12) {
      const mean=k=>fitPoints.reduce((a,p)=>a+p[k],0)/fitPoints.length;
      const mx=mean('xLocal'),my=mean('yLocal'),mh=mean('h');
      let xx=0,xy=0,yy=0,xh=0,yh=0;
      for(const p of fitPoints){const x=p.xLocal-mx,y=p.yLocal-my,h=p.h-mh;
        xx+=x*x;xy+=x*y;yy+=y*y;xh+=x*h;yh+=y*h;}
      const det=xx*yy-xy*xy;
      if(det>1e-7) {
        const a=(xh*yy-yh*xy)/det,b=(yh*xx-xh*xy)/det,d=mh-a*mx-b*my;
        const residuals=fitPoints.map(p=>Math.abs(p.h-a*p.xLocal-b*p.yLocal-d)).sort((a,b)=>a-b);
        if(Math.hypot(a,b)<=.25&&Math.abs(d+a*.08)<.022&&
          Math.min(...fitPoints.map(p=>p.xLocal))<.28&&residuals[Math.floor(residuals.length*.8)]<.012)
          grade={a,b,d};
      }
    }
    const onGrade=p=>grade&&Math.abs(p.h-grade.a*p.xLocal-grade.b*p.yLocal-grade.d)<.016;
    const referenceLow=p=>reference&&p.refH>=-.015&&p.refH<=.045;
    this.high = samples.filter(p=>p.h>.055&&!onGrade(p)&&!referenceLow(p)).map(p=>({x:p.x,y:p.y,t:now}));
    // 30 mm capability + 15 mm vertical range/registration allowance. A single
    // speck must never waive the immediate front-depth obstacle guard.
    const low=samples.filter(p=>p.h>=-.015&&(p.h<=.045||onGrade(p))||referenceLow(p));
    const rows=new Set(low.map(p=>p.row)),cols=new Set(low.map(p=>p.col));
    const span=k=>Math.max(...low.map(p=>p[k]))-Math.min(...low.map(p=>p[k]));
    this.stats={samples:samples.length,low:low.length,rows:rows.size,cols:cols.size,width:span('yLocal'),length:span('xLocal'),grade};
    if(low.length<10||rows.size<2||cols.size<4||span('yLocal')<.09||span('xLocal')<.035) return;
    for(const p of low) {
      // Tall returns next to low returns describe an obstacle flank, not a
      // low step. Leave that whole small neighbourhood under normal guarding.
      if(this.blocks(p.x,p.y,res)||samples.some(q=>q.h>.055&&!onGrade(q)&&!referenceLow(q)&&Math.hypot(q.x-p.x,q.y-p.y)<.09)) continue;
      const gx=Math.floor(p.x/res),gy=Math.floor(p.y/res);
      for(let dy=-1;dy<=1;dy++)for(let dx=-1;dx<=1;dx++) {
        const x=(gx+dx+.5)*res,y=(gy+dy+.5)*res;
        if(Math.hypot(x-p.x,y-p.y)>.065)continue;
        const key=`${gx+dx},${gy+dy}`,previous=this.cells.get(key);
        const recent=previous&&now-previous.t<.3;
        const minZ=recent?Math.min(previous.minZ,p.z):p.z,maxZ=recent?Math.max(previous.maxZ,p.z):p.z;
        this.cells.set(key,{x,y,z:maxZ,minZ,maxZ,t:now,grade:!!grade});
      }
    }
    for(const [key,p] of this.cells) if(now-p.t>10)this.cells.delete(key);
    while(this.cells.size>1024)this.cells.delete(this.cells.keys().next().value);
  }

  blocks(x,y,res) { return this.faces.has(`${Math.floor(x/res)},${Math.floor(y/res)}`); }

  height(p,pose,pitch,roll) {
    const dx=p.x-pose.x,dy=p.y-pose.y,c=Math.cos(pose.theta),s=Math.sin(pose.theta);
    return -Math.sin(pitch)*Math.cos(roll)*(dx*c+dy*s)-Math.sin(roll)*(-dx*s+dy*c)+
      Math.cos(pitch)*Math.cos(roll)*(p.z-pose.z);
  }

  supportFrame(pose,pitch,roll,now) {
    const p=this.contact;
    // A pitched chassis is not a new ground plane. Briefly retain the measured
    // approach plane as additional low-step evidence, without replacing grades.
    return p&&now-p.t<3&&Math.hypot(pose.x-p.x,pose.y-p.y)<.30&&Math.abs(pose.z-p.pose.z)<.035&&
      (Math.abs(pitch)>.087||Math.abs(roll)>.087) ? p : null;
  }

  expectedContact(pose,now) {
    const c=Math.cos(pose.theta),s=Math.sin(pose.theta);
    const ahead=p=>{const dx=p.x-pose.x,dy=p.y-pose.y;
      return dx*c+dy*s>-.03&&dx*c+dy*s<.30&&Math.abs(-dx*s+dy*c)<.10;};
    const faceAhead=[...this.faces].some(key=>{const [x,y]=key.split(',').map(Number);
      return ahead({x:(x+.5)*(this.res||.05),y:(y+.5)*(this.res||.05)});});
    // Near-floor visibility changes during articulation. A new obstacle still
    // blocks permits()/the range guard, but must not erase evidence of support
    // under the tyres and instantly reinstate the unknown-terrain tilt trigger.
    const retained=!!this.contact&&now-this.contact.t<3&&Math.hypot(pose.x-this.contact.x,pose.y-this.contact.y)<.30;
    if(this.high.some(p=>now-p.t<.4&&ahead(p))||faceAhead)return retained;
    let count=0;
    for(const p of this.cells.values())if(now-p.t<1.2&&Math.abs(p.z-pose.z)<.045&&ahead(p)&&++count>=4){
      const pitch=this.attitude?.pitch||0,roll=this.attitude?.roll||0;
      if(Math.abs(pitch)<.087&&Math.abs(roll)<.087)
        this.contact={x:pose.x,y:pose.y,pose:{...pose},pitch,roll,t:now};
      return true;
    }
    return retained;
  }

  permits(x,y,topZ,pose,pitch,roll,now,res) {
    const p=this.cells.get(`${Math.floor(x/res)},${Math.floor(y/res)}`);
    if(!p||now-p.t>10||!Number.isFinite(topZ)||this.blocks(x,y,res))return false;
    const dx=x-pose.x,dy=y-pose.y,c=Math.cos(pose.theta),s=Math.sin(pose.theta);
    const h=-Math.sin(pitch)*Math.cos(roll)*(dx*c+dy*s)-Math.sin(roll)*(-dx*s+dy*c)+
      Math.cos(pitch)*Math.cos(roll)*(topZ-pose.z);
    // Check against the current body support plane, independently of the map's
    // drifting groundZ. Higher mapped geometry always retains its obstacle cost.
    const limit=p.grade ? .025+.25*Math.max(0,dx*c+dy*s) : .045;
    const reference=this.supportFrame(pose,pitch,roll,now);
    const refH=reference?this.height({x,y,z:topZ},reference.pose,reference.pitch,reference.roll):Infinity;
    return (h>=-.025&&h<=limit||refH>=-.025&&refH<=.045)&&topZ>=p.minZ-.025&&topZ<=p.maxZ+.025;
  }
}
