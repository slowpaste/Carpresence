// Test-only attribution of final raster pixels to measured color points.
// Proxying is deliberately outside timed renders and is never a production path.
export function auditRenderedPaint(slam,render) {
 const pix=slam._splat.pix,cloud=slam.colorCloud,each=cloud?.forEachColoured;
 const ids=new Uint32Array(pix.length),points=[];
 let active=0;
 slam._splat.pix=new Proxy(pix,{
  get(target,key){const value=Reflect.get(target,key,target);return typeof value==='function'?value.bind(target):value;},
  set(target,key,value){target[key]=value;if(typeof key==='string'&&/^\d+$/.test(key))ids[Number(key)]=active;return true;},
 });
 if(each)cloud.forEachColoured=function(x0,y0,x1,y1,callback,options){
  return each.call(this,x0,y0,x1,y1,(...p)=>{
   const previous=active;active=points.push(p.slice(0,3));
   try{return callback(...p);}finally{active=previous;}
  },options);
 };
 try{render();}finally{slam._splat.pix=pix;if(each)cloud.forEachColoured=each;}
 const visible=new Set();let pixels=0;
 for(const id of ids)if(id){pixels++;visible.add(id);}
 return {pixels,points:visible.size,positions:[...visible].map(id=>points[id-1])};
}
