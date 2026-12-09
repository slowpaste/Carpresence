// Three.js presentation of the same measured map and SplatCapture used by the cockpit.
import * as THREE from 'three';
import { GRID_DIM, GRID_RES_M, MAP_HALF_M } from './vslam.js';
import { HEIGHT_LUT_RGB, heightIndex, surfaceCell, Z_DIM, Z_MIN, Z_RES } from './mapping.js';
import { GHOST_ALPHA, WALL_CUT_M } from './map-cutaway.js';
import { VR_CUT_GLSL } from './vr-splat.js';

export const MAX_POINTS = 300000;
// aScale < 0: the point stands in a tall column (a wall), for the cutaway (VR_CUT_GLSL; uniforms
// from vrCutUniforms, added by useCut). Cut points are thinned out to GHOST_ALPHA of them, steady
// from frame to frame (a hash of the position), as the 3D map draws them faint.
const VS = `attribute vec3 aColor; attribute float aScale;
uniform float uSize,uPxScale,uWorldScale; varying vec3 vColor; varying float vKeep;
${VR_CUT_GLSL}
void main(){vec4 mv=modelViewMatrix*vec4(position,1.0);gl_Position=projectionMatrix*mv;
gl_PointSize=clamp(abs(aScale)*uSize*uWorldScale*projectionMatrix[1][1]*uPxScale/max(-mv.z,1e-3),1.5,26.0);vColor=aColor;
vKeep=1.0;float a=vrCut(position,aScale<0.0?1.0:0.0);
if(a>0.0){float h=fract(sin(dot(position,vec3(127.1,311.7,74.7)))*43758.5453);vKeep=h<1.0-a*(1.0-${GHOST_ALPHA.toFixed(3)})?1.0:0.0;}}`;
const FS = `varying vec3 vColor; varying float vKeep; void main(){if(vKeep<0.5)discard;vec2 q=gl_PointCoord-.5;if(dot(q,q)>.25)discard;gl_FragColor=vec4(vColor,1.0);}`;

// Reuse CPU/GPU attributes between map updates. Replacing large JS arrays and
// geometries four times a second otherwise creates pauses on dense painted maps.
class CloudBuffer {
  constructor(){this.capacity=0;this.n=0;this.resize(0);}
  resize(capacity){
    const p=new Float32Array(capacity*3),c=new Float32Array(capacity*3),s=new Float32Array(capacity);
    if(this.p){const n=Math.min(this.n,capacity);p.set(this.p.subarray(0,n*3));c.set(this.c.subarray(0,n*3));s.set(this.s.subarray(0,n));}
    this.p=p;this.c=c;this.s=s;this.capacity=capacity;
  }
  add(x,y,z,r,g,b,scale){
    if(this.n>=this.capacity)this.resize(Math.min(MAX_POINTS,Math.max(1024,this.capacity*2)));
    const i=this.n*3;this.p[i]=x;this.p[i+1]=y;this.p[i+2]=z;
    this.c[i]=r;this.c[i+1]=g;this.c[i+2]=b;this.s[this.n++]=scale;
  }
  upload(points){
    // Reclaim a previous large map after a reset or major retirement.
    if(this.capacity>4096&&this.n<this.capacity/4)this.resize(Math.max(1024,this.n*2));
    let g=points.geometry;
    if(g.getAttribute('position')?.array!==this.p){
      g.dispose();g=new THREE.BufferGeometry();points.geometry=g;
      for(const [name,array,size] of [['position',this.p,3],['aColor',this.c,3],['aScale',this.s,1]])
        g.setAttribute(name,new THREE.BufferAttribute(array,size).setUsage(THREE.DynamicDrawUsage));
    }
    g.setDrawRange(0,this.n);
    for(const [name,size] of [['position',3],['aColor',3],['aScale',1]]){
      const a=g.getAttribute(name);a.clearUpdateRanges();if(this.n)a.addUpdateRange(0,this.n*size);a.needsUpdate=true;
    }
  }
}

export class PointCloud {
  constructor() {
    this.uniforms={uSize:{value:.045},uPxScale:{value:500},uWorldScale:{value:1}};
    this.material=new THREE.ShaderMaterial({uniforms:this.uniforms,vertexShader:VS,fragmentShader:FS});
    this.floorMaterial=this.material.clone();this.floorMaterial.uniforms=this.uniforms;
    this.floorMaterial.depthWrite=false;
    this.points=new THREE.Points(new THREE.BufferGeometry(),this.material);
    this.floorPoints=new THREE.Points(new THREE.BufferGeometry(),this.floorMaterial);
    this.floorPoints.renderOrder=-1;
    this.points.frustumCulled=this.floorPoints.frustumCulled=false;
    this._measured=new CloudBuffer();this._floor=new CloudBuffer();
    this.n=this.nVox=this.nFloor=this.coloured=0;this.bounds=null;
  }
  /** The cutaway's uniforms (vr-splat.js vrCutUniforms), shared with the splat; before the first draw. */
  useCut(u){Object.assign(this.uniforms,u);}
  rebuild(vslam,{floor=true,heightRange=null,colours=null}={}) {
    const vm=vslam.voxelMap,measured=this._measured,background=this._floor;
    measured.n=background.n=0;
    const lookup=new Map(),paint=[];
    // Match cockpit voxel lookup, including anisotropic vertical addresses and
    // choosing the measured sample nearest the voxel center.
    colours?.forEachColoured(-1e9,-1e9,1e9,1e9,(x,y,z,r,g,b)=>{
      if(paint.length/6<MAX_POINTS)paint.push(x,y,z,r/255,g/255,b/255);
      const key=surfaceCell(vm,x,y,z);if(key<0)return;
      const col=Math.floor(key/Z_DIM),layer=key%Z_DIM;
      const cx=vm.originX-vm.half+(col%vm.dim+.5)*vm.res;
      const cy=vm.originY-vm.half+(Math.floor(col/vm.dim)+.5)*vm.res;
      const cz=Z_MIN+(layer+.5)*Z_RES,d=(x-cx)**2+(y-cy)**2+(z-cz)**2;
      if(!lookup.has(key)||d<lookup.get(key).d)lookup.set(key,{r:r/255,g:g/255,b:b/255,d});
    });
    let lo=heightRange?.lo,hi=heightRange?.hi;
    if(!(hi-lo>=.05)){lo=-.02;hi=.3;}
    this.nVox=0;this.coloured=0;
    let minX=Infinity,maxX=-Infinity,minY=Infinity,maxY=-Infinity;
    const bounds=(x,y)=>{minX=Math.min(minX,x);maxX=Math.max(maxX,x);minY=Math.min(minY,y);maxY=Math.max(maxY,y);};
    // a wall: its column, or one beside it, reaches over WALL_CUT_M (mapping.js maxZ)
    const tall=(x,y)=>{for(const [dx,dy] of [[0,0],[1,0],[-1,0],[0,1],[0,-1]]){const c=vm.worldToCol(x+dx*vm.res,y+dy*vm.res);if(c>=0&&vm.maxZ[c]>WALL_CUT_M)return true;}return false;};
    vm.forEachOccupied(-1e9,-1e9,1e9,1e9,(x,y,z,l,isFloor,cell)=>{
      if(this.nVox>=MAX_POINTS)return;
      const c=lookup.get(cell??surfaceCell(vm,x,y,z)),k=heightIndex(z,lo,hi)*3,sc=tall(x,y)?-1:1;
      if(c){measured.add(x,y,z,c.r,c.g,c.b,sc);this.coloured++;}
      else if(colours)measured.add(x,y,z,120/255,140/255,164/255,sc);
      else measured.add(x,y,z,HEIGHT_LUT_RGB[k]/255,HEIGHT_LUT_RGB[k+1]/255,HEIGHT_LUT_RGB[k+2]/255,sc);
      this.nVox++;bounds(x,y);
    });
    this.directPaint=0;
    for(let i=0;i<paint.length&&measured.n<MAX_POINTS;i+=6){
      measured.add(paint[i],paint[i+1],paint[i+2],paint[i+3],paint[i+4],paint[i+5],tall(paint[i],paint[i+1])?-.58:.58);
      bounds(paint[i],paint[i+1]);this.directPaint++;
    }
    this.coloured+=this.directPaint;
    if(floor&&vslam.exploredBounds&&vslam.logOdds){
      const b=vslam.exploredBounds,toG=(w,o)=>Math.floor((w-o+MAP_HALF_M)/GRID_RES_M);
      const x0=Math.max(0,toG(b.minX-.5,vslam.gridOriginX)),x1=Math.min(GRID_DIM-1,toG(b.maxX+.5,vslam.gridOriginX));
      const y0=Math.max(0,toG(b.minY-.5,vslam.gridOriginY)),y1=Math.min(GRID_DIM-1,toG(b.maxY+.5,vslam.gridOriginY));
      for(let gy=y0;gy<=y1;gy++)for(let gx=x0;gx<=x1&&background.n<MAX_POINTS;gx++){
        const col=gy*GRID_DIM+gx;if(vslam.logOdds[col]>=-.3)continue;
        const x=vslam.gridOriginX-MAP_HALF_M+(gx+.5)*GRID_RES_M,y=vslam.gridOriginY-MAP_HALF_M+(gy+.5)*GRID_RES_M;
        background.add(x,y,vm.groundAt(col)-.005,.24,.29,.36,.6);bounds(x,y);
      }
    }
    this.nFloor=background.n;this.n=measured.n+this.nFloor;
    this.bounds=this.n?{minX,maxX,minY,maxY}:null;
    measured.upload(this.points);background.upload(this.floorPoints);
    this.pos=measured.p.subarray(0,measured.n*3);
  }
}
