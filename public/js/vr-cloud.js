// Three.js presentation of the same measured map and SplatCapture used by the cockpit.
import * as THREE from 'three';
import { GRID_DIM, GRID_RES_M, MAP_HALF_M } from './vslam.js';
import { HEIGHT_LUT_RGB, heightIndex, surfaceCell, Z_DIM, Z_MIN, Z_RES } from './mapping.js';

export const MAX_POINTS = 300000;
const VS = `attribute vec3 aColor; attribute float aScale;
uniform float uSize,uPxScale,uWorldScale; varying vec3 vColor;
void main(){vec4 mv=modelViewMatrix*vec4(position,1.0);gl_Position=projectionMatrix*mv;
gl_PointSize=clamp(aScale*uSize*uWorldScale*projectionMatrix[1][1]*uPxScale/max(-mv.z,1e-3),1.5,26.0);vColor=aColor;}`;
const FS = `varying vec3 vColor; void main(){vec2 q=gl_PointCoord-.5;if(dot(q,q)>.25)discard;gl_FragColor=vec4(vColor,1.0);}`;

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
    this.n=this.nVox=this.nFloor=this.coloured=0;this.bounds=null;
  }
  rebuild(vslam,{floor=true,heightRange=null,colours=null}={}) {
    const vm=vslam.voxelMap,pos=[],rgb=[],sizes=[],fp=[],fc=[],fs=[];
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
    vm.forEachOccupied(-1e9,-1e9,1e9,1e9,(x,y,z,l,isFloor,cell)=>{
      if(this.nVox>=MAX_POINTS)return;
      const c=lookup.get(cell??surfaceCell(vm,x,y,z)),k=heightIndex(z,lo,hi)*3;
      pos.push(x,y,z);sizes.push(1);
      if(c){rgb.push(c.r,c.g,c.b);this.coloured++;}
      else if(colours)rgb.push(120/255,140/255,164/255);
      else rgb.push(HEIGHT_LUT_RGB[k]/255,HEIGHT_LUT_RGB[k+1]/255,HEIGHT_LUT_RGB[k+2]/255);
      this.nVox++;bounds(x,y);
    });
    this.directPaint=0;
    for(let i=0;i<paint.length&&pos.length/3<MAX_POINTS;i+=6){
      pos.push(paint[i],paint[i+1],paint[i+2]);rgb.push(paint[i+3],paint[i+4],paint[i+5]);sizes.push(.58);
      bounds(paint[i],paint[i+1]);this.directPaint++;
    }
    this.coloured+=this.directPaint;
    if(floor&&vslam.exploredBounds&&vslam.logOdds){
      const b=vslam.exploredBounds,toG=(w,o)=>Math.floor((w-o+MAP_HALF_M)/GRID_RES_M);
      const x0=Math.max(0,toG(b.minX-.5,vslam.gridOriginX)),x1=Math.min(GRID_DIM-1,toG(b.maxX+.5,vslam.gridOriginX));
      const y0=Math.max(0,toG(b.minY-.5,vslam.gridOriginY)),y1=Math.min(GRID_DIM-1,toG(b.maxY+.5,vslam.gridOriginY));
      for(let gy=y0;gy<=y1;gy++)for(let gx=x0;gx<=x1&&fp.length/3<MAX_POINTS;gx++){
        const col=gy*GRID_DIM+gx;if(vslam.logOdds[col]>=-.3)continue;
        const x=vslam.gridOriginX-MAP_HALF_M+(gx+.5)*GRID_RES_M,y=vslam.gridOriginY-MAP_HALF_M+(gy+.5)*GRID_RES_M;
        fp.push(x,y,vm.groundAt(col)-.005);fc.push(.24,.29,.36);fs.push(.6);bounds(x,y);
      }
    }
    this.nFloor=fp.length/3;this.n=pos.length/3+this.nFloor;
    this.bounds=this.n?{minX,maxX,minY,maxY}:null;
    for(const [points,p,c,s] of [[this.points,pos,rgb,sizes],[this.floorPoints,fp,fc,fs]]){
      const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(p,3));
      g.setAttribute('aColor',new THREE.Float32BufferAttribute(c,3));g.setAttribute('aScale',new THREE.Float32BufferAttribute(s,1));
      points.geometry.dispose();points.geometry=g;
    }
    this.pos=this.points.geometry.attributes.position.array;
  }
}
