// Headless presentation worker: shares the cockpit's measured painter and never runs SLAM.
import { MonocularIMUVSLAM } from './vslam.js';
import { makeReplica, applyBrainState, applyBrainMap, isBrainMap } from './brain-link.js';
import { SplatCapture } from './splat-capture.js';
import { LiveColourFeed } from './live-colour.js';
import { normalizeCameraCal, setCameraCalOverride } from './camera-model.js';
import { readFrameStamp } from './frame-stamp.js';
import { encodePaintPacket } from './paint-packet.js';

export class RelayPainter {
  constructor({maxPoints=150000}={}) {
    if(!Number.isInteger(maxPoints)||maxPoints<1||maxPoints>1000000)throw Error('Invalid paint capacity');
    this.maxPoints=maxPoints;
    this.capture=new SplatCapture();this.feed=new LiveColourFeed(this.capture);
    this.stream=crypto.randomUUID();this.seq=0;this.calKey=null;this.state=null;
    this.stats={decoded:0,maps:0,retired:0,peakPoints:0};
    this._newReplica();
  }
  _newReplica() {this.vslam=new MonocularIMUVSLAM();makeReplica(this.vslam);}
  onText(now,msg) {
    if(msg?.type==='brain_state'&&msg.data){
      const d=msg.data;
      if(typeof d.mapFrame!=='string'||!d.pose||!d.attitude||!Array.isArray(d.features))return;
      if(this.state&&d.mapFrame!==this.state.mapFrame)this._newReplica();
      const cal=normalizeCameraCal(d.cameraCalibration),key=JSON.stringify(cal);
      if(key!==this.calKey){
        setCameraCalOverride(cal);this.capture.clear();this.feed.reset();this.calKey=key;
      }
      this.feed.onState(now,d);applyBrainState(this.vslam,d);this.state=d;
    }else if(msg?.type==='brain_event'){
      if(msg.event==='rollover')this.feed.onRollover();
      else if(['mapCleared','stitched'].includes(msg.event)){
        this.capture.clear();this.feed.reset();this.state=null;this._newReplica();
      }
    }
  }
  async onBinary(now,bytes,recordedStamp=null) {
    const a=new Uint8Array(bytes.buffer||bytes,bytes.byteOffset||0,bytes.byteLength);
    const buffer=a.byteOffset===0&&a.byteLength===a.buffer.byteLength?a.buffer:a.slice().buffer;
    if(isBrainMap(buffer)){
      applyBrainMap(this.vslam,buffer);this.capture._paintMap=this.vslam.voxelMap;this.stats.maps++;return;
    }
    if(a.length<2||a[0]!==255||a[1]!==216)return;
    const bmp=await createImageBitmap(new Blob([a],{type:'image/jpeg'}));
    try{this.feed.onFrame(now,bmp,recordedStamp||readFrameStamp(bytes));this.stats.decoded++;}
    finally{bmp.close();}
  }
  tick(now) {
    // Retire the oldest admitted cells if a very large environment exceeds the worker budget.
    // This changes presentation coverage only; the phone map is never modified.
    this.feed.tick(now,this.vslam);
    this.stats.peakPoints=Math.max(this.stats.peakPoints,this.capture.points.n);
    const first=this.capture.points.n-this.maxPoints;
    if(first>0)this.stats.retired+=this.capture.points.retain(i=>i>=first);
  }
  snapshot() {
    if(!this.state)return null;
    return encodePaintPacket({stream:this.stream,seq:++this.seq,mapFrame:this.state.mapFrame,
      mapRevision:this.state.mapRevision||0},this.capture._worldPoints(.4));
  }
}
