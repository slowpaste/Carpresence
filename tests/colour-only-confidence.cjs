// Test-only capture-module variant. Never served by the normal app.
module.exports=function colourOnlyConfidence(source){
 const replace=(before,after)=>{if(!source.includes(before))throw Error('colour-only source marker missing: '+before);source=source.replace(before,after);};
 replace("import { PaintDepth, sampleColour } from './paint-depth.js';", "import { PaintDepth, sampleColour } from './paint-depth.js';\nimport {imageColourConfidence} from '/__test_paint_confidence.mjs';");
 replace('this.anchor = i32(this.anchor);','this.cw = f64(this.cw); this.anchor = i32(this.anchor);');
 replace('add(a, lx, ly, z, r, g, b, w) {','add(a, lx, ly, z, r, g, b, w, quality = 1) {');
 // Preserve the existing robust weighting; image quality affects only RGB accumulation.
 replace('this.lx[i] += lx * w;',`const prior = this.w[i], oldR = prior ? this.r[i]/prior : 0,
      oldG = prior ? this.g[i]/prior : 0, oldB = prior ? this.b[i]/prior : 0;
    const cw = w*quality, totalCw = this.cw[i]+cw;
    this.lx[i] += lx * w;`);
 replace('this.r[i] += r * w; this.g[i] += g * w; this.b[i] += b * w; this.w[i] += w;',`this.w[i] += w;
    this.r[i] = (oldR*this.cw[i]+r*cw)/totalCw*this.w[i];
    this.g[i] = (oldG*this.cw[i]+g*cw)/totalCw*this.w[i];
    this.b[i] = (oldB*this.cw[i]+b*cw)/totalCw*this.w[i]; this.cw[i] = totalCw;`);
 // Color history must decay, compact and clear together with the geometry history.
 source=source.replaceAll('this.b, this.w]', 'this.b, this.w, this.cw]')
   .replaceAll('this.b,this.w,this.anchor]', 'this.b,this.w,this.cw,this.anchor]');
 replace('this.b,this.w]) arr.fill(0);','this.b,this.w,this.cw]) arr.fill(0);');
 replace('c[0], c[1], c[2], c[3]);','c[0], c[1], c[2], c[3], c[4]);');
 replace('return [...rgb, w];','return [...rgb, w, imageColourConfidence(img,u,v)];');
 return source;
};
