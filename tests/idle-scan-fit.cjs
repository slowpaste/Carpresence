// Experimental browser-only ablation; production scheduling is unchanged.
const assert=require('node:assert/strict');
module.exports=(source,{gated=false}={})=>{
 const marker='if (moving && nm >= 10 && this._hasSurroundScanner() && !this._d500Partial) {';
 assert.equal(source.split(marker).length,2,'idle scan probe must replace exactly one production scheduler');
 let result=source.replace(marker,
  'if ((moving || this._clockS - (this._idleScanProbeS ?? -Infinity) >= .5) && nm >= 10 && this._hasSurroundScanner() && !this._d500Partial) {\n      this._idleScanProbeS = this._clockS;');
 if(gated){
  const correction='if (ok) {\n          // Information-weighted fusion';
  assert.equal(result.split(correction).length,2,'idle correction gate must replace exactly one fusion branch');
  // Experimental rest dead bands: two coarse XY steps / three angular steps.
  result=result.replace(correction,'if (ok && (moving || Math.hypot(m.x-pred.x,m.y-pred.y) > .03 || Math.abs(wrapAngle(m.theta-pred.theta)) > .0261)) {\n          // Information-weighted fusion');
 }
 return result;
};
