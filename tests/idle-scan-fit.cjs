// Browser-only controls for the production gated idle scan probes.
const assert=require('node:assert/strict');
module.exports=(source,{gated=false,legacy=false}={})=>{
 const scheduler='if ((moving || this._clockS - (this._idleScanProbeS ?? -Infinity) >= .5) && nm >= 10 && this._hasSurroundScanner() && !this._d500Partial) {\n      this._idleScanProbeS = this._clockS;';
 const correction='if (ok && (moving || Math.hypot(m.x-pred.x,m.y-pred.y) > .03 || Math.abs(wrapAngle(m.theta-pred.theta)) > .0261)) {\n          // Information-weighted fusion';
 assert.equal(source.split(scheduler).length,2,'idle control must find exactly one production scheduler');
 assert.equal(source.split(correction).length,2,'idle control must find exactly one production fusion branch');
 let result=source;
 if(legacy)result=result.replace(scheduler,'if (moving && nm >= 10 && this._hasSurroundScanner() && !this._d500Partial) {');
 if(legacy||!gated)result=result.replace(correction,'if (ok) {\n          // Information-weighted fusion');
 return result;
};
