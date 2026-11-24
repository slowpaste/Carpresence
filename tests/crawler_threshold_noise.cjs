// Preserve geometry while distinguishing passable steps from a face above the sensor.
const {execFileSync}=require('node:child_process'),fs=require('node:fs'),assert=require('node:assert/strict');
execFileSync(process.execPath,['tests/threshold_noise_diagnostic.cjs',...process.argv.slice(2)],{stdio:'pipe'});
const {rows}=JSON.parse(fs.readFileSync('runs/threshold-noise-diagnostic.json','utf8'));
for(const row of rows) {
 if(row.heightMm<=10)assert.equal(row.blockedFrames,0,JSON.stringify(row));
 if(row.heightMm===20||row.heightMm===30)assert.equal(row.blockedFrames,0,JSON.stringify(row));
 if(row.heightMm===60)assert.equal(row.blockedFrames,row.frames,'no visible low top: '+JSON.stringify(row));
}
assert(rows.some(r=>r.heightMm===30&&r.persistentFrames===60),'low measured surfaces must remain occupied for rendering');
console.log('PASS 30 seeded threshold/noise/ground-bias cases: low surfaces retained, small steps clear, 60 mm face always blocked');
