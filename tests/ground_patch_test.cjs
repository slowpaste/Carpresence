// Analytic textured planes rendered with independent pinhole/ray equations.
const assert = require('node:assert/strict');
const {pathToFileURL} = require('node:url');
const path = require('node:path');
(async () => {
  const {GroundPatchEvidence} = await import(pathToFileURL(path.resolve(__dirname,'../public/js/ground-patch-evidence.js')));
  const K = {fx:100,fy:100,cx:80,cy:60,k1:0,k2:0,k3:0,p1:0,p2:0}, W=160,H=120;
  const run = ({height=0,step=.025,flat=false,occluded=false,brightness=false}={}) => {
    const evidence = new GroundPatchEvidence(K,W,H);
    const accepted=[];
    for (let frame=0;frame<12;frame++) {
      const camera={C:[frame*step,0,.18],fwd:[1,0,0],right:[0,-1,0],down:[0,0,-1]};
      const gray=new Float32Array(W*H);
      for(let v=0;v<H;v++) for(let u=0;u<W;u++) {
        const depth=(.18-height)*100/(v-60), x=camera.C[0]+depth, y=-(u-80)*depth/100;
        let colour=v<=60 || flat || (occluded&&frame>2) ? 128 :
          128+40*Math.sin(x*51+y*23)+30*Math.cos(y*73-x*19)+15*Math.sin(x*97+y*43);
        if(brightness) colour=colour*(1+frame*.005)+frame*.5;
        gray[v*W+u]=colour;
      }
      const features=frame===0 ? [{x:80-.03/.65*100,y:60+.18/.65*100}] : [];
      accepted.push(...evidence.update(features,gray,camera));
      assert(evidence.candidates.length<=48);
    }
    return accepted;
  };
  const floor=run();
  assert(floor.length>0,'observable textured floor must produce usable evidence');
  const rug=run({height:.004});
  assert(rug.length>0 && rug.every(p=>Math.abs(p.point[2]-.004)<.0001),'small fitted height must be preserved, not flattened');
  assert(run({brightness:true}).length>0,'modest exposure changes must preserve evidence');
  assert.equal(run({height:.04}).length,0,'raised textured plane must not be certified as floor');
  assert.equal(run({height:-.04}).length,0,'lower plane must not be certified as floor');
  assert.equal(run({step:0}).length,0,'stationary matching appearance supplies no depth');
  assert.equal(run({step:.001}).length,0,'tiny baseline supplies no depth');
  assert.equal(run({flat:true}).length,0,'textureless plane supplies no correspondence');
  assert.equal(run({occluded:true}).length,0,'an occluded patch loses evidence');
  console.log('PASS perspective floor patch controls:',{acceptedFloor:floor.length,acceptedRug:rug.length});
})().catch(e=>{console.error(e);process.exitCode=1;});
