const assert=require('node:assert/strict'),fs=require('node:fs');
(async()=>{
 const source=fs.readFileSync('public/js/paint-packet.js','utf8');
 const {encodePaintPacket:encode,decodePaintPacket:decode,isPaintPacket,MAX_PAINT_PACKET_POINTS}=await import('data:text/javascript;base64,'+Buffer.from(source).toString('base64'));
 const meta={stream:'worker-1',seq:1,mapFrame:'truck-map-1',mapRevision:2};
 const points=[.125,-.25,1,255,32,64,2,3,4,0,128,255];
 const packet=encode(meta,points),result=decode(packet);
 assert(isPaintPacket(packet));assert.deepEqual(result.meta,meta);assert.deepEqual([...result.points],points);
 assert.equal(decode(encode(meta,[])).points.length,0);
 const pooled=Buffer.alloc(packet.length+20);Buffer.from(packet).copy(pooled,7);
 assert.deepEqual([...decode(pooled.subarray(7,7+packet.length)).points],points,'honor byte offsets');
 for(const cut of [0,3,11,packet.length-1])assert.throws(()=>decode(packet.subarray(0,cut)));
 const invalid=packet.slice();new DataView(invalid.buffer).setUint32(8,MAX_PAINT_PACKET_POINTS+1,true);assert.throws(()=>decode(invalid));
 const badFloat=packet.slice(),offset=12+new DataView(packet.buffer).getUint32(4,true);
 new DataView(badFloat.buffer).setFloat32(offset,NaN,true);assert.throws(()=>decode(badFloat));
 const flags=packet.slice();flags[offset+15]=1;assert.throws(()=>decode(flags));
 assert.throws(()=>encode({...meta,seq:0},points));assert.throws(()=>encode({...meta,mapFrame:''},points));
 assert.throws(()=>encode(meta,[0,0,Infinity,1,2,3]));assert.throws(()=>encode(meta,[1e100,0,0,1,2,3]));
 const many=new Float32Array((MAX_PAINT_PACKET_POINTS+7)*6);
 for(let i=0;i<many.length;i+=6){many[i]=i/6;many[i+3]=200;}
 assert.equal(decode(encode(meta,many)).points.length,MAX_PAINT_PACKET_POINTS*6);
 console.log('PASS paint packet round-trip, exact framing, bounded count, offset views and malformed data rejection');
})().catch(e=>{console.error(e);process.exitCode=1;});
