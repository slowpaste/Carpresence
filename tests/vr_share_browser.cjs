const {chromium}=require('playwright'),assert=require('node:assert/strict'),fs=require('node:fs');
const {startServer}=require('./isolated_server.cjs');
(async()=>{const server=await startServer();let browser;try{
 browser=await chromium.launch({channel:'chrome',headless:true,args:['--use-angle=swiftshader','--enable-unsafe-swiftshader','--disable-background-timer-throttling']});
 const page=await browser.newPage({viewport:{width:2000,height:900}});
 await page.goto(server.url+'/vrsharetest.html?local=1');
 await page.waitForFunction(()=>window.__VR_SHARE_RESULT__,{},{timeout:150000});
 const result=await page.evaluate(()=>{const {shots,...rest}=window.__VR_SHARE_RESULT__;return rest;});
 fs.writeFileSync('runs/vr-share-result.json',JSON.stringify(result,null,2));
 assert(!result.error,result.error);assert(result.result.allPass,JSON.stringify(result.result.pass));
 console.log('PASS VR synthetic XR controllers, simulator sharing, gestures, goals and E-STOP',JSON.stringify(result.result.pass));
}finally{await browser?.close();await server.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
