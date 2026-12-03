// Isolated renderer process, controlled through bounded NDJSON batches on stdin/stdout.
// No relay credentials, operator socket or route for sending vehicle commands.
const http=require('node:http'),fs=require('node:fs/promises'),path=require('node:path');
const readline=require('node:readline');
const {chromium}=require('playwright');
const root=path.resolve(__dirname,'../public');
const MAX_LINE=8*1024*1024,MAX_BATCH=256;
(async()=>{
 const server=http.createServer(async(req,res)=>{
  try{
   const pathname=decodeURIComponent(new URL(req.url,'http://localhost').pathname);
   const file=path.resolve(root,'.'+pathname);
   if(!file.startsWith(root+path.sep))throw Error('outside public');
   const data=await fs.readFile(file);
   res.writeHead(200,{'Content-Type':file.endsWith('.js')?'application/javascript':file.endsWith('.html')?'text/html':'application/octet-stream'});res.end(data);
  }catch{res.writeHead(404);res.end();}
 });
 await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
 let browser;
 try{
  browser=await chromium.launch({headless:true,...(process.env.PAINT_BROWSER_CHANNEL?{channel:process.env.PAINT_BROWSER_CHANNEL}:{})});
  const page=await browser.newPage();
  await page.goto(`http://127.0.0.1:${server.address().port}/paint-worker.html`);
  await page.waitForFunction(()=>Boolean(window.painter));
  process.stdout.write(JSON.stringify({ready:true})+'\n');
  const input=readline.createInterface({input:process.stdin,crlfDelay:Infinity});
  for await(const line of input){
   if(line.length>MAX_LINE)throw Error('Paint batch too large');
   const request=JSON.parse(line);
   if(!Array.isArray(request.events)||request.events.length>MAX_BATCH)throw Error('Invalid paint batch');
   const result=await page.evaluate(async({events,snapshot})=>{
    const painter=window.painter;
    for(const event of events){
     if(!Number.isFinite(event.now))throw Error('Invalid paint arrival time');
     if(event.kind==='text')painter.onText(event.now,event.message);
     else if(event.kind==='binary'){
      const raw=atob(event.data),bytes=new Uint8Array(raw.length);
      for(let i=0;i<raw.length;i++)bytes[i]=raw.charCodeAt(i);
      await painter.onBinary(event.now,bytes,event.recordedStamp||null);
     }else if(event.kind!=='tick')throw Error('Invalid paint event');
     painter.tick(event.now);
    }
    let packet=null;
    if(snapshot){
     const bytes=painter.snapshot();
     if(bytes){let raw='';for(let i=0;i<bytes.length;i+=8192)raw+=String.fromCharCode(...bytes.subarray(i,i+8192));packet=btoa(raw);}
    }
    return{packet,feed:{...painter.feed.stats},capture:{...painter.capture.stats},worker:{...painter.stats},
      points:painter.capture.points.n,hist:painter.feed.hist.length,scans:painter.feed.scans.length,frames:painter.feed.frames.length};
   },request);
   const output=JSON.stringify({id:request.id,...result})+'\n';
   if(!process.stdout.write(output))await new Promise(resolve=>process.stdout.once('drain',resolve));
  }
 }finally{
  if(browser)await browser.close();
  await new Promise(resolve=>server.close(resolve));
 }
})().catch(error=>{console.error('Paint worker:',error.message);process.exitCode=1;});
