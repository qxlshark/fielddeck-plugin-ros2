// Measure actual displayed frames on the operator PC. Arguments:
// URL output.json [measurement seconds]. Run video_scene_probe.py on the isolated simulator.
import {spawn,execFileSync} from 'node:child_process';
import {existsSync,mkdtempSync,readFileSync,realpathSync,rmSync,writeFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {basename,dirname,join} from 'node:path';
import {X509Certificate,createHash} from 'node:crypto';
import {createInterface} from 'node:readline';
import {pathToFileURL} from 'node:url';
import {delayedLink} from './video_link.mjs';

const fielddeckDir=process.env.FIELDDECK_DIR;
const loginModule=fielddeckDir?pathToFileURL(join(fielddeckDir,'checks','browser_login.mjs')).href:'./browser_login.mjs';
const {signIn}=await import(loginModule);

const [url,file,secondsArg='30']=process.argv.slice(2);
if(!url||!file)throw Error('Expected an HTTPS URL and an output JSON path');
const seconds=Number(secondsArg),host=process.env.FIELDDECK_SSH_HOST||process.env.ROBOT_SSH_HOST;
if(!process.env.BENCH_CERT&&!host)throw Error('Set FIELDDECK_SSH_HOST (legacy: ROBOT_SSH_HOST) or BENCH_CERT');
const clockHost=process.env.BENCH_CLOCK_HOST||host;
const epoch=()=>performance.timeOrigin+performance.now();
const sleep=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function clockSample(){
  const code="python3 -uc 'import sys,time; print(\"ready\"); [print(time.time_ns()) for line in sys.stdin]'";
  const p=spawn('ssh',['-T','-o','BatchMode=yes',clockHost,code],{stdio:['pipe','pipe','inherit'],windowsHide:true});
  const lines=createInterface({input:p.stdout})[Symbol.asyncIterator](),samples=[];
  const timer=setTimeout(()=>p.kill(),15000);
  try{
    if((await lines.next()).value!=='ready')throw Error('SSH clock calibration failed');
    for(let i=0;i<24;i++){
      const send=epoch();p.stdin.write('\n');
      const server=Number((await lines.next()).value)/1e6,receive=epoch();
      if(!Number.isFinite(server))throw Error('Invalid clock reply');
      samples.push({offset:server-(send+receive)/2,rtt:receive-send});
    }
    return samples.sort((a,b)=>a.rtt-b.rtt);
  }finally{clearTimeout(timer);p.stdin.end();}
}

// Inject before the app creates its sockets. Observe only, including during warm-up.
function instrument(legacyTelemetry){
  const now=()=>performance.timeOrigin+performance.now(),frames=[],rx=[],events=[],decoded=[],legacy=new Map();
  const telemetry={packets:0,packed:0};
  window.videoBench={frames,rx,events,decoded,telemetry};
  // The measuring browser must not send commands, even with a gamepad attached.
  Object.defineProperty(navigator,'getGamepads',{value:()=>[]});
  let lastSrc,scheduled=false;
  window.WebSocket=class extends WebSocket{
    send(data){
      if(typeof data==='string'){
        const message=JSON.parse(data);
        if(['cmd','stop','goal'].includes(message.op))throw Error('Video measurements cannot issue motion commands');
        if(legacyTelemetry&&message.op==='subscribe')data=JSON.stringify({...message,packed:false});
      }
      super.send(data);
    }
    constructor(...args){
      super(...args);
      const media=new URL(this.url).pathname==='/video';
      if(media){
        events.push([now(),'connect',this.url]);
        this.addEventListener('close',e=>events.push([now(),'close',e.code]));
      }
      this.addEventListener('message',({data})=>{
        const at=now();
        if(!media){
          telemetry.packets++;
          if(typeof data!=='string')telemetry.packed++;
        }
        if(typeof data==='string'){
          if(media){
            const m=JSON.parse(data);if(['video','config','error'].includes(m.op))events.push([at,m]);
            return;
          }
          if(!data.startsWith('{"op":"sample","key":"camera"'))return;
          const {data:frame}=JSON.parse(data);
          const meta={captureMs:frame.stamp*1000,receiveMs:at,bytes:data.length,
            codec:'jpeg-base64',distinct:lastSrc!==frame.src};
          lastSrc=frame.src;legacy.set(frame.src,meta);rx.push([at,data.length]);
          if(legacy.size>8)legacy.delete(legacy.keys().next().value);
        }else if(new URL(this.url).pathname==='/video'){
          rx.push([at,data.byteLength??data.size]);
        }
      });
    }
  };
  if(window.VideoDecoder){
    window.VideoDecoder=class extends VideoDecoder{
      constructor(init){super({...init,
        output:frame=>{decoded.push(now());init.output(frame);},
        error:e=>{events.push([now(),'decoderError',e.name,e.message]);init.error(e);}
      });}
      configure(config){events.push([now(),'configure',config]);super.configure(config);}
    };
  }
  new MutationObserver(changes=>{
    if(scheduled||!changes.some(c=>c.target.matches('img.rv-feed')))return;
    scheduled=true;requestAnimationFrame(()=>{
      scheduled=false;const img=document.querySelector('img.rv-feed'),meta=img&&legacy.get(img.src);
      if(meta&&img.complete&&img.naturalWidth){
        frames.push({...meta,width:img.naturalWidth,height:img.naturalHeight,presentMs:now()});
      }
    });
  }).observe(document,{attributes:true,attributeFilter:['src'],subtree:true});
  window.addEventListener('fielddeck:video-frame',e=>{
    const {captureMs,gatewayIngressMs,gatewaySendMs,receiveMs,decodedAtMs,presentMs,
      profile,codec,width,height,bytes,seq,rttMs,networkRttMs,clockOffsetMs}=e.detail;
    frames.push({captureMs,gatewayIngressMs,gatewaySendMs,receiveMs,decodedAtMs,presentMs,
      profile,codec,width,height,bytes,seq,rttMs,networkRttMs,clockOffsetMs});
  });
}

const executable=[process.env.CHROME,'C:/Program Files/Google/Chrome/Application/chrome.exe',
  '/usr/bin/chromium'].find(p=>p&&existsSync(p));
if(!executable)throw Error('Set CHROME to the Chromium executable');
const pem=process.env.BENCH_CERT?readFileSync(process.env.BENCH_CERT):
  execFileSync('ssh',['-o','BatchMode=yes',host,'cat ~/.config/fielddeck/server.crt 2>/dev/null || cat ~/.config/robot-console/server.crt'],{windowsHide:true});
const pin=createHash('sha256').update(new X509Certificate(pem).publicKey.export({type:'spki',format:'der'})).digest('base64');
const root=realpathSync(tmpdir()),profile=mkdtempSync(join(root,'fielddeck-video-'));
const target=new URL(url),emulation=process.env.BENCH_LINK?.split(',').map(Number);
if(emulation&&target.hostname!=='127.0.0.1')throw Error('Link emulation requires a loopback SSH forward');
const link=emulation?await delayedLink(Number(target.port),...emulation):null;
if(link)target.port=link.port;
const unlocked=process.env.BENCH_UNLOCK_CHROME==='1';
const desktop=process.env.BENCH_DESKTOP_COMPOSITOR==='1';
const presentation=desktop?['--window-position=-16000,-16000','--disable-backgrounding-occluded-windows']:['--headless=new'];
const browser=spawn(executable,[...presentation,'--incognito','--remote-debugging-pipe','--no-first-run',
  ...(unlocked?['--disable-frame-rate-limit','--disable-gpu-vsync']:[]),
  '--disable-extensions','--disable-background-networking','--disable-sync','--no-proxy-server',
  '--window-size=1440,900','--ignore-certificate-errors-spki-list='+pin,'--user-data-dir='+profile,'about:blank'],
  {stdio:['ignore','ignore','ignore','pipe','pipe'],windowsHide:true});
const exited=new Promise(resolve=>browser.once('close',resolve));
let serial=0,buffer='',session;
const pending=new Map(),errors=[];
function rpc(method,params={}){
  return new Promise((resolve,reject)=>{
    const id=++serial;
    const timer=setTimeout(()=>{pending.delete(id);reject(Error('CDP timeout '+method));},12000);
    pending.set(id,msg=>{clearTimeout(timer);msg.error?reject(Error(msg.error.message)):resolve(msg.result);});
    browser.stdio[3].write(JSON.stringify({id,method,params,sessionId:session})+'\0');
  });
}
browser.stdio[4].setEncoding('utf8');
browser.stdio[4].on('data',chunk=>{
  buffer+=chunk;let end;
  while((end=buffer.indexOf('\0'))>=0){
    const msg=JSON.parse(buffer.slice(0,end));buffer=buffer.slice(end+1);
    if(msg.id){pending.get(msg.id)?.(msg);pending.delete(msg.id);}
    if(msg.method==='Runtime.exceptionThrown')errors.push(msg.params.exceptionDetails.exception?.description);
  }
});
async function js(expression){
  const reply=await rpc('Runtime.evaluate',{expression,returnByValue:true});
  if(reply.exceptionDetails)throw Error(reply.exceptionDetails.text);
  return reply.result.value;
}
try{
  const calibrationStart=await clockSample();
  const info=(await rpc('Target.getTargets')).targetInfos.find(t=>t.type==='page');
  session=(await rpc('Target.attachToTarget',{targetId:info.targetId,flatten:true})).sessionId;
  await rpc('Page.enable');await rpc('Runtime.enable');
  const legacyTelemetry=process.env.BENCH_JSON_TELEMETRY==='1';
  await rpc('Page.addScriptToEvaluateOnNewDocument',{source:'('+instrument.toString()+')('+legacyTelemetry+')'});
  await rpc('Page.navigate',{url:target.href});await signIn(js);
  let ready=false;
  for(let i=0;i<90;i++){
    await sleep(250);
    if(await js('window.videoBench?.frames.length>=4')){ready=true;break;}
  }
  if(!ready)throw Error('No displayed frames: '+(await js('document.body.innerText.slice(-1500)'))+' '+errors.join(', '));
  await sleep(4500);
  const start=await js('(()=>{const m=videoBench.telemetry;m.packets=m.packed=0;return performance.timeOrigin+performance.now()})()');
  await sleep(seconds*1000);
  const data=await js('({end:performance.timeOrigin+performance.now(),frames:videoBench.frames,rx:videoBench.rx,decoded:videoBench.decoded,telemetry:videoBench.telemetry,events:videoBench.events,secure:isSecureContext,panes:document.querySelectorAll(".pane").length,ua:navigator.userAgent})');
  const calibrationEnd=await clockSample();
  const {end}=data,frames=data.frames.filter(f=>f.presentMs>=start&&f.presentMs<end);
  const rx=data.rx.filter(([at])=>at>=start&&at<end);
  const duration=(end-start)/1000,offset=(calibrationStart[0].offset+calibrationEnd[0].offset)/2;
  const quant=(values,q)=>{
    const v=values.toSorted((a,b)=>a-b),index=q*(v.length-1),low=Math.floor(index);
    return v[low]+(index-low)*(v[Math.min(low+1,v.length-1)]-v[low]);
  };
  const delays=frames.map(f=>f.presentMs+offset-f.captureMs);
  const result={url,emulation,unlocked,desktop,start,end,duration,panes:data.panes,ua:data.ua,offset,
    legacyTelemetry,telemetry:data.telemetry,
    decoded:data.decoded.filter(t=>t>=start&&t<end),
    calibrationStart,calibrationEnd,frames,rx,events:data.events,secure:data.secure,errors};
  writeFileSync(file,JSON.stringify(result)+'\n');
  const gaps=rx.slice(1).map(([t],i)=>t-rx[i][0]);
  console.log(JSON.stringify({file,frames:frames.length,fps:frames.length/duration,
    receiveFps:rx.length/duration,decodeFps:result.decoded.length/duration,packedSamples:data.telemetry.packed,
    over50ms:gaps.filter(v=>v>50).length,maxGapMs:gaps.length?gaps.reduce((a,b)=>Math.max(a,b)):null,
    size:[frames[0]?.width,frames[0]?.height],codec:frames[0]?.codec,rxMbps:rx.reduce((s,r)=>s+r[1],0)*8/duration/1e6,
    latencyP50:quant(delays,.5),latencyP95:quant(delays,.95),bestLanClockRtt:calibrationStart[0].rtt,errors}));
  if(errors.length||!frames.length)throw Error('Measured page reported an error');
  const screenshot=process.env.BENCH_SCREENSHOT;
  if(screenshot){
    const image=await rpc('Page.captureScreenshot',{format:'png'});
    writeFileSync(screenshot,Buffer.from(image.data,'base64'));
  }
  if(process.env.BENCH_CAMERA_CONTROLS==='1'){
    const check=async(predicate,label)=>{
      for(let i=0;i<60;i++){if(await js(predicate))return;await sleep(150);}
      throw Error(label);
    };
    await js("document.querySelector('[aria-label=\"冻结图像\"]').click()");
    await check("videoBench.events.at(-1)?.[1]==='close'",'Freeze did not close the media connection');
    const stopped=await js('videoBench.frames.length');
    await sleep(600);
    if(await js('videoBench.frames.length')!==stopped)throw Error('Frozen camera still drew frames');
    await js("document.querySelector('[aria-label=\"恢复实时图像\"]').click()");
    await check('videoBench.frames.length>'+stopped,'Resume failed');
    const fold="document.querySelector('[data-type=\"camera\"] .fold').click()";
    await js(fold);
    await check("!document.querySelector('.rv-feed') && videoBench.events.at(-1)?.[1]==='close'",'Fold did not release the camera');
    await js(fold);
    await check("document.querySelector('.rv-feed')?.dataset.ready==='true'",'Unfold did not restore stream');
    console.log('PASS freeze, resume, fold and unfold on the live camera');
  }
}finally{
  await rpc('Browser.close').catch(()=>browser.kill());await exited;
  link?.close();
  const target=realpathSync(profile);
  if(dirname(target)===root&&/^fielddeck-video-[a-z0-9]+$/i.test(basename(target)))
    rmSync(target,{recursive:true,force:true,maxRetries:4,retryDelay:250});
}
