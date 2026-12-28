const epoch=()=>performance.timeOrigin+performance.now();
const FDV1=0x46445631;
let nextStreamId=0;

function unpack(buffer,receiveMs) {
  if(!(buffer instanceof ArrayBuffer)||buffer.byteLength<36)return null;
  const view=new DataView(buffer),header=view.getUint16(6);
  if(view.getUint32(0)!==FDV1 || header<36 || header>=buffer.byteLength)return null;
  const codec=view.getUint8(4);
  if(codec!==1&&codec!==2)return null;
  return {seq:view.getUint32(8),key:Boolean(view.getUint8(5)&1),codec:codec===1?'h264':'jpeg',
    captureMs:view.getFloat64(12),gatewayIngressMs:view.getFloat64(20),gatewaySendMs:view.getFloat64(28),
    receiveMs,bytes:buffer.byteLength,payload:new Uint8Array(buffer,header)};
}

class ClockEstimate {
  constructor(){this.samples=[];}
  observe(m,c3){
    const {c0,s1,s2}=m;
    if(![c0,s1,s2,c3].every(Number.isFinite)||s2<s1||c3<c0)return;
    const rtt=c3-c0-(s2-s1);
    if(rtt<-.2||rtt>5000)return;
    this.samples.push({at:c3,rtt:Math.max(0,rtt),offset:((s1-c0)+(s2-c3))/2});
    this.samples=this.samples.filter(s=>c3-s.at<30000).slice(-18);
  }
  get best(){return this.samples.reduce((a,b)=>!a||b.rtt<a.rtt?b:a,null);}
  get recentRtt(){
    const recent=this.samples.slice(-5).map(s=>s.rtt).sort((a,b)=>a-b);
    return recent.length?recent[Math.floor(recent.length/2)]:null;
  }
}

async function decodeJpeg(bytes) {
  const blob=new Blob([bytes],{type:'image/jpeg'});
  if(typeof createImageBitmap==='function')return createImageBitmap(blob);
  const url=URL.createObjectURL(blob),image=new Image();
  try{
    await new Promise((ok,fail)=>{image.onload=ok;image.onerror=fail;image.src=url;});
    return image;
  }finally{URL.revokeObjectURL(url);}
}

// One media connection per visible camera. Control and ROS map traffic use
// a separate socket. Every discarded or presented access unit is acknowledged.
export function openVideo({endpoint,profile,codec,paint,state,broken,unsupported,profileCheck,onTopic}) {
  const url=new URL(endpoint);
  url.searchParams.set('profile',profile);url.searchParams.set('codec',codec);
  const socket=new WebSocket(url);socket.binaryType='arraybuffer';
  const streamId=++nextStreamId,clock=new ClockEstimate(),started=performance.now();
  let stopped=false,decoder=null,avc='',needKey=true,lastSeq=null,latestOutput=null,lastKeyRequest=-Infinity;
  let jpegBusy=false,jpegPending=null,ready=null,prior=null,raf=0,firstCapture=null,lastPts=-1,errors=0;
  let totalBytes=0,rxFrames=0,shown=0,lastMessage=started,firstShow=null;
  let targetFps=0,actualProfile=profile,actualCodec=codec,targetBps=0;
  let windowStart=started,bytesWindow=0,framesWindow=0,fps=0,bps=0,lastTransit=null;
  let lastRateAt=started,lastPaint=null;
  const decodeMeta=new Map(),timers=[];
  const send=m=>{if(!stopped&&socket.readyState===WebSocket.OPEN)socket.send(JSON.stringify(m));};
  function ack(m){
    if(m&&!m.acknowledged){m.acknowledged=true;send({op:'ack',seq:m.seq});}
  }
  function release(item){if(item){item.frame.close?.();ack(item.meta);}}
  function resetDecoder(){
    if(decoder){const old=decoder;decoder=null;if(old.state!=='closed')old.close();}
    for(const meta of decodeMeta.values())ack(meta);
    decodeMeta.clear();needKey=true;
  }
  function requestKey(){
    const now=performance.now();
    if(now-lastKeyRequest>500){lastKeyRequest=now;send({op:'keyframe'});}
  }
  function recover(){
    resetDecoder();requestKey();
  }
  function output(meta,frame) {
    if(stopped){frame.close?.();return;}
    if(latestOutput!==null && ((meta.seq-latestOutput)>>>0)>=0x80000000){
      frame.close?.();ack(meta);return;
    }
    latestOutput=meta.seq;
    // Two adjacent pictures sometimes finish in one display interval. Keep
    // at most one extra picture, never wait for a second one before drawing.
    release(prior);prior=ready;ready={frame,meta,decodedAtMs:epoch()};
    if(!raf)raf=requestAnimationFrame(draw);
  }
  function draw(){
    raf=0;
    let item=ready;
    if(prior&&targetFps>=25&&targetFps<=65&&actualCodec==='h264'&&
       ((ready.meta.seq-prior.meta.seq)>>>0)===1&&epoch()-prior.meta.receiveMs<=21){
      item=prior;
      raf=requestAnimationFrame(draw);
    }else{
      release(prior);ready=null;
    }
    prior=null;
    if(stopped||!item){release(item);return;}
    const {frame,meta,decodedAtMs}=item;
    try{
      const width=frame.displayWidth||frame.naturalWidth||frame.width;
      const height=frame.displayHeight||frame.naturalHeight||frame.height;
      paint(frame,width,height);
      const now=performance.now(),presentMs=performance.timeOrigin+now,best=clock.best;
      firstShow??=now;lastPaint=now;framesWindow++;shown++;
      const comparable=best&&Number.isFinite(meta.captureMs)&&Math.abs(meta.gatewayIngressMs-meta.captureMs)<300000;
      const estimate=comparable?presentMs+best.offset-meta.captureMs:null;
      const latencyMs=estimate!==null&&estimate>=-best.rtt/2-1?Math.max(0,estimate):null;
      lastTransit=best?meta.receiveMs+best.offset-meta.gatewaySendMs:null;
      if(now-windowStart>=900){
        const elapsed=(now-windowStart)/1000;fps=framesWindow/elapsed;bps=bytesWindow*8/elapsed;
        framesWindow=0;bytesWindow=0;windowStart=now;lastRateAt=now;
      }
      state({streamId,profile:actualProfile,codec:meta.codec,seq:meta.seq,width,height,
        captureMs:meta.captureMs,gatewayMs:meta.gatewayIngressMs,gatewayIngressMs:meta.gatewayIngressMs,
        gatewaySendMs:meta.gatewaySendMs,receiveMs:meta.receiveMs,decodeSubmittedMs:meta.decodeSubmittedMs??null,decodedAtMs,presentMs,
        clockOffsetMs:best?.offset??null,rttMs:best?.rtt??null,networkRttMs:clock.recentRtt,
        latencyMs,bytes:meta.bytes,rxBytes:totalBytes,rxFrames,presentedFrames:shown,
        fps,bitrateBps:bps,targetFps,targetBps,presentationMethod:'canvas-submit-in-rAF'});
    }finally{release(item);}
  }
  async function startJpeg(meta){
    jpegBusy=true;
    try{
      const frame=await decodeJpeg(meta.payload);
      if(stopped)frame.close?.();else output(meta,frame);
    }catch{ack(meta);}
    finally{
      jpegBusy=false;
      if(!stopped&&jpegPending){const next=jpegPending;jpegPending=null;startJpeg(next);}
    }
  }
  function h264(meta) {
    const gap=lastSeq!==null && meta.seq!==((lastSeq+1)>>>0);
    // A conforming decoder may retain up to sixteen reference/reorder pictures.
    // A small transport ACK window cannot also be the decoder's output window.
    const oldest=decodeMeta.values().next().value;
    const backedUp=decoder?.decodeQueueSize>=8 && oldest && meta.receiveMs-oldest.receiveMs>180;
    if(gap || backedUp || decodeMeta.size>=22){
      resetDecoder();if(!meta.key)requestKey();
    }
    lastSeq=meta.seq;
    if(!avc || (needKey&&!meta.key)){ack(meta);requestKey();return;}
    if(!decoder){
      if(!('VideoDecoder' in window)){ack(meta);unsupported();return;}
      try{
        const instance=new VideoDecoder({
          output:frame=>{
            const entry=decodeMeta.get(frame.timestamp);
            if(instance!==decoder||!entry){frame.close();return;}
            decodeMeta.delete(frame.timestamp);errors=0;output(entry,frame);
          },
          error:e=>{
            if(instance!==decoder||stopped)return;
            if(e.name==='NotSupportedError'||++errors>=3){unsupported();return;}
            recover();
          },
        });
        decoder=instance;
        instance.configure({codec:avc,optimizeForLatency:true});
      }catch{ack(meta);unsupported();return;}
    }
    const duration=Math.round(1e6/(targetFps||30));
    const sourceTime=Number.isFinite(meta.captureMs)?meta.captureMs:meta.receiveMs;
    firstCapture??=sourceTime;
    const pts=Math.round((sourceTime-firstCapture)*1000);
    const timestamp=pts>lastPts?pts:lastPts+duration;
    lastPts=timestamp;
    try{
      meta.decodeSubmittedMs=epoch();
      decodeMeta.set(timestamp,meta);
      decoder.decode(new EncodedVideoChunk({type:meta.key?'key':'delta',timestamp,duration,data:meta.payload}));
      meta.payload=null;
      ack(meta);
      needKey=false;
    }catch{
      if(++errors>=3)unsupported();else recover();
    }
  }
  function ping(){send({op:'ping',c0:epoch()});}
  socket.onopen=()=>{
    ping();for(const ms of [160,400,800])timers.push(setTimeout(ping,ms));
  };
  socket.onmessage=e=>{
    if(stopped)return;
    const received=epoch();lastMessage=performance.now();
    if(typeof e.data==='string'){
      let m;try{m=JSON.parse(e.data);}catch{return;}
      if(m.op==='pong')clock.observe(m,received);
      if(m.op==='video'){
        actualCodec=m.codec;actualProfile=m.profile||profile;targetFps=Number(m.fps)||0;targetBps=Number(m.targetBps)||0;
        if(m.topic)onTopic(m.topic);
      }
      if(m.op==='config'&&/^avc[13]\.[0-9a-f]{6}$/i.test(m.codec)&&m.codec!==avc){
        resetDecoder();avc=m.codec;
      }
      return;
    }
    const meta=unpack(e.data,received);if(!meta)return;
    totalBytes+=meta.bytes;bytesWindow+=meta.payload.byteLength;rxFrames++;
    if(meta.codec==='h264')h264(meta);
    else if(jpegBusy){ack(jpegPending);jpegPending=meta;}
    else startJpeg(meta);
  };
  socket.onerror=()=>{}; // onclose covers transport failures, including failed upgrades.
  socket.onclose=()=>{if(!stopped)broken();};
  const monitor=setInterval(()=>{
    if(stopped)return;
    ping();
    const now=performance.now(),age=now-started;
    if(age>9000 && (!lastPaint || now-lastPaint>9000 || now-lastMessage>9000)){
      if(actualCodec==='h264'&&!shown)unsupported();else broken();return;
    }
    profileCheck({age,firstFrameMs:firstShow===null?null:firstShow-started,
      fps:now-lastRateAt>2200?0:fps,targetFps,rtt:clock.recentRtt,
      transit:lastTransit,shown,rateAge:now-lastRateAt,stalled:lastPaint===null||now-lastPaint>1500});
  },1100);
  return {close(){
    stopped=true;clearInterval(monitor);for(const id of timers)clearTimeout(id);
    cancelAnimationFrame(raf);release(ready);release(prior);ready=prior=null;jpegPending=null;
    resetDecoder();socket.onmessage=null;socket.onclose=null;
    if(socket.readyState<WebSocket.CLOSING)socket.close();
  }};
}
