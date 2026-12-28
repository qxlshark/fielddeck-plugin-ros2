import {action,element,icon} from './shared.js';
import {openVideo} from './video-channel.js';
import {jpegOnly,preferredQuality,preferQuality,reportProfile,startingProfile} from './video-profile.js';

export function cameraView(el,ctx) {
  const root=element('div','rv-view rv-camera');
  const canvas=element('canvas','rv-feed');
  canvas.setAttribute('aria-label','ROS 2 前视相机采集画面');canvas.dataset.ready='false';
  const g=canvas.getContext('2d',{alpha:false,desynchronized:true});
  const wait=element('div','rv-wait','正在连接视频…');
  const bar=element('div','rv-camera-bar'),indicator=element('span','rv-stream-state','连接中');
  const clock=element('span','rv-frame-time','--:--:--');
  const select=element('select','rv-video-profile');
  select.title='视频画质';select.setAttribute('aria-label','视频画质');
  for(const [value,name] of [['auto','自动'],['lan','局域网'],['wan','广域网']]){
    const option=element('option','',name);option.value=value;select.append(option);
  }
  const meta=element('div','rv-camera-meta');
  const format=element('span','','—'),dimensions=element('span','','— × —'),fps=element('span','','— fps');
  const rate=element('span','','— kb/s'),delay=element('span','','— ms');
  delay.title='相机 ROS 消息时间戳至浏览器在绘制回调内提交画布的估计延迟';
  rate.title='过去约一秒内接收的视频负载比特率';
  meta.append(format,dimensions,fps,rate,delay);
  let channel=null,alive=true,frozen=false,mode=preferredQuality(),profile=startingProfile(mode);
  let codec=jpegOnly||typeof window.VideoDecoder!=='function'?'jpeg':'h264';
  let retry,attempts=0,bad=0,good=0,holdUntil=0,currentTopic='',lastLabel=0;
  select.value=mode;
  const toggle=action(bar,'pause','冻结图像',()=>{
    frozen=!frozen;toggle.innerHTML=icon(frozen?'play':'pause');
    toggle.title=frozen?'恢复实时图像':'冻结图像';toggle.setAttribute('aria-label',toggle.title);
    if(frozen){stop();status('冻结');}else connect();
  });
  bar.prepend(indicator,clock,select);root.append(canvas,wait,bar,meta);el.append(root);

  function status(label,notice=''){
    indicator.textContent=label;indicator.classList.toggle('rv-live',label==='实时');
    wait.textContent=notice;wait.hidden=!notice;
  }
  function stop(){
    clearTimeout(retry);channel?.close();channel=null;bad=0;good=0;reportProfile(ctx.id,null);
  }
  function switchTo(next) {
    profile=next;connect();
  }
  function adapt(observed) {
    const {age,firstFrameMs,fps,targetFps,rtt,transit,shown,stalled}=observed;
    if(shown && stalled){
      status('等待新帧');meta.title='最近一帧的接收与呈现指标';
    }
    if(mode!=='auto')return;
    if(profile==='lan'){
      if(!shown && age>2800){holdUntil=performance.now()+30000;switchTo('wan');return;}
      if(age<2400 || !shown)return;
      const congested=stalled||rtt>90||transit>180||(targetFps>0 && fps<targetFps*.67);
      bad=congested?bad+1:0;
      if(bad>=3){holdUntil=performance.now()+30000;switchTo('wan');}
    }else{
      // Upgrade after several healthy intervals on this route, with a cooldown
      // after congestion so a tunnel on localhost cannot oscillate every GOP.
      const healthy=firstFrameMs!==null&&(firstFrameMs<2200||age>12000)&&rtt!==null&&rtt<16&&
        transit!==null&&transit<38&&!stalled&&targetFps>0&&fps>=targetFps*.85;
      good=healthy?good+1:0;
      if(good>=5&&performance.now()>holdUntil)switchTo('lan');
    }
  }
  function fallback() {
    if(codec!=='jpeg'){codec='jpeg';connect();}
    else reconnect();
  }
  function reconnect(){
    stop();if(!alive||frozen||document.hidden)return;
    status('重连','视频连接中断，正在重连…');
    retry=setTimeout(connect,Math.min(5000,350*2**Math.min(4,attempts++)));
  }
  function renderFrame(frame,width,height){
    if(canvas.width!==width||canvas.height!==height){canvas.width=width;canvas.height=height;}
    g.drawImage(frame,0,0,width,height);canvas.dataset.ready='true';
  }
  function metric(data){
    attempts=0;
    // UI labels update four times per second. Benchmark consumers see every
    // submitted frame, including its original ROS and gateway timestamps.
    const now=performance.now();
    if(now-lastLabel>=250||indicator.textContent!=='实时'){
      lastLabel=now;status('实时');meta.removeAttribute('title');
      format.textContent=(data.codec==='h264'?'H.264':'JPEG')+' · '+data.profile.toUpperCase();
      dimensions.textContent=data.width+' × '+data.height;
      fps.textContent=data.fps?data.fps.toFixed(1)+' fps':'— fps';
      rate.textContent=data.bitrateBps>=1e6?(data.bitrateBps/1e6).toFixed(2)+' Mb/s':data.bitrateBps?(data.bitrateBps/1000).toFixed(0)+' kb/s':'— kb/s';
      delay.textContent=data.latencyMs===null?'等待对时':Math.round(data.latencyMs)+' ms';
      delay.title=data.latencyMs===null?'需要可比较的 ROS 与网关时钟':'采集至画布提交估计值，最低往返时延 '+data.rttMs.toFixed(1)+' ms';
      if(Number.isFinite(data.captureMs))clock.textContent=new Date(data.captureMs).toLocaleTimeString('en-GB',{hour12:false});
    }
    root.dataset.codec=data.codec;root.dataset.profile=data.profile;
    window.dispatchEvent(new CustomEvent('fielddeck:video-frame',{detail:{paneId:ctx.id,mode,...data}}));
  }
  function connect(){
    stop();if(!alive||frozen||document.hidden)return;
    if(ctx.fault()){status('离线','ROS 2 执行器已停止');return;}
    reportProfile(ctx.id,profile);
    status('连接中',canvas.dataset.ready==='true'?'':'正在连接视频…');
    root.dataset.profile=profile;
    const endpoint=ctx.url(ctx.extension().video.path);
    channel=openVideo({endpoint,profile,codec,paint:renderFrame,state:metric,broken:reconnect,unsupported:fallback,
      profileCheck:adapt,onTopic:topic=>{currentTopic=topic;ctx.setTopic?.(topic);}});
  }
  select.onchange=()=>{
    mode=select.value;preferQuality(mode);holdUntil=0;profile=startingProfile(mode);
    codec=jpegOnly||typeof window.VideoDecoder!=='function'?'jpeg':'h264';connect();
  };
  function visibility(){if(document.hidden){stop();if(!frozen)status('已暂停');}else if(!frozen)connect();}
  document.addEventListener('visibilitychange',visibility);
  connect();
  return {topic:()=>currentTopic,message(m){
    if(m.op==='ros2.fault'){stop();status('离线','ROS 2 执行器已停止');}
  },destroy(){
    alive=false;stop();document.removeEventListener('visibilitychange',visibility);root.remove();
  }};
}
