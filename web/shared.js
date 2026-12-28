const paths = {
  plus:'M12 5v14M5 12h14',minus:'M5 12h14',
  fit:'M8 4H4v4m12-4h4v4M4 16v4h4m12-4v4h-4',
  target:'M12 2v4m0 12v4M2 12h4m12 0h4 M18 12a6 6 0 1 1-12 0 6 6 0 1 1 12 0Z',
  cube:'m12 3 8 4.5v9L12 21l-8-4.5v-9L12 3Zm0 9 8-4.5M12 12 4 7.5m8 4.5v9',
  layers:'m3 8 9-5 9 5-9 5-9-5Zm0 5 9 5 9-5m-18 5 9 5 9-5',
  north:'m12 3 6 17-6-4-6 4 6-17Z',
  external:'M13 4h7v7m-9 2 9-9M9 5H4v15h15v-5',
  pause:'M8 5v14m8-14v14',play:'m7 4 12 8-12 8V4Z',
};
export function icon(name) {
  return '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="'+paths[name]+'"/></svg>';
}
export function element(tag,cls,body) {
  const e=document.createElement(tag);
  if(cls) e.className=cls;
  if(body!==undefined) e.textContent=body;
  return e;
}
export function action(parent,name,title,fn) {
  const btn=element('button','rv-button');
  btn.type='button';btn.title=title;btn.setAttribute('aria-label',title);
  btn.innerHTML=icon(name);
  btn.addEventListener('click',fn);
  parent.append(btn);
  return btn;
}
export const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
export const mono='11px "Cascadia Code", Consolas, monospace';
export const lightTheme=()=>document.documentElement.dataset.theme==='light';
export function surface(el,draw) {
  const root=element('div','rv-view rv-plot');
  const canvas=element('canvas','rv-canvas');
  const wait=element('span','rv-wait','等待 ROS 2 数据…');
  root.append(canvas,wait);el.append(root);
  const g=canvas.getContext('2d');
  let raf=0,alive=true;
  function render() {
    raf=0;
    const w=root.clientWidth,h=root.clientHeight;
    if(!w || !h || !alive) return;
    const dpr=Math.min(window.devicePixelRatio||1,2);
    if(canvas.width!==Math.round(w*dpr) || canvas.height!==Math.round(h*dpr)) {
      canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);
    }
    g.setTransform(dpr,0,0,dpr,0,0);
    g.clearRect(0,0,w,h);
    draw(g,w,h,lightTheme());
  }
  const schedule=()=>{if(alive&&!raf)raf=requestAnimationFrame(render);};
  const theme=new MutationObserver(schedule);theme.observe(document.documentElement,{attributes:true,attributeFilter:['data-theme']});
  schedule();
  return {root,canvas,wait,schedule,destroy(){alive=false;cancelAnimationFrame(raf);theme.disconnect();root.remove();}};
}
export function pointerControl(canvas,{drag,click,zoom}) {
  let active=null;
  canvas.addEventListener('pointerdown',e=>{
    if(active || (e.button!==0 && e.button!==1 && e.button!==2))return;
    active={id:e.pointerId,x:e.clientX,y:e.clientY,firstX:e.clientX,firstY:e.clientY,moved:false,pan:e.shiftKey || e.button!==0};
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener('pointermove',e=>{
    if(active?.id!==e.pointerId)return;
    const dx=e.clientX-active.x,dy=e.clientY-active.y;
    if(Math.hypot(e.clientX-active.firstX,e.clientY-active.firstY)>3)active.moved=true;
    if(active.moved)drag(dx,dy,active.pan);
    if(active.moved){active.x=e.clientX;active.y=e.clientY;}
  });
  canvas.addEventListener('pointerup',e=>{
    if(active?.id!==e.pointerId)return;
    const r=canvas.getBoundingClientRect();
    if(!active.moved && e.button===0)click(e.clientX-r.left,e.clientY-r.top);
    active=null;
  });
  canvas.addEventListener('lostpointercapture',()=>{active=null;});
  canvas.addEventListener('contextmenu',e=>e.preventDefault());
  canvas.addEventListener('wheel',e=>{
    e.preventDefault();zoom(Math.exp(-clamp(e.deltaY,-250,250)*.0018));
  },{passive:false});
}
export function goalControl(root,ctx,getWorld,onChange) {
  if(!ctx.can('ros2.drive'))return null;
  let picking=false,goal=null;
  function setPicking(active) {
    picking=active;
    button.setAttribute('aria-pressed',String(picking));
    onChange(picking);
  }
  const button=action(root,'target','设置导航目标点',()=>{
    if(ctx.canDrive())setPicking(!picking);
  });
  button.disabled=!ctx.canDrive();
  return {
    get point(){return goal;},
    receive(m){
      if(m.op==='goal'){goal=[m.x,m.y];onChange(picking);}
      if(m.op==='ros2.fault'){button.disabled=true;setPicking(false);}
    },
    click(x,y){
      if(!picking||ctx.signal.aborted||!ctx.canDrive())return;
      const p=getWorld(x,y);
      if(!p || !Number.isFinite(p[0]+p[1]))return;
      ctx.sendGoal(p[0],p[1]);
      setPicking(false);
    }
  };
}
export function drawGoal(g,x,y) {
  g.save();g.strokeStyle='#f3ab52';g.fillStyle='#f3ab52';g.lineWidth=1.6;
  g.beginPath();g.ellipse(x,y,7,3.5,0,0,2*Math.PI);g.stroke();
  g.beginPath();g.moveTo(x,y);g.lineTo(x,y-19);g.stroke();
  g.beginPath();g.moveTo(x,y-19);g.lineTo(x+10,y-16);g.lineTo(x,y-12);g.fill();g.restore();
}
export function scaleBar(g,x,y,pixelsPerMeter,max=76,color='#9cabb4') {
  const ideal=max/pixelsPerMeter,order=10**Math.floor(Math.log10(ideal));
  const amount=[5,2,1].find(n=>n*order<=ideal)*order;
  const width=amount*pixelsPerMeter;
  g.save();g.strokeStyle=color;g.fillStyle=color;g.lineWidth=1;g.font=mono;
  g.beginPath();g.moveTo(x,y-4);g.lineTo(x,y);g.lineTo(x+width,y);g.lineTo(x+width,y-4);g.stroke();
  g.fillText(Number(amount.toPrecision(3))+' m',x,y-7);g.restore();
}
