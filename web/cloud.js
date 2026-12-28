import {action,clamp,drawGoal,element,goalControl,icon,mono,pointerControl,surface} from './shared.js';

// Height palettes share the same domain in both themes. RGB lookup keeps per-point work small.
function palette(stops) {
  return Array.from({length:64},(_,i)=>{
    const t=i*(stops.length-1)/63,a=Math.floor(t),b=Math.min(a+1,stops.length-1);
    return 'rgb('+stops[a].map((v,c)=>Math.round(v+(t-a)*(stops[b][c]-v))).join(',')+')';
  });
}
const night=palette([[42,116,173],[28,177,189],[64,214,181],[167,221,117],[244,211,105]]);
const day=palette([[31,92,160],[21,138,165],[16,156,133],[83,151,65],[162,125,32]]);
const initial={a:.56,b:.61,zoom:1,px:0,py:0,top:false};
const poses=new Map();
export const releaseCloud=id=>poses.delete(String(id));

export function cloudView(type,el,ctx) {
  const scan=type==='lidar';
  let data=null,odom=null,bounds=null,project=null,unproject=null,buckets=[];
  const pointLayer=scan?null:document.createElement('canvas');
  let layerKey=null,layerData=null;
  const saved=poses.get(String(ctx.id));
  const cam={...initial,...saved?.cam};
  let framed=saved?.framed??true;
  bounds=saved?.bounds||null;
  let projected=saved?.projected||null;
  const s=surface(el,draw);
  s.canvas.setAttribute('aria-label',scan?'实时激光点云，拖动旋转，按 Shift 拖动平移':'全局三维点云地图，拖动旋转，按 Shift 拖动平移');
  const modes=element('div','rv-mode');
  const mode=element('button','rv-mode-button');
  mode.type='button';mode.innerHTML=icon('cube')+'<span>'+(cam.top?'俯视图':'三维视图')+'</span>';
  mode.title='切换三维 / 俯视视图';
  mode.addEventListener('click',()=>{
    cam.top=!cam.top;mode.lastChild.textContent=cam.top?'俯视图':'三维视图';s.schedule();
  });modes.append(mode);
  const metric=element('span','rv-point-count','— pts');modes.append(metric);
  const tools=element('div','rv-tools');
  const zoom=n=>{framed=false;cam.zoom=clamp(cam.zoom*n,.15,15);s.schedule();};
  action(tools,'plus','放大',()=>zoom(1.25));action(tools,'minus','缩小',()=>zoom(.8));
  action(tools,'fit','适配点云范围',()=>{
    Object.assign(cam,initial);framed=true;bounds=extent(data?.points);projected=null;mode.lastChild.textContent='三维视图';s.schedule();
  });
  const goal=scan?null:goalControl(tools,ctx,(x,y)=>{
    if(!data?.points?.length){ctx.notify('等待全局点云后再设置目标点。');return null;}
    if(data.frame && data.frame!=='map'){ctx.notify('目标点需要 map 坐标系。');return null;}
    return unproject?.(x,y);
  },active=>{
    s.root.classList.toggle('rv-picking',active);s.schedule();
  });
  const legend=element('div','rv-height-key');
  const legendName=element('span','','高度 Z');legend.append(legendName);
  legend.append(element('span','rv-colorbar'),element('span','rv-height-range','0 — 5 m'));
  s.root.append(modes,tools,legend);
  pointerControl(s.canvas,{
    zoom,click:(x,y)=>goal?.click(x,y),
    drag(dx,dy,pan){
      framed=false;
      if(pan || cam.top){cam.px+=dx;cam.py+=dy;}
      else {cam.a+=dx*.009;cam.b=clamp(cam.b-dy*.007,.10,1.48);}
      s.schedule();
    }
  });
  function extent(points) {
    if(!points?.length)return null;
    let x0=Infinity,y0=Infinity,x1=-Infinity,y1=-Infinity,z1=.1;
    for(const [x,y,z] of points){x0=Math.min(x0,x);x1=Math.max(x1,x);y0=Math.min(y0,y);y1=Math.max(y1,y);z1=Math.max(z1,z);}
    return {cx:(x0+x1)*.5,cy:(y0+y1)*.5,dx:Math.max(x1-x0,4),dy:Math.max(y1-y0,4),dz:z1};
  }
  function draw(g,w,h,light) {
    const b=bounds||{cx:0,cy:0,dx:20,dy:16,dz:4};
    const angle=cam.top?0:cam.a,pitch=cam.top?Math.PI/2:cam.b;
    const ca=Math.cos(angle),sa=Math.sin(angle),sp=Math.sin(pitch),cp=Math.cos(pitch);
    if(data?.points?.length && (!projected||projected.angle!==angle||projected.pitch!==pitch)){
      let u0=Infinity,u1=-Infinity,v0=Infinity,v1=-Infinity;
      for(const [x,y,z] of data.points){
        const dx=x-b.cx,dy=y-b.cy,u=ca*dx-sa*dy,v=sp*(sa*dx+ca*dy)+cp*z;
        u0=Math.min(u0,u);u1=Math.max(u1,u);v0=Math.min(v0,v);v1=Math.max(v1,v);
      }
      projected={angle,pitch,width:u1-u0,height:v1-v0,u:(u0+u1)/2,v:(v0+v1)/2};
    }
    const range=projected||{width:b.dx,height:b.dy,u:0,v:b.dz/2};
    const k=Math.max(.01,Math.min((w-48)/Math.max(2,range.width),(h-64)/Math.max(2,range.height)))*cam.zoom;
    const sx=w*.5+cam.px-k*range.u,sy=h*.52+cam.py+k*range.v;
    project=(x,y,z=0)=>[sx+k*(ca*(x-b.cx)-sa*(y-b.cy)),sy-k*(sp*(sa*(x-b.cx)+ca*(y-b.cy))+cp*z)];
    unproject=(x,y)=>{
      const u=(x-sx)/k,v=(sy-y)/(sp*k);
      return [b.cx+ca*u+sa*v,b.cy-sa*u+ca*v];
    };
    const gridExtent=Math.min(800,Math.max(w,h)/(k*Math.max(.25,sp))*1.2);
    const ideal=22/k,unit=10**Math.floor(Math.log10(ideal));
    const step=unit*(ideal/unit>5?10:ideal/unit>2?5:ideal/unit>1?2:1);
    for(let level=0;level<2;level++){
      const spacing=level===0?step:5*step;
      g.strokeStyle=light?(level===0?'#dce4e6':'#c9d5d8'):(level===0?'#1e2a32':'#2a3942');
      g.lineWidth=level===0?.65:.85;g.beginPath();
      for(let x=Math.floor((b.cx-gridExtent)/spacing)*spacing;x<=b.cx+gridExtent;x+=spacing){
        const a=project(x,b.cy-gridExtent),d=project(x,b.cy+gridExtent);g.moveTo(...a);g.lineTo(...d);
      }
      for(let y=Math.floor((b.cy-gridExtent)/spacing)*spacing;y<=b.cy+gridExtent;y+=spacing){
        const a=project(b.cx-gridExtent,y),d=project(b.cx+gridExtent,y);g.moveTo(...a);g.lineTo(...d);
      }g.stroke();
    }
    if(scan && data){
      g.strokeStyle=light?'#9ebabc':'#35505a';g.lineWidth=.9;
      for(const r of [2,5,10,15,20]){
        g.beginPath();for(let i=0;i<=72;i++){const a=2*Math.PI*i/72,p=project(r*Math.cos(a),r*Math.sin(a));if(i)g.lineTo(...p);else g.moveTo(...p);}g.stroke();
      }
    }
    if(data?.points?.length){
      const viewKey=[s.canvas.width,s.canvas.height,w,h,angle,pitch,k,sx,sy,light].join('|');
      // Odometry changes the marker between map updates. Reuse the projected map
      // so moving the robot does not repaint thousands of points on every pose.
      if(!pointLayer||layerData!==data||layerKey!==viewKey){
        const target=pointLayer?pointLayer.getContext('2d'):g;
        if(pointLayer){
          pointLayer.width=s.canvas.width;pointLayer.height=s.canvas.height;
          target.setTransform(g.getTransform());layerData=data;layerKey=viewKey;
        }
        const colors=light?day:night,dot=clamp(k*.068,1.3,3.4);
        for(let shade=0;shade<buckets.length;shade++){
          target.fillStyle=colors[shade];
          for(const [x,y,z] of buckets[shade]){
            const dx=x-b.cx,dy=y-b.cy;
            const u=sx+k*(ca*dx-sa*dy),v=sy-k*(sp*(sa*dx+ca*dy)+cp*z);
            if(u>=0&&u<w&&v>=0&&v<h)target.fillRect(u,v,dot,dot);
          }
        }
      }
      if(pointLayer)g.drawImage(pointLayer,0,0,w,h);
      if(scan)drawRobot(g,0,0,0,k,light,data.frame||'sensor');
      else if(odom && (!data.frame||odom.frame===data.frame))drawRobot(g,odom.x,odom.y,odom.yaw,k,light,'base_link');
      if(goal?.point){const p=project(...goal.point);drawGoal(g,...p);}
    }
    const ox=28,oy=h-25,len=16;
    g.lineWidth=1.4;g.font='10px Consolas, monospace';
    for(const [dx,dy,c,label] of [[ca,-sp*sa,'#de826d','X'],[-sa,-sp*ca,'#72c19b','Y'],[0,-cp,'#63a8d0','Z']]){
      if(Math.hypot(dx,dy)<.15)continue;
      const x=ox+dx*len,y=oy+dy*len;
      g.strokeStyle=c;g.fillStyle=c;g.beginPath();g.moveTo(ox,oy);g.lineTo(x,y);g.stroke();
      g.fillText(label,x+(dx<-.3?-7:2),y+(dy>0?7:-1));
    }
  }
  function drawRobot(g,x,y,yaw,k,light,label) {
    const center=project(x,y,.12),front=project(x+Math.cos(yaw),y+Math.sin(yaw),.12);
    const head=Math.atan2(front[1]-center[1],front[0]-center[0]);
    g.save();g.translate(...center);g.rotate(head);
    const r=clamp(k*.39,5,10);
    g.fillStyle=light?'#096f65':'#a7f5dd';g.strokeStyle=light?'#fff':'#153a35';g.lineWidth=1.5;
    g.beginPath();g.moveTo(r+3,0);g.lineTo(-r,r*.7);g.lineTo(-r*.53,0);g.lineTo(-r,-r*.7);g.closePath();g.fill();g.stroke();g.restore();
    if(s.root.clientWidth>310){
      g.fillStyle=light?'#264b43':'#c5e6dc';g.font=mono;
      g.fillText(label,center[0]+10,center[1]-10);
    }
  }
  function sample(key,value) {
    if(key===type && value){
      if(data?.points===value.points&&data.total===value.total&&data.frame===value.frame){data=value;return;}
      data=value;
      if(!bounds || framed){bounds=extent(data.points)||bounds;projected=null;}
      buckets=Array.from({length:64},()=>[]);
      for(const p of data.points||[])buckets[clamp(Math.round(p[2]*12.6),0,63)].push(p);
      const count=data.points?.length??0;
      metric.textContent=count.toLocaleString()+' pts';
      metric.title=value.total>count?'显示 '+count.toLocaleString()+' / '+value.total.toLocaleString()+' 个点':'当前显示点数';
      s.wait.hidden=Boolean(count);
    }
    else if(key==='odom'){
      if(scan || !value || (odom && odom.x===value.x && odom.y===value.y && odom.yaw===value.yaw && odom.frame===value.frame))return;
      odom=value;
    }
    else return;
    s.schedule();
  }
  sample(type,ctx.getSample(type));sample('odom',ctx.getSample('odom'));
  return {sample,message:m=>goal?.receive(m),destroy(){
    poses.set(String(ctx.id),{cam:{...cam},bounds,framed,projected});s.destroy();
  },resize:s.schedule};
}
