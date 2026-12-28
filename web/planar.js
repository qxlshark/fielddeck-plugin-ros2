import {action,clamp,drawGoal,element,goalControl,icon,mono,pointerControl,scaleBar,surface} from './shared.js';
import {streetLayer} from './street.js';

const savedViews=new Map();
export const releasePlanar=id=>savedViews.delete(String(id));

function gridImage(data,light,geographic) {
  if(!data?.width || !data.height || !(data.resolution>0) || data.cells.length!==data.width*data.height)return null;
  const c=document.createElement('canvas');c.width=data.width;c.height=data.height;
  const g=c.getContext('2d'),im=g.createImageData(c.width,c.height);
  const stops=geographic ?
    (light?[[233,239,236],[223,233,228],[201,217,209],[163,184,174],[114,141,129]]:[[26,40,42],[31,48,46],[40,63,57],[56,80,69],[78,103,88]]) :
    (light?[[231,239,241],[153,206,207],[94,172,171],[210,178,109],[64,78,83]]:[[26,37,45],[36,78,87],[51,129,138],[176,158,98],[217,210,182]]);
  const lut=Array.from({length:101},(_,i)=>{
    const t=i/25,a=Math.floor(t),b=Math.min(a+1,4);
    return stops[a].map((v,j)=>Math.round(v+(stops[b][j]-v)*(t-a)));
  });
  const unknown=light?[213,217,217]:[47,53,60];
  for(let y=0;y<c.height;y++)for(let x=0;x<c.width;x++){
    const v=data.cells[y*c.width+x],color=v<0?unknown:lut[clamp(v,0,100)];
    const i=4*((c.height-1-y)*c.width+x);
    im.data[i]=color[0];im.data[i+1]=color[1];im.data[i+2]=color[2];im.data[i+3]=255;
  }
  g.putImageData(im,0,0);return c;
}
const rad=Math.PI/180,earth=6378137;
const simOrigin=[31.22222,121.45322];
function coords(lat,lon,origin) {
  const dlon=((lon-origin[1]+540)%360)-180;
  return [dlon*rad*earth*Math.cos(origin[0]*rad),(lat-origin[0])*rad*earth];
}
function geographicCoords(x,y,origin) {
  return [origin[0]+y/(rad*earth),origin[1]+x/(rad*earth*Math.cos(origin[0]*rad))];
}
const heading=(value,n,s)=>(Math.abs(value)).toFixed(5)+'° '+(value>=0?n:s);

export function planarView(type,el,ctx) {
  const gpsMode=type==='gps',local=type==='localCost',costKey=gpsMode?'globalCost':type;
  let cost=null,odom=null,fix=null,origin=null,raster=null,rasterTheme=null;
  let ox=0,oy=0,px=0,py=0,zoom=1,k=1,sw=1,sh=1,simRegistered=false,trace=[];
  const saved=savedViews.get(String(ctx.id));
  if(saved){
    ({px,py,zoom,origin,simRegistered,trace}=saved);
  }
  const s=surface(el,draw),tools=element('div','rv-tools'),mode=element('div','rv-mode');
  let streetMode=false;
  const street=gpsMode?streetLayer(s.root,s.schedule):null;
  const label=element(gpsMode?'button':'span',gpsMode?'rv-mode-button':'rv-mode-label');
  label.innerHTML=icon(gpsMode?'north':'layers')+'<span>'+(gpsMode?'本地地图':local?'局部栅格':'全局栅格')+'</span>';
  if(gpsMode){
    label.type='button';label.title='切换本地地图 / OpenStreetMap 在线街图';
    label.onclick=()=>{
      streetMode=!streetMode;street.show(streetMode);label.lastChild.textContent=streetMode?'街道地图':'本地地图';
      label.setAttribute('aria-pressed',String(streetMode));s.schedule();
    };
  }
  mode.append(label);
  const info=element('span','rv-planar-info');mode.append(info);
  const key=element('div',gpsMode?'rv-gnss-readout':'rv-cost-key');
  if(gpsMode){
    const a=element('a','rv-map-link','OpenStreetMap');a.target='_blank';a.rel='noopener noreferrer';a.title='在 OpenStreetMap 中查看定位';
    a.innerHTML+=icon('external');key.append(element('span','rv-gnss-position','等待定位'),a);
  }else{
    key.innerHTML='<span>代价</span><i></i><span>0 – 100</span>';
  }
  s.root.append(mode,tools,key);
  const magnify=n=>{zoom=clamp(zoom*n,gpsMode ? 0.0002 : 0.05,30);s.schedule();};
  action(tools,'plus','放大',()=>magnify(1.3));action(tools,'minus','缩小',()=>magnify(1/1.3));
  action(tools,'fit',gpsMode?'跟随 GNSS 定位':'适配地图范围',()=>{px=0;py=0;zoom=1;s.schedule();});
  const fromPixel=(x,y)=>[ox+(x-sw*.5-px)/k,oy-(y-sh*.5-py)/k];
  const toPixel=(x,y)=>[sw*.5+px+(x-ox)*k,sh*.5+py-(y-oy)*k];
  const goal=gpsMode?null:goalControl(tools,ctx,(x,y)=>{
    if(!cost){ctx.notify('等待地图后再设置目标点。');return null;}
    if(cost.frame && cost.frame!=='map'){ctx.notify('此栅格使用 '+cost.frame+' 坐标系，请在 map 坐标系的全局地图中设点。');return null;}
    return fromPixel(x,y);
  },p=>{s.root.classList.toggle('rv-picking',p);s.schedule();});
  pointerControl(s.canvas,{zoom:magnify,drag(dx,dy){px+=dx;py+=dy;s.schedule();},click:(x,y)=>goal?.click(x,y)});
  function draw(g,w,h,light){
    sw=w;sh=h;
    const hasGrid=cost&&(!gpsMode||simRegistered);
    let worldW=32,worldH=22;
    if(hasGrid){
      const sizeX=cost.width*cost.resolution,sizeY=cost.height*cost.resolution;
      const a=cost.origin[2]||0,c=Math.cos(a),sn=Math.sin(a);
      [ox,oy]=[cost.origin[0]+(sizeX*c-sizeY*sn)*.5,cost.origin[1]+(sizeX*sn+sizeY*c)*.5];
      worldW=Math.abs(sizeX*c)+Math.abs(sizeY*sn);worldH=Math.abs(sizeX*sn)+Math.abs(sizeY*c);
    }
    if(gpsMode && fix){[ox,oy]=coords(fix.lat,fix.lon,origin);}
    k=zoom*Math.max(.02,Math.min((w-36)/Math.max(1,worldW),(h-58)/Math.max(1,worldH)));
    let streets=false;
    if(streetMode && fix){
      const c=geographicCoords(...fromPixel(w/2,h/2),origin);
      streets=street.position(c[0],c[1],k,w,h);
      if(!streets){
        streetMode=false;street.show(false);label.lastChild.textContent='本地地图';label.setAttribute('aria-pressed','false');
        ctx.notify('街道底图不可用，已显示本地地图。');
      }
    }
    if(hasGrid && !streets && (raster===null || rasterTheme!==light)){
      raster=gridImage(cost,light,gpsMode);rasterTheme=light;
    }
    if(hasGrid && raster && !streets){
      const a=cost.origin[2]||0,c=Math.cos(a),sn=Math.sin(a),t=cost.height*cost.resolution;
      const p=toPixel(cost.origin[0]-sn*t,cost.origin[1]+c*t);
      g.save();g.translate(...p);g.transform(c,-sn,sn,c,0,0);g.imageSmoothingEnabled=false;
      g.drawImage(raster,0,0,cost.width*cost.resolution*k,cost.height*cost.resolution*k);g.restore();
    }
    const b0=fromPixel(0,h),b1=fromPixel(w,0),raw=70/k;
    const pow=10**Math.floor(Math.log10(raw));
    const spacing=(raw/pow<2?2:raw/pow<5?5:10)*pow;
    g.lineWidth=.6;g.strokeStyle=light?'#beced1':'#34434b';g.beginPath();
    for(let x=Math.ceil(b0[0]/spacing)*spacing;x<=b1[0];x+=spacing){
      const p=toPixel(x,0)[0];g.moveTo(p,0);g.lineTo(p,h);
    }
    for(let y=Math.ceil(b0[1]/spacing)*spacing;y<=b1[1];y+=spacing){
      const p=toPixel(0,y)[1];g.moveTo(0,p);g.lineTo(w,p);
    }if(!streets)g.stroke();
    if(gpsMode && fix){
      g.strokeStyle=light||streets?'#187769':'#7cd5bd';g.lineWidth=2;g.beginPath();
      for(let i=0;i<trace.length;i++){const p=toPixel(...trace[i]);if(i)g.lineTo(...p);else g.moveTo(...p);}g.stroke();
      const p=toPixel(...coords(fix.lat,fix.lon,origin));g.lineWidth=1;g.strokeStyle=light||streets?'#279c8e':'#68c8ad';
      g.beginPath();g.arc(...p,12,0,2*Math.PI);g.stroke();g.fillStyle=light||streets?'#127d6f':'#7dddbd';
      g.beginPath();g.arc(...p,5,0,2*Math.PI);g.fill();
      key.firstChild.textContent=heading(fix.lat,'N','S')+'   '+heading(fix.lon,'E','W');
      key.lastChild.href='https://www.openstreetmap.org/?mlat='+fix.lat+'&mlon='+fix.lon+'#map=18/'+fix.lat+'/'+fix.lon;
      if(w>390 && !streets){
        const x=Math.floor(b1[0]/spacing)*spacing,pos=toPixel(x,oy)[0];
        const lon=geographicCoords(x,oy,origin)[1];
        g.fillStyle=light?'#58716d':'#91aba4';g.font=mono;g.textAlign='right';g.fillText(lon.toFixed(5)+'°',pos-3,h-34);g.textAlign='left';
      }
    }else if(!gpsMode && odom && (!cost?.frame || !odom.frame || cost.frame===odom.frame)){
      const p=toPixel(odom.x,odom.y);
      g.save();g.translate(...p);g.rotate(-odom.yaw);g.fillStyle=light?'#12766c':'#9ee6c8';g.strokeStyle=light?'#e3fff7':'#143832';g.lineWidth=1.5;
      g.beginPath();g.moveTo(10,0);g.lineTo(-6,6);g.lineTo(-3,0);g.lineTo(-6,-6);g.closePath();g.fill();g.stroke();g.restore();
    }
    if(goal?.point)drawGoal(g,...toPixel(...goal.point));
    scaleBar(g,13,h-(gpsMode?42:13),k,55,light||streets?'#455c64':'#94a8b4');
    if(h>138 && !streets){
      const y=h-(gpsMode?46:22);g.font=mono;g.fillStyle=light?'#41545d':'#a2b2bc';g.fillText(gpsMode?'N':'Y',w-23,y);
      g.beginPath();g.moveTo(w-20,y-17);g.lineTo(w-23,y-10);g.lineTo(w-17,y-10);g.fill();
    }
  }
  function sample(name,value) {
    if(!value)return;
    if(name===costKey){
      if(cost&&cost.cells===value.cells&&cost.width===value.width&&cost.height===value.height&&
         cost.resolution===value.resolution&&cost.frame===value.frame&&cost.origin.every((n,i)=>value.origin[i]===n)){
        cost=value;return;
      }
      cost=value;raster=null;
      if(!gpsMode){s.wait.hidden=true;info.textContent=Number(value.resolution).toFixed(2)+' m / cell';}
    }
    else if(name==='odom'&&!gpsMode){
      if(odom&&odom.x===value.x&&odom.y===value.y&&odom.yaw===value.yaw&&odom.frame===value.frame)return;
      odom=value;
    }
    else if(name==='gps'&&gpsMode){
      if(value.status<0 || !Number.isFinite(value.lat) || !Number.isFinite(value.lon)){
        fix=null;info.textContent='无有效定位';s.wait.textContent='GNSS 尚未定位';s.wait.hidden=false;key.firstChild.textContent='等待定位';key.lastChild.removeAttribute('href');s.schedule();return;
      }
      fix=value;
      if(!origin){
        const test=coords(fix.lat,fix.lon,simOrigin);
        simRegistered=ctx.extension().mode==='simulation'&&Math.hypot(...test)<60;
        origin=simRegistered?simOrigin:[fix.lat,fix.lon];
      }
      const p=coords(fix.lat,fix.lon,origin);
      if(!trace.length || Math.hypot(p[0]-trace.at(-1)[0],p[1]-trace.at(-1)[1])>.12){
        trace.push(p);if(trace.length>3000)trace.splice(0,300);
      }
      s.wait.hidden=true;info.textContent=Number.isFinite(fix.alt)?'ALT '+fix.alt.toFixed(1)+' m':'定位有效';
    }else return;
    s.schedule();
  }
  for(const k of [costKey,'odom','gps'])sample(k,ctx.getSample(k));
  return {sample,message:m=>goal?.receive(m),resize:s.schedule,destroy(){
    savedViews.set(String(ctx.id),{px,py,zoom,origin,simRegistered,trace});street?.destroy();s.destroy();
  }};
}
