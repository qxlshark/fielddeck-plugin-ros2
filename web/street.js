import {clamp,element} from './shared.js';

// Request only the tiles visible in the active street layer. Browser HTTP caching
// honours the provider's cache headers. The local ROS map needs no network.
export function streetLayer(root,redraw) {
  const layer=element('div','rv-street');
  const copyright=element('a','rv-attribution','© OpenStreetMap contributors');
  copyright.href='https://www.openstreetmap.org/copyright';copyright.target='_blank';copyright.rel='noopener noreferrer';
  root.prepend(layer);root.append(copyright);
  const images=new Map();
  let active=false,failed=false;
  function show(enabled) {
    active=enabled;failed=false;layer.hidden=!enabled;copyright.hidden=!enabled;
    if(!enabled){layer.replaceChildren();images.clear();}
  }
  show(false);
  function position(lat,lon,k,w,h) {
    if(!active || !Number.isFinite(lat+lon+k) || Math.abs(lat)>85.0511)return false;
    const phi=lat*Math.PI/180;
    const circumference=40075016.68558*Math.cos(phi);
    const z=clamp(Math.round(Math.log2(k*circumference/256)),0,19),n=2**z;
    const cell=circumference*k/n;
    const tx=(lon+180)/360*n,ty=(1-Math.asinh(Math.tan(phi))/Math.PI)*.5*n;
    const keep=new Set();
    for(let y=Math.max(0,Math.floor(ty-h/(2*cell)));y<=Math.min(n-1,Math.floor(ty+h/(2*cell)));y++){
      for(let x=Math.floor(tx-w/(2*cell));x<=Math.floor(tx+w/(2*cell));x++){
        const key=[z,x,y].join('/');keep.add(key);
        let img=images.get(key);
        if(!img){
          img=element('img','rv-tile');img.alt='';img.draggable=false;img.decoding='async';img.referrerPolicy='strict-origin';
          img.onload=()=>{if(active && images.has(key)){img.hidden=false;redraw();}};
          img.onerror=()=>{if(active && images.has(key)){failed=true;redraw();}};
          img.hidden=true;
          img.src='https://tile.openstreetmap.org/'+z+'/'+((x%n+n)%n)+'/'+y+'.png';
          images.set(key,img);layer.append(img);
        }
        const left=Math.round(w/2+(x-tx)*cell),top=Math.round(h/2+(y-ty)*cell);
        const right=Math.round(w/2+(x+1-tx)*cell),bottom=Math.round(h/2+(y+1-ty)*cell);
        img.style.left=left+'px';img.style.top=top+'px';img.style.width=right-left+'px';img.style.height=bottom-top+'px';
      }
    }
    for(const [key,img] of images)if(!keep.has(key)){img.remove();images.delete(key);}
    return !failed;
  }
  return {position,show,get failed(){return failed;},destroy(){active=false;images.clear();layer.remove();copyright.remove();}};
}
