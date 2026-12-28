const motionKeys=new Set(['KeyW','KeyA','KeyS','KeyD','KeyJ','KeyK','ShiftLeft','ShiftRight','Space']);
export const defaultConfig={speed:0.45,turn:0.8,deadzone:0.12,keyboard:true,gamepad:true};
const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x));
export function loadConfig(storageKey='fielddeck.input') {
  let saved={};
  try {saved=JSON.parse(localStorage.getItem(storageKey)) || {};}catch{}
  const c={...defaultConfig};
  for(const [k,min,max] of [['speed',.05,1],['turn',.1,1],['deadzone',.02,.4]]) if(Number.isFinite(saved[k])) c[k]=clamp(saved[k],min,max);
  for(const k of ['keyboard','gamepad']) if(typeof saved[k]==='boolean') c[k]=saved[k];
  return c;
}
function normalize(x,y) {const s=Math.max(1,Math.hypot(x,y));return [x/s,y/s];}
function deadAxis(v,dz) {return Math.abs(v)<=dz ? 0 : Math.sign(v)*(Math.abs(v)-dz)/(1-dz);}
export class InputHub {
  constructor({send,allowed,editing,config,readInput}) {
    Object.assign(this,{send,allowed,editing,config,readInput});
    this.keys=new Set(); this.pointers=new Map(); this.providers=new Map(); this.active=false;
    this.neutral=true; this.last={x:0,y:0,w:0,source:'待机',factor:1};
    this.register('手柄',()=>this.readPad());
    this.register('鼠标',()=>this.mouse?.value||this.neutralCmd());
    this.register('键鼠',()=>this.readKeys());
  }
  start() {
    this.ring=document.createElement('div');
    this.ring.className='mouse-control-ring';this.ring.hidden=true;
    this.handleEl=document.createElement('i');this.ring.append(this.handleEl);document.body.append(this.ring);
  }
  ready() {
    return this.allowed()&&!document.hidden&&document.hasFocus()&&!this.editing(document.activeElement);
  }
  handle(event) {
    if(!this.config.keyboard||!motionKeys.has(event.code)||event.altKey||event.ctrlKey||event.metaKey||
       event.isComposing||this.editing(event.target)||!this.ready())return false;
    // Key repeats after blur, a modal or a canvas switch must not restart a drive.
    if(event.repeat)return this.keys.has(event.code);
    if(this.neutral)this.tick();
    if(event.code==='Space')this.stop();
    this.keys.add(event.code);
    return true;
  }
  register(name,read) {this.providers.set(name,read);return ()=>this.providers.delete(name);}
  releaseMouse(){this.mouse=null;if(this.ring)this.ring.hidden=true;}
  release(e){
    if(e.type==='keyup'){
      this.keys.delete(e.code);
      if(e.key==='Alt')this.releaseMouse();
      return;
    }
    if(e.type==='pointerout'&&e.relatedTarget)return;
    if(e.type!=='pointerout')this.pointers.delete(e.pointerId);
    if(this.mouse?.id===e.pointerId)this.releaseMouse();
  }
  mouseEvent(e){
    if(e.type==='contextmenu'){
      return !!(this.mouse||(e.altKey&&this.config.keyboard&&this.ready()&&e.target.closest('.pane')));
    }
    if(e.type==='pointerdown'){
      if(e.pointerType!=='mouse'||!e.altKey||![0,2].includes(e.button)||!this.config.keyboard||
         !this.allowed()||this.editing(e.target))return;
      const surface=e.target.closest('.pane');
      if(!surface)return;
      surface.focus({preventScroll:true});
      if(!this.ready())return;
      if(this.neutral)this.tick();
      this.mouse={id:e.pointerId,startX:e.clientX,startY:e.clientY,rotate:e.button===2,value:this.neutralCmd()};
      this.ring.hidden=false;this.ring.style.left=e.clientX+'px';this.ring.style.top=e.clientY+'px';
      this.handleEl.style.transform='';
      return true;
    }
    const m=this.mouse;
    if(!m||m.id!==e.pointerId)return;
    if(!e.altKey||!(e.buttons&(m.rotate?2:1))){this.releaseMouse();return;}
    const [dx,dy]=normalize((e.clientX-m.startX)/70,(e.clientY-m.startY)/70);
    m.value=m.rotate?{x:0,y:0,w:-dx,factor:1}:{x:-dy,y:-dx,w:0,factor:1};
    this.handleEl.style.transform='translate('+dx*23+'px,'+dy*23+'px)';
    return true;
  }
  pointer(code,e) {
    if(!this.config.keyboard||!this.ready())return;
    if(this.neutral)this.tick();
    if(code==='Space')this.stop();
    e.currentTarget.setPointerCapture(e.pointerId);
    this.pointers.set(e.pointerId,{code,button:e.currentTarget});
  }
  down(code) {return this.keys.has(code)||[...this.pointers.values()].some(p=>p.code===code);}
  neutralCmd(){return {x:0,y:0,w:0,factor:1};}
  readKeys() {
    if(!this.config.keyboard)return this.neutralCmd();
    const [x,y]=normalize(+this.down('KeyW')-this.down('KeyS'),+this.down('KeyA')-this.down('KeyD'));
    return {x,y,w:+this.down('KeyJ')-this.down('KeyK'),factor:this.down('ShiftLeft')||this.down('ShiftRight')?3:1};
  }
  readPad() {
    const last=this.pad;
    this.pad=this.readInput('gamepads')?.[0]||null;
    if(this.pad&&(last?.id!==this.pad.id||last?.index!==this.pad.index))this.neutral=true;
    if(!this.pad||!this.config.gamepad||this.pad.mapping!=='standard') return this.neutralCmd();
    const axes=this.pad.axes,dz=this.config.deadzone;
    const [x,y]=normalize(deadAxis(-axes[1]||0,dz),deadAxis(-axes[0]||0,dz));
    const brake=clamp(this.pad.buttons[6]?.value||0,0,1),throttle=clamp(this.pad.buttons[7]?.value||0,0,1);
    return {x,y,w:deadAxis(-axes[2]||0,dz),factor:brake>0 ? 1-brake : 1+2*throttle,brake,throttle};
  }
  reset(){
    // A layout change may already have removed the last ROS view. The final
    // zero belongs to the previous live lease and must still be released.
    if(this.active)this.send({op:'cmd',x:0,y:0,w:0});
    this.keys.clear();this.pointers.clear();this.releaseMouse?.();this.neutral=true;this.active=false;
    this.last={...this.neutralCmd(),source:'待机'};
  }
  stop(){this.reset();if(this.allowed())this.send({op:'stop'});}
  tick() {
    const now=performance.now();
    if(this.active&&now-this.lastTick>450)this.reset();
    this.lastTick=now;
    if(!this.ready()){
      if(!this.neutral||this.active||this.keys.size||this.pointers.size||this.mouse)this.reset();
      return;
    }
    const inputs=[...this.providers].map(([name,read])=>[name,read()]);
    const brake=Math.max(0,...inputs.map(([,v])=>v?.brake||0));
    const moving=inputs.filter(([,v])=>v && (v.x||v.y||v.w));
    let [source,v]=moving.at(-1)||['待机',this.neutralCmd()];
    if(!moving.length&&!brake&&!this.down('Space')&&!inputs.some(([,v])=>v?.throttle))this.neutral=false;
    const enabled=!this.neutral&&!this.down('Space');
    if(!enabled){v=this.neutralCmd();source='待机';}
    const factor=brake>0 ? 1-brake : v.factor;
    const cmd={x:v.x*this.config.speed*factor,y:v.y*this.config.speed*factor,w:v.w*this.config.turn*factor};
    const active=!!(cmd.x||cmd.y||cmd.w);
    if(active||this.active)this.send({op:'cmd',...cmd});
    if(enabled&&brake===1&&this.last.brake!==1)this.send({op:'stop'});
    this.active=active;
    this.last={...cmd,source,factor,brake};
  }
}
export function mountInput(type,el,hub) {
  const key=(code,cap,title)=>'<button class="keycap" data-key="'+code+'" title="'+title+'">'+cap+'</button>';
  if(type==='keyboard'){
    el.innerHTML='<div class="input-strip"><span><i class="signal-dot"></i> 运动指令</span><code>geometry_msgs/Twist</code></div><div class="keyboard-body"><div class="key-matrix"><div class="direction-keys"><div>'+key('KeyW','W','前进')+'</div><div>'+key('KeyA','A','左移')+key('KeyS','S','后退')+key('KeyD','D','右移')+'</div><small>平移</small></div><div class="rotation-keys"><div>'+key('KeyJ','J','逆时针旋转')+key('KeyK','K','顺时针旋转')+'</div><small>旋转</small></div></div><div class="cmd-values"><div><small>线速度</small><b data-linear>0.00</b> <em>m/s</em></div><div><small>角速度</small><b data-angular>0.00</b> <em>rad/s</em></div></div></div><div class="input-foot">'+key('ShiftLeft','Shift','三倍油门')+' 油门 '+key('Space','Space','立即停车')+' 刹停<span data-source>待机</span></div>';
    const buttons=[...el.querySelectorAll('[data-key]')];
    for(const b of buttons){
      b.onpointerdown=e=>{if(e.button!==0)return;e.preventDefault();b.focus({preventScroll:true});hub.pointer(b.dataset.key,e);};
      b.onlostpointercapture=e=>hub.pointers.delete(e.pointerId);
    }
    const update=()=>{
      for(const b of buttons)b.classList.toggle('pressed',hub.down(b.dataset.key)||(b.dataset.key==='ShiftLeft'&&hub.down('ShiftRight')));
      el.querySelector('[data-linear]').textContent=Math.hypot(hub.last.x,hub.last.y).toFixed(2);
      el.querySelector('[data-angular]').textContent=hub.last.w.toFixed(2);
      el.querySelector('[data-source]').textContent=hub.last.source;
    };
    const timer=setInterval(update,110);update();
    return {destroy(){
      clearInterval(timer);
      for(const [id,p] of hub.pointers)if(el.contains(p.button))hub.pointers.delete(id);
    }};
  }
  el.innerHTML='<div class="input-strip"><span data-pad-status>等待手柄</span><code>Gamepad API</code></div><div class="pad-visual"><div><div class="stick"><i></i></div><small>左摇杆 · 平移</small></div><div><div class="stick"><i></i></div><small>右摇杆 · 旋转</small></div><div class="triggers"><label>LT 刹车 <b></b><progress max="1"></progress></label><label>RT 油门 <b></b><progress max="1"></progress></label></div></div><div class="pad-buttons"></div><div class="pad-note"></div>';
  const names=['A','B','X','Y','LB','RB','LT','RT','View','Menu','LS','RS','↑','↓','←','→','Home'];
  const panel=el.querySelector('.pad-buttons');
  const summary=document.createElement('div');
  summary.className='ros2-pad-summary';el.append(summary);
  let compact=false;
  const draw=()=>{
    const p=hub.pad,buttons=p?.buttons||[],axes=p?.axes||[];
    const status=el.querySelector('[data-pad-status]');
    status.textContent=p?p.id:'等待手柄连接';status.title=status.textContent;
    el.querySelectorAll('.stick i').forEach((s,i)=>{s.style.transform='translate('+((axes[i*2]||0)*16)+'px,'+((axes[i*2+1]||0)*16)+'px)';});
    el.querySelectorAll('progress').forEach((g,i)=>{
      const val=buttons[i+6]?.value||0;g.value=val;
      if(!compact)g.previousElementSibling.textContent=Math.round(val*100)+'%';
    });
    if(compact){
      const pressed=Array.from(buttons,(b,i)=>b.pressed?names[i]||'B'+i:null).filter(Boolean);
      summary.textContent=!p?'按手柄任意键连接':p.mapping!=='standard'?'非标准映射 · 仅监视':
        !hub.config.gamepad?'手柄输入已禁用':pressed.length?'按下 '+pressed.join(' · '):'标准映射 · 输入已启用';
      return;
    }
    const count=p?buttons.length:17;
    if(panel.children.length!==count){panel.replaceChildren(...Array.from({length:count},(_,i)=>{const b=document.createElement('span');b.textContent=names[i]||'B'+i;return b;}));}
    Array.from(panel.children).forEach((b,i)=>{b.classList.toggle('pressed',!!buttons[i]?.pressed);b.title='B'+i+' · '+(buttons[i]?.value||0).toFixed(2);});
    el.querySelector('.pad-note').textContent=p?(p.mapping==='standard'?'标准映射 · '+(hub.config.gamepad?'输入已启用':'输入已禁用'):'非标准映射 · 仅监视原始输入'):(window.isSecureContext?'连接手柄后，按任意手柄按键激活。':'手柄输入需要 HTTPS 或 localhost。');
  };
  draw();const timer=setInterval(draw,100);
  return {detail(level){compact=level==='summary';draw();},destroy(){clearInterval(timer);}};
}
