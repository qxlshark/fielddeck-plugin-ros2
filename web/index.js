import {cloudView,releaseCloud} from './cloud.js';
import {planarView,releasePlanar} from './planar.js';
import {cameraView} from './camera.js';
import {telemetryProfile} from './video-profile.js';
import {canReadPacked,unpack} from './samples.js';
import {InputHub,loadConfig,mountInput} from './input.js';

const read='ros2.read',drive='ros2.drive';
const panes={
  map3d:['全局点云地图','map3d','/map/points','三维累计点云与机器人位姿',cloudView],
  camera:['前视相机','camera','/camera/front/image_raw/compressed','前视相机图像流',(_,el,ctx)=>cameraView(el,ctx)],
  globalCost:['全局代价地图','globalCost','/global_costmap/costmap','全局通行代价与导航目标',planarView],
  localCost:['局部代价地图','globalCost','/local_costmap/costmap','机器人周围的实时通行代价',planarView],
  lidar:['雷达扫描','lidar','/lidar/points','传感器坐标系下的扫描点云',cloudView],
  gps:['GNSS 定位','gps','/fix','地理位置与运动轨迹',planarView],
  keyboard:['键盘遥控','keyboard','/cmd_vel','键盘、鼠标运动指令与速度反馈'],
  gamepad:['手柄输入','gamepad','/cmd_vel','摇杆、扳机和按键实时监视']
};
// Cameras use independent binary sockets. Only visible plots request telemetry.
const dependencies=new Map([
  ['map3d',['map3d','odom']],['lidar',['lidar','odom']],
  ['globalCost',['globalCost','odom']],['localCost',['localCost','odom']],
  ['gps',['gps','odom','globalCost']]
]);

function layouts(api){
  const {split,leaf}=api;
  api.preset('overview','运行总览','overview',()=>split('x',.64,
    split('y',.69,leaf('map3d'),leaf(api.can(drive)?'keyboard':'lidar')),
    split('y',.5,leaf('camera'),leaf('globalCost'))),30);
  api.preset('navigation','导航与建图','nav',()=>split('x',.58,
    split('y',.63,leaf('map3d'),leaf('gps')),split('y',.53,leaf('globalCost'),leaf('localCost'))),31);
  if(api.can(drive))api.preset('control','输入调试','gamepad',()=>split('x',.55,
    split('y',.57,leaf('gamepad'),leaf('keyboard')),split('y',.5,leaf('camera'),leaf('lidar'))),32);
}

function controls(api,canDrive){
  const storageKey=api.hostId==='local'?'fielddeck.input':'fielddeck.input.'+api.hostId;
  const config=loadConfig(storageKey);
  const hub=new InputHub({send:api.send,allowed:()=>api.ownsInput('ros2.drive'),
    editing:api.editing,readInput:api.readInput,config});
  api.on('start',()=>hub.start());
  api.input({id:'ros2.drive',permission:drive,exclusive:'motion',when:canDrive,
    handle:e=>hub.handle(e),pointer:e=>hub.mouseEvent(e),release:e=>hub.release(e),
    poll:()=>hub.tick(),reset:()=>hub.reset()});
  api.toolbar({id:'stop-btn',title:'停止运动',icon:'stop',danger:true,permission:drive,when:canDrive,run:()=>hub.stop()});
  api.command({id:'ros2.stop',title:'停止运动',description:'向机器人发布零速度指令',shortcut:'Space',
    icon:'stop',permission:drive,when:canDrive,run:()=>hub.stop()});
  // InputHub processes held keys and pointer combinations. These entries share
  // the workbench shortcut reference without turning motion into click actions.
  for(const [id,title,shortcut] of [
    ['movement','平移 / 旋转','W A S D / J K'],['boost','三倍油门','Shift'],
    ['translation','鼠标比例平移','Alt + 左键拖动'],['rotation','鼠标比例旋转','Alt + 右键横拖']
  ])api.command({id:'ros2.'+id,title,shortcut,hidden:true,permission:drive,run:()=>api.openPane('keyboard')});
  api.settings({title:'ROS 2 运动参数',permission:drive,mount(el){
    const number=(key,label,min,max,step)=>'<label class="setting">'+label+'<input required type="number" data-setting="'+key+'" value="'+config[key]+'" min="'+min+'" max="'+max+'" step="'+step+'"></label>';
    const check=(key,label)=>'<label class="setting">'+label+'<input type="checkbox" data-setting="'+key+'" '+(config[key]?'checked':'')+'></label>';
    el.innerHTML=number('speed','基础线速度（m/s）',.05,1,.05)+number('turn','基础角速度（rad/s）',.1,1,.1)+
      number('deadzone','手柄摇杆死区',.02,.4,.01)+check('keyboard','启用键盘与鼠标遥控')+check('gamepad','启用标准手柄')+
      '<p class="auth-help">当前画布包含 ROS 2 窗口时可遥控，折叠后仍可操作。左扳机线性刹车，优先于右扳机的 1 至 3 倍油门。参数自动保存在此浏览器。</p>';
    el.onchange=e=>{
      const field=e.target,key=field.dataset.setting;
      if(!Object.hasOwn(config,key))return;
      if(!field.checkValidity()){field.reportValidity();field.value=config[key];return;}
      config[key]=field.type==='checkbox'?field.checked:Number(field.value);
      hub.reset();
      try{localStorage.setItem(storageKey,JSON.stringify(config));}
      catch{api.notify('浏览器存储不可用，本次修改只在当前页面生效。');}
    };
  }});
  return hub;
}

export function activate(api){
  api.style('style.css');
  api.style('input.css');
  let fault=false,subscription='',showing=false,requested=new Set();
  const received=new Set(),previous=new Map();
  const inLayout=()=>api.layout().some(({type})=>Object.hasOwn(panes,type)&&api.hasPane(type));
  const canDrive=()=>api.can(drive)&&api.isConnected()&&!fault&&inLayout();
  const hub=api.can(drive)?controls(api,canDrive):null;
  for(const [type,[title,icon,fallback,description,view]] of Object.entries(panes)){
    api.pane({type,title,icon,description,permission:view?read:drive,
      topic:ext=>ext.topics?.[view?type:'cmd']||fallback,
      detailHeight:type==='keyboard'?165:240,
      mount(el,ctx){
        if(!view)return mountInput(type,el,hub);
        return view(type,el,{...ctx,canDrive,fault:()=>fault,sendGoal(x,y){
          if(ctx.signal.aborted||!canDrive())return;
          hub.reset();
          if(!ctx.send({op:'goal',x,y}))ctx.notify('连接已断开，目标点未发送。');
        }});
      }});
  }
  layouts(api);

  function sync(){
    if(!api.isConnected())return;
    const active=inLayout(),keys=new Set();
    if(active&&!document.hidden&&!fault){
      for(const {type} of api.visible())for(const key of dependencies.get(type)||[])keys.add(key);
    }
    const profile=telemetryProfile(),signature=profile+'|'+[...keys].sort().join(',');
    const packed=canReadPacked&&api.extension().packed===true;
    if(signature!==subscription&&(active||requested.size)&&api.send({op:'subscribe',keys:[...keys],profile,packed})){
      requested=keys;subscription=signature;
      for(const key of received)if(!keys.has(key)){received.delete(key);previous.delete(key);}
    }
    if(active){
      const ext=api.extension();
      api.status({mode:ext.mode==='simulation'?'仿真':'实机',protocol:'ROS 2',domain:'DOMAIN '+ext.domain,
        streams:fault?'执行器已停止':received.size+' / '+keys.size+' 路遥测'});
    }else if(showing){
      hub?.reset();
      api.status(null);
    }
    showing=active;
  }
  api.on('start',()=>{
    window.addEventListener('fielddeck:video-profile',sync);
    document.addEventListener('visibilitychange',sync);
  });
  api.on('connect',ext=>{fault=!!ext.fault;hub?.reset();});
  api.on('disconnect',()=>{subscription='';requested.clear();received.clear();previous.clear();showing=false;});
  api.on('visibility',()=>{
    sync();
    // Observe neutral once on entry, before a fresh key or stick event.
    if(hub?.neutral)hub.tick();
  });
  api.on('tick',sync);
  api.on('binary',(meta,bytes)=>{
    if(!requested.has(meta.key))return;
    const data=unpack(meta,bytes,previous.get(meta.key));
    if(!data)return;
    previous.set(meta.key,{bytes,data});
    received.add(meta.key);api.publish(meta.key,data);
  });
  api.on('message',m=>{
    if(m.op==='sample'&&requested.has(m.key)){
      received.add(m.key);api.publish(m.key,m.data);
    }else if(m.op==='ros2.fault'){
      fault=true;hub?.reset();sync();
      api.notify('ROS 2 执行器已停止，运动控制已禁用。');
    }else if(m.op==='error'&&['cmd','stop','goal'].includes(m.request)){
      hub?.reset();
    }else if(m.op==='stop')api.notify('已发布零速度指令');
  });
  api.on('release',(id,type)=>{
    if(type==='map3d'||type==='lidar')releaseCloud(id);
    if(type==='globalCost'||type==='localCost'||type==='gps')releasePlanar(id);
  });
}
