// Invoked only by ros2_plugin_smoke.py --browser against its in-memory ROS fixture.
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {join} from 'node:path';
import {pathToFileURL} from 'node:url';
import {setTimeout as delay} from 'node:timers/promises';

const fielddeckDir=process.env.FIELDDECK_DIR;
if(!fielddeckDir)throw Error('Set FIELDDECK_DIR to the Fielddeck core repository');
const {openBrowser}=await import(pathToFileURL(join(fielddeckDir,'checks','chrome.mjs')).href);

const url=process.argv[2],password=readFileSync(0,'utf8');
assert(/^http:\/\/127\.0\.0\.1:\d+\/$/.test(url)&&password);
const browser=await openBrowser();
const {js,rpc}=browser;
const wait=async(expr,stage)=>{
  try{await browser.until(()=>js(expr));}
  catch(e){
    const state=await js('JSON.stringify({title:document.title,error:document.querySelector("#error")?.textContent,keys:qa.keys,drive:qa.drives.at(-1),goal:qa.goal,notice:document.querySelector("#toast")?.textContent})').catch(()=>null);
    throw Error(stage+' · '+e.message+' '+state);
  }
};
const click=selector=>js('document.querySelector('+JSON.stringify(selector)+').click();true');
const key=(type,code='KeyW',repeat=false)=>rpc('Input.dispatchKeyEvent',{
  type,code,key:code==='Space'?' ':'w',windowsVirtualKeyCode:code==='Space'?32:87,autoRepeat:repeat
});
const noMotion=async()=>{
  const count=await js('qa.drives.length');
  await delay(180);
  assert.equal(await js('qa.drives.length'),count,'unexpected drive while input was blocked');
};
async function login(role){
  await wait('!!document.querySelector("#sign-in")?.onsubmit','sign in');
  await js('(()=>{const f=document.querySelector("#sign-in");f.username.value='+JSON.stringify(role)+
    ';f.password.value='+JSON.stringify(password)+';f.requestSubmit();return true})()');
  await wait('qa.hello?.extensions.ros2.topics.cmd==="/fixture/cmd_vel" && document.hasFocus()','isolated ROS node');
  await wait('document.querySelector(".rv-point-count")?.textContent==="2 pts"','visible plot');
}
try{
  await browser.size();
  await rpc('Emulation.setFocusEmulationEnabled',{enabled:true});
  await rpc('Page.addScriptToEvaluateOnNewDocument',{source:`
    window.pad={connected:true,index:0,id:'test',mapping:'standard',axes:[0,0,0,0],
      buttons:Array.from({length:17},()=>({pressed:false,value:0}))};
    Object.defineProperty(navigator,'getGamepads',{value:()=>[pad]});
    window.qa={drives:[],videos:0};
    window.WebSocket=class extends WebSocket{
      constructor(...args){
        super(...args);
        if(new URL(this.url).pathname==='/video'){
          qa.videos++;this.addEventListener('close',()=>qa.videos--);
        }
        this.addEventListener('message',e=>{
          if(typeof e.data!=='string')return;
          const m=JSON.parse(e.data);
          if(m.op==='hello')qa.hello=m;
          if(m.op==='goal')qa.goal=m;
        });
      }
      send(data){
        const m=JSON.parse(data);
        if(['cmd','stop','goal'].includes(m.op)){
          if(qa.hello?.extensions.ros2.topics.cmd!=='/fixture/cmd_vel')throw Error('outside test fixture');
          qa.drives.push(m);
        }
        if(m.op==='subscribe')qa.keys=m.keys;
        if(m.op==='cmd')qa.cmd=m;
        super.send(data);
      }
    }
  `});
  await rpc('Page.navigate',{url});
  await login('operator');
  assert.deepEqual(await js('qa.keys.slice().sort()'),['globalCost','map3d','odom']);
  assert.deepEqual(await js('Array.from(document.querySelectorAll("[data-canvas]"),b=>b.title)'),
    ['运行总览','导航与建图','输入调试']);
  assert.equal(await js('document.querySelector("[data-type=keyboard] .pane-topic").textContent'),'/fixture/cmd_vel');
  assert.equal(await js('document.querySelector("#domain").textContent'),'DOMAIN 167');
  await click('#tools [title="快捷键"]');
  assert(await js('document.querySelector("#dialog-body").textContent.includes("W A S D / J K")'));
  await click('#dismiss');
  await click('#tools [title="全局设置"]');
  assert.equal(await js('document.querySelectorAll("[data-setting]").length'),5);
  await click('[data-setting="keyboard"]');
  await click('#dismiss');
  await key('keyDown');
  await noMotion();
  await key('keyUp');
  assert.equal(await js('qa.drives.length'),0);
  await click('#tools [title="全局设置"]');
  await click('[data-setting="keyboard"]');
  await click('#dismiss');
  await wait('qa.videos===1','open camera');
  await click('[aria-label="冻结图像"]');
  await wait('qa.videos===0','frozen video released');
  await click('[aria-label="恢复实时图像"]');
  await wait('qa.videos===1','resume camera');
  await click('[data-type=camera] .fold');
  await wait('qa.videos===0','folded camera released');

  await wait('document.querySelector("[data-type=globalCost] .rv-wait")?.hidden','grid sample');
  await js('new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(()=>resolve(true))))');
  await click('[data-type=globalCost] [aria-label="设置导航目标点"]');
  const point=await js('(()=>{const r=document.querySelector("[data-type=globalCost] canvas").getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2}})()');
  await rpc('Input.dispatchMouseEvent',{type:'mousePressed',...point,button:'left',buttons:1,clickCount:1});
  await rpc('Input.dispatchMouseEvent',{type:'mouseReleased',...point,button:'left',buttons:0,clickCount:1});
  await wait('!!qa.goal','goal acknowledgement');
  assert(await js('Math.abs(qa.goal.x-1)<.1 && Math.abs(qa.goal.y-1)<.1'));
  await click('[data-canvas][title="导航与建图"]');
  await wait('document.querySelector(".rv-gnss-position")?.textContent.includes("°")','GNSS');
  await click('[data-canvas][title="输入调试"]');
  await wait('document.querySelector("[data-type=gamepad] .pane-body")?.dataset.detail==="detail"','detailed gamepad');
  await browser.size(710,560);
  await wait('document.querySelector("[data-type=gamepad] .pane-body")?.dataset.detail==="summary"','compact gamepad');
  assert(await js('document.querySelector(".ros2-pad-summary").offsetHeight>0 && !document.querySelector(".pad-buttons").offsetHeight'));
  assert(await js('document.querySelector(".triggers progress").offsetWidth>0 && !document.querySelector(".triggers b").offsetWidth'));
  await browser.size();
  await click('[data-type=gamepad] .fold');
  await click('[data-type=keyboard] .fold');
  await js('pad.axes[1]=-.8;pad.buttons[7].value=.5');
  await wait('qa.cmd?.x>.6','gamepad while folded');
  await js('pad.buttons[6].value=.5');
  await wait('qa.cmd.x>.1 && qa.cmd.x<.2','brake overrides throttle');
  await click('#stop-btn');
  await wait('qa.cmd.x===0 && qa.drives.at(-1)?.op==="stop"','toolbar stop');
  await noMotion();
  await js('pad.axes.fill(0);pad.buttons.forEach(b=>b.value=0);true');
  await key('keyDown');
  await wait('qa.cmd.x>.4','keyboard while folded');
  await key('keyDown','Space');
  await wait('qa.cmd.x===0 && qa.drives.at(-1)?.op==="stop"','space stop');
  await key('keyUp','Space');
  await key('keyUp');

  const mouse=await js('(()=>{const r=document.querySelector(".rv-camera").getBoundingClientRect();return {x:r.x+r.width/2,y:r.y+r.height/2}})()');
  await rpc('Input.dispatchMouseEvent',{type:'mousePressed',...mouse,button:'left',buttons:1,modifiers:1,clickCount:1});
  await rpc('Input.dispatchMouseEvent',{type:'mouseMoved',x:mouse.x,y:mouse.y-50,buttons:1,modifiers:1});
  await wait('qa.cmd.x>.25','mouse drag');
  await rpc('Input.dispatchMouseEvent',{type:'mouseReleased',...mouse,button:'left',buttons:0,modifiers:1,clickCount:1});
  await wait('qa.cmd.x===0','mouse release');

  await key('keyDown');
  await wait('qa.cmd.x>.4','movement before focus change');
  await js('window.editor=document.createElement("textarea");document.body.append(editor);editor.focus();true');
  await wait('qa.cmd.x===0','focus reset');
  await js('pad.axes[1]=-1;true');
  await noMotion();
  await js('editor.remove();true');
  await key('keyDown','KeyW',true);
  await noMotion();
  await key('keyUp');
  await js('pad.axes.fill(0);true');
  await delay(100);
  await key('keyDown');
  await wait('qa.cmd.x>.4','fresh key after neutral');
  await click('#new-tab');
  await wait('qa.cmd.x===0 && qa.keys.length===0 && !qa.videos && document.querySelector("#stop-btn").hidden','leave ROS canvas');
  await key('keyUp');
  await key('keyDown');
  await js('pad.axes[1]=-1;true');
  await noMotion();
  await key('keyUp');
  await click('[role=tab]');
  await noMotion();
  assert.equal(await js('document.querySelector("#protocol").textContent'),'ROS 2');

  await js('localStorage.removeItem("fielddeck.workspace.v2");document.querySelector("#auth-btn").click();document.querySelector(".logout").click();true');
  await login('viewer');
  assert.equal(await js('document.querySelectorAll("#stop-btn,[data-type=keyboard],[data-type=gamepad],[aria-label=设置导航目标点]").length'),0);
  await click('#tools [title="全局设置"]');
  assert.equal(await js('document.querySelectorAll("[data-setting]").length'),0);
  await click('#dismiss');
  await key('keyDown');
  await js('pad.axes[1]=-1;true');
  await noMotion();
  assert.equal(await js('qa.drives.length'),0);
  assert.deepEqual(browser.exceptions,[]);
  console.log('PASS Chrome ROS panes, subscriptions, video lifecycle, goal, compact controls, folded inputs, focus reset, canvas isolation, viewer');
}finally{
  if(browser.exceptions.length)console.error(browser.exceptions);
  await browser.close();
}
