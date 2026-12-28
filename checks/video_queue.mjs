// Run in a dedicated Node process. Simulate decoder callbacks and a 60 Hz display.
import assert from 'node:assert/strict';
import {openVideo} from '../web/video-channel.js';
let clock=0,socket,serial=0;
const queue=new Map(),closed=[],sent=[],shown=[];
globalThis.performance={now:()=>clock,timeOrigin:0};
globalThis.requestAnimationFrame=fn=>{queue.set(++serial,fn);return serial;};
globalThis.cancelAnimationFrame=id=>queue.delete(id);
globalThis.window=globalThis;
globalThis.WebSocket=class{
  static OPEN=1;
  static CLOSING=2;
  constructor(){socket=this;this.readyState=1;}
  send(data){sent.push(JSON.parse(data));}
  close(){this.readyState=3;}
};
globalThis.EncodedVideoChunk=class{constructor(args){Object.assign(this,args);}};
globalThis.VideoDecoder=class{
  constructor({output}){this.output=output;this.decodeQueueSize=0;}
  configure(){this.state='configured';}
  decode({data,timestamp}){
    this.output({timestamp,displayWidth:1920,displayHeight:1080,close:()=>closed.push(data[0])});
  }
  close(){this.state='closed';}
};
function frame(seq,t){
  clock=t;
  const data=new ArrayBuffer(37),v=new DataView(data);
  v.setUint32(0,0x46445631);v.setUint8(4,1);v.setUint8(5,1);v.setUint16(6,36);
  v.setUint32(8,seq);v.setFloat64(12,t-30);v.setUint8(36,seq);
  socket.onmessage({data});
}
function draw(t){
  clock=t;
  assert.equal(queue.size,1);
  const [id,fn]=queue.entries().next().value;queue.delete(id);fn(t);
}
const config=fps=>socket.onmessage({data:JSON.stringify({op:'video',fps,codec:'h264',profile:'lan'})});
const session=openVideo({endpoint:'wss://localhost/video',codec:'h264',profile:'lan',
  paint(){},state:m=>shown.push(m.seq),broken:assert.fail,unsupported:assert.fail,profileCheck(){}});
try{
  config(60);
  socket.onmessage({data:JSON.stringify({op:'config',codec:'avc1.42402a'})});
  frame(1,10);draw(12);assert.deepEqual(shown,[1]);assert.equal(queue.size,0);
  frame(2,15);frame(3,28);draw(29);draw(45);
  assert.deepEqual(shown,[1,2,3]);
  frame(4,47);frame(5,63);draw(69);
  assert.equal(shown.at(-1),5);assert.equal(queue.size,0);
  frame(6,80);frame(7,81);frame(8,82);draw(84);draw(100);
  assert.deepEqual(shown.slice(-2),[7,8]);
  config(30);frame(9,110);frame(10,115);draw(120);
  assert.equal(shown.at(-1),9);draw(136);assert.equal(shown.at(-1),10);
  assert.equal(queue.size,0);
  config(60);frame(11,137);frame(12,141);
}finally{session.close();}
assert.equal(queue.size,0);assert.equal(socket.readyState,3);
const expected=Array.from({length:12},(_,i)=>i+1);
assert.deepEqual(closed.sort((a,b)=>a-b),expected);
assert.deepEqual(sent.filter(m=>m.op==='ack').map(m=>m.seq),expected);
console.log('PASS: immediate draw, two adjacent frames, 21 ms cutoff, bounded burst, 30 fps, ACK and close');
