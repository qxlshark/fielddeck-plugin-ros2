// Optional, process-local TCP link emulator for the HTTPS browser benchmark.
// All connections share one downstream rate. Bidirectional delay applies to
// encrypted sockets, including video and telemetry, without touching OS routes.
import net from 'node:net';
import {setTimeout as delay} from 'node:timers/promises';

export async function delayedLink(upstream,oneWayMs,mbps){
  if(!Number.isInteger(upstream)||upstream<1||upstream>65535||!(mbps>0)||!(oneWayMs>=0))
    throw Error('Invalid forwarded port, delay or bitrate');
  const sockets=new Set();
  let freeAt=0;
  const server=net.createServer(client=>{
    const remote=net.connect(upstream,'127.0.0.1');
    for(const socket of [client,remote]){
      sockets.add(socket);socket.setNoDelay(true);
      socket.on('error',()=>{client.destroy();remote.destroy();});
      socket.on('close',()=>sockets.delete(socket));
    }
    async function pipe(from,to,limited){
      let queue=Promise.resolve(),queued=0;
      for await(const buffer of from){
        for(let i=0;i<buffer.length;i+=4096){
          const chunk=buffer.subarray(i,i+4096),now=performance.now();
          if(limited)freeAt=Math.max(now,freeAt)+chunk.length*8/(mbps*1000);
          const due=(limited?freeAt:now)+oneWayMs;
          queued+=chunk.length;
          queue=queue.then(async()=>{
            const wait=due-performance.now();
            if(wait>=1)await delay(wait);
            if(!to.destroyed&&!to.write(chunk)){
              await new Promise(resolve=>{
                function done(){to.off('drain',done);to.off('close',done);resolve();}
                to.once('drain',done);to.once('close',done);
              });
            }
            queued-=chunk.length;
          });
          if(queued>=256*1024)await queue;
        }
      }
      await queue;to.end();
    }
    Promise.all([pipe(client,remote,false),pipe(remote,client,true)])
      .catch(()=>{client.destroy();remote.destroy();});
  });
  await new Promise((resolve,reject)=>{server.once('error',reject);server.listen(0,'127.0.0.1',resolve);});
  return {port:server.address().port,close(){for(const socket of sockets)socket.destroy();server.close();}};
}
