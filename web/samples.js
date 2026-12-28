// FDP1 payloads start on eight-byte boundaries. Keep a single copy per active
// topic so a new timestamp on identical geometry doesn't rebuild a canvas.
export const canReadPacked=new Uint8Array(new Uint16Array([1]).buffer)[0]===1;

function sameBytes(a,b){
  if(!a||a.byteLength!==b.byteLength)return false;
  const count=a.byteLength>>>2;
  const x=new Uint32Array(a.buffer,a.byteOffset,count),y=new Uint32Array(b.buffer,b.byteOffset,count);
  for(let i=0;i<count;++i)if(x[i]!==y[i])return false;
  for(let i=count*4;i<a.byteLength;++i)if(a[i]!==b[i])return false;
  return true;
}

export function unpack(meta,bytes,last){
  if(!canReadPacked||!(bytes instanceof Uint8Array)||bytes.byteOffset%8!==0)return;
  const {key,encoding,count:n,total,width:w,height:h,resolution,origin}=meta;
  const unchanged=()=>last?.data.encoding===encoding&&sameBytes(last.bytes,bytes);
  if(key==='map3d'||key==='lidar'){
    const scaled=encoding==='xyzi-milli-i32';
    if(!scaled&&encoding!=='xyzi-f64')return;
    const Type=scaled?Int32Array:Float64Array,divisor=scaled?1000:1;
    if(!Number.isInteger(n)||n<0||n>(key==='map3d'?24000:9000)||
       !Number.isSafeInteger(total)||total<n||bytes.length!==n*4*Type.BYTES_PER_ELEMENT)return;
    if(unchanged())return {...meta,points:last.data.points};
    const cols=new Type(bytes.buffer,bytes.byteOffset,n*4),points=new Array(n);
    for(let i=0;i<n;i++){
      points[i]=[cols[i]/divisor,cols[n+i]/divisor,cols[2*n+i]/divisor,cols[3*n+i]/divisor];
    }
    return {...meta,points};
  }
  if(key==='globalCost'||key==='localCost'){
    if(encoding!=='grid-i8'||!Number.isInteger(w)||!Number.isInteger(h)||w<1||h<1||w>600||h>600||
       bytes.length!==w*h||!Number.isFinite(resolution)||resolution<=0||
       !Array.isArray(origin)||origin.length!==3||!origin.every(Number.isFinite))return;
    return {...meta,cells:unchanged()?last.data.cells:new Int8Array(bytes.buffer,bytes.byteOffset,bytes.length)};
  }
}
