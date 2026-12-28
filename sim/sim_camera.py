"""CPU-rendered RGB camera. Rays and face textures use the lidar world's metres."""

import io
import math
from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from sim_world import CAM_Z


COLORS = {
    "wall":(174,183,183), "girder":(103,116,121), "light":(235,243,237),
    "carton":(185,142,93), "beam":(198,91,41), "steel":(61,96,112),
    "pallet":(143,111,77), "guard":(227,175,46), "shutter":(119,133,137),
    "bollard":(228,172,36), "crate":(101,126,117), "tag":(230,228,206),
    "dock":(41,65,79)
}


@lru_cache(maxsize=40)
def label_texture(material, number):
    width, height = (288,72) if material == "dock" else (160,44)
    canvas = Image.new("RGB",(width,height), COLORS[material])
    draw=ImageDraw.Draw(canvas)
    font=ImageFont.load_default()
    for family in ("DejaVuSans-Bold.ttf","arialbd.ttf"):
        try:
            font=ImageFont.truetype(family,int(height*.56))
            break
        except OSError:
            continue
    title="DOCK   04" if material=="dock" else f"R{number//10+1}   {number%10+1:02}"
    draw.text((width//2,height//2),title,anchor="mm",font=font,
              fill=(241,236,215) if material=="dock" else (39,51,53))
    return np.asarray(canvas)


class FrontCamera:
    def __init__(self, warehouse, width=640,height=360):
        self.width,self.height=width,height
        self.focal=width*.68
        self.horizon=height*.41
        self.across=((np.arange(width,dtype=np.float32)+.5-width/2)/self.focal)[None,:]
        self.up=((self.horizon-np.arange(height,dtype=np.float32)-.5)/self.focal)[:,None]
        self.faces=[]
        for b in warehouse.boxes:
            for axis in range(3):
                au,av=[i for i in range(3) if i!=axis]
                for sign in (-1,1):
                    val=(b.lo,b.hi)[sign>0][axis]
                    corners=[]
                    for u,v in ((0,0),(1,0),(1,1),(0,1)):
                        corner=list(b.lo)
                        corner[axis]=val
                        corner[au]=(b.lo,b.hi)[u][au]
                        corner[av]=(b.lo,b.hi)[v][av]
                        corners.append(corner)
                    self.faces.append((b,axis,au,av,sign,val,np.array(corners,dtype=np.float32)))
        self.corners=np.stack([face[-1] for face in self.faces])
        self.normals=np.array([f[4] for f in self.faces])
        self.axes=np.array([f[1] for f in self.faces])
        self.planes=np.array([f[5] for f in self.faces])

    def background(self,x,y,dx,dy):
        floor=self.up<0
        dist=np.where(floor,-CAM_Z,5.25-CAM_Z)/self.up
        wx=x+dx*dist
        wy=y+dy*dist
        grain=(np.sin(wx*11.3+wy*27.7)+np.sin(wx*63.3-wy*45.3))*.95
        joints=(np.minimum(np.mod(wx+.8,3.8),np.mod(wy+1.3,3.8))<.023)&floor
        margin=(abs(abs(wy)-2.38)<.042)|((abs(abs(wy)-2.48)<.021))
        cross=(wx>18.1)&(wx<19.5)&(abs(wy)<2.24)&(np.mod(wy, .49)<.21)
        base=np.where(floor[:,:,None],[144,150,149],[193,201,200]).astype(np.float32)
        light=grain+.9*np.sin(wx*1.4+wy*.7)+1.4*np.sin(wy*2.5-wx*.8)
        # Soft contact shadows beneath the storage rows.
        rack_dist=np.minimum(abs(abs(wy)-3.75),abs(abs(wy)-7.5))
        shadow=23*np.exp(-np.maximum(rack_dist-.8,0)**2/.38)*((wx>-4)&(wx<16))
        light-=np.where(floor,shadow+12*joints,6*(np.mod(wy,.42)<.035))
        # Repeating diffuse pools beneath the cross-aisle luminaires.
        overhead=5*np.cos((wx+4.65)*2*np.pi/3.95)*np.exp(-(wy/3.2)**2)
        light+=np.where(floor,overhead,0)
        base=base+light[:,:,None]
        stripe=np.where((margin&floor)[:,:,None],[217,177,77],base)
        stripe=np.where((cross&floor)[:,:,None],[183,181,149],stripe)
        return np.clip(stripe,0,255).astype(np.uint8),np.broadcast_to(dist,(self.height,self.width)).copy()

    def texture(self,b,axis,sign,au,av,wu,wv):
        u=np.clip((wu-b.lo[au])/(b.hi[au]-b.lo[au]),0,.99999)
        v=np.clip((wv-b.lo[av])/(b.hi[av]-b.lo[av]),0,.99999)
        material=b.material
        base=np.array(COLORS[material], dtype=np.float32)
        if material=="carton":
            base+=b.variation%26-13
        # World-space texture and baked contact shading on vertical faces.
        texture=(1.1*np.sin(wu*93+wv*151)+.8*np.sin(wu*43-wv*71))
        if material=="wall":
            texture-=7*(np.mod(wu,1.35)<.022)+4*(np.mod(wv,3.2)<.015)
            texture+=np.where(wv<.88,-35,0)+np.where((wv>.88)&(wv<.99),-52,0)
        elif material=="shutter":
            texture+=7*np.cos(wv*56)-10*(np.mod(wv,.111)<.013)
        elif material in ("carton","crate"):
            if material=="carton":
                tape=(abs(u-.5)<.030) if axis!=2 else (abs(u-.5)<.035)|(abs(v-.5)<.032)
                texture+=tape*23
                sticker=(u>.10)&(u<.32)&(v>.41)&(v<.62)&(axis!=2)
                texture+=sticker*(53-31*((v>.50)&(v<.58)&(np.mod(u*100,3)<1)))
            else:
                texture-=11*((np.mod(u*5,1)<.12)|(np.mod(v*3,1)<.09))
            texture-=7*((u<.018)|(u>.982)|(v<.026)|(v>.985))
        elif material=="pallet":
            texture-=22*(np.mod(wu,.26)<.088)
        elif material in ("bollard","guard"):
            texture-=53*((wv>.29)&(np.mod(wv+wu*.6,.43)<.15))
        elif material=="steel":
            texture-=18*((np.mod(wv,.155)<.022)&(abs(u-.5)<.13))
        elif material=="beam":
            texture-=7*((v<.11)|(v>.87))
        if axis!=2:
            texture-=7*np.exp(-v*8)
        if material in ("dock","tag") and axis!=2:
            atlas=label_texture(material,b.variation)
            # Texture left-right follows the orientation of the visible face.
            uu=1-u if (axis==0 and sign<0) or (axis==1 and sign>0) else u
            base=atlas[((1-v)*(atlas.shape[0]-1)).astype(int),
                       (uu*(atlas.shape[1]-1)).astype(int)]
        if material in ("carton","crate") and axis!=2:
            texture-=13*np.exp(-(1-v)*3.8)
        shade=((.81 if axis==0 else .90) if sign<0 else .96) if axis!=2 else (1.06 if sign>0 else .76)
        if material=="light":
            shade=1.04
        return np.clip(base*shade+texture[:,None],0,255).astype(np.uint8)

    def render(self,x,y,yaw):
        s,c=math.sin(yaw),math.cos(yaw)
        dx=c+s*self.across
        dy=s-c*self.across
        image,zbuffer=self.background(x,y,dx,dy)
        eye=np.array([x,y,CAM_Z],dtype=np.float32)
        offset=self.corners-eye
        forward=offset[:,:,0]*c+offset[:,:,1]*s
        side=offset[:,:,0]*s-offset[:,:,1]*c
        # Bounding boxes clip to the view frustum before pixel ray tests.
        clip=.12
        valid=((eye[self.axes]-self.planes)*self.normals>0)&(forward.max(axis=1)>clip)
        valid&=~(np.all(side<-.76*forward,axis=1)|np.all(side>.76*forward,axis=1))
        safe=np.maximum(forward,clip)
        px=self.width*.5+self.focal*side/safe
        py=self.horizon-self.focal*offset[:,:,2]/safe
        ix0=np.clip(np.floor(px.min(axis=1)).astype(int),0,self.width)
        ix1=np.clip(np.ceil(px.max(axis=1)).astype(int),0,self.width)
        iy0=np.clip(np.floor(py.min(axis=1)).astype(int),0,self.height)
        iy1=np.clip(np.ceil(py.max(axis=1)).astype(int),0,self.height)
        valid&=(ix1>ix0)&(iy1>iy0)
        indices=np.where(valid)[0]
        # Fill nearest surfaces first; most distant faces never require texturing.
        for idx in indices[np.argsort(forward[indices].min(axis=1))]:
            b,axis,au,av,sign,plane,_=self.faces[idx]
            xs=slice(ix0[idx],ix1[idx])
            ys=slice(iy0[idx],iy1[idx])
            rays=(dx[:,xs],dy[:,xs],self.up[ys,:])
            with np.errstate(divide="ignore",invalid="ignore"):
                depth=(plane-eye[axis])/rays[axis]
                patch=zbuffer[ys,xs]
                near=(depth>clip)&(depth<patch)
                if not np.any(near):
                    continue
                wu=eye[au]+rays[au]*depth
                wv=eye[av]+rays[av]*depth
            mask=near&(wu>=b.lo[au])&(wu<=b.hi[au])&(wv>=b.lo[av])&(wv<=b.hi[av])
            if mask.any():
                pu=np.broadcast_to(wu,patch.shape)[mask]
                pv=np.broadcast_to(wv,patch.shape)[mask]
                patch[mask]=np.broadcast_to(depth,patch.shape)[mask]
                image[ys,xs][mask]=self.texture(b,axis,sign,au,av,pu,pv)
        return Image.fromarray(image)

    def jpeg(self,x,y,yaw):
        stream=io.BytesIO()
        self.render(x,y,yaw).save(stream,format="JPEG",quality=82,subsampling=1)
        return stream.getvalue()
