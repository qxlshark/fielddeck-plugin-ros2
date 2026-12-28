"""Metric geometry, navigation and range sensing for the synthetic warehouse."""

import heapq
import math
from dataclasses import dataclass

import numpy as np


X0, Y0, RES = -6.0, -10.0, 0.1
WIDTH, HEIGHT = 280, 200
LAT0, LON0 = 31.22222, 121.45322
CAM_Z, LASER_Z = 1.05, 0.75


@dataclass(frozen=True)
class Box:
    lo: tuple
    hi: tuple
    material: str
    variation: int = 0


def make_scene():
    solids = []
    footprints = []

    def box(a, b, material, variation=0):
        solids.append(Box(a, b, material, variation))

    def footprint(x0, y0, x1, y1):
        footprints.append((x0, y0, x1, y1))

    # The wall faces sit inside the extent of the published cost grid.
    for x0, y0, x1, y1 in [
        (-6, -10, -5.7, 10), (21.7, -10, 22, 10),
        (-6, -10, 22, -9.7), (-6, 9.7, 22, 10),
    ]:
        box((x0, y0, 0), (x1, y1, 5.4), "wall")
        footprint(x0, y0, x1, y1)

    # Three-tier storage racks on painted concrete plinths.
    rng = np.random.default_rng(431)
    for row, yc in enumerate((-7.5, -3.75, 3.75, 7.5)):
        start = -3.6 if row % 2 else -2.3
        bays, pitch, depth = 5, 3.8, 1.72
        ya, yb = yc - depth / 2, yc + depth / 2
        end = start + pitch * bays
        footprint(start - .13, ya - .1, end + .13, yb + .1)
        for col in range(bays + 1):
            x = start + col * pitch
            for y in (ya, yb):
                box((x-.07, y-.055, .02), (x+.07, y+.055, 4.18), "steel", col)
                box((x-.12, y-.09, 0), (x+.12, y+.09, .33), "guard")
        for shelf, level in enumerate((.24, 1.70, 3.12)):
            for col in range(bays):
                xa = start + col * pitch
                box((xa, ya-.022, level-.14), (xa+pitch, yb+.022, level), "beam")
                if row in (1,2) and (col+shelf) % 3 == 0:
                    edge = yb if yc < 0 else ya-.027
                    box((xa+.22, edge, level-.122),
                        (xa+1.12, edge+.027, level-.016), "tag", 10*row+col)
                for pack in range(3):
                    if rng.uniform() < (.24 if shelf == 2 else .08):
                        continue
                    px = xa+.15+pack*1.17+rng.uniform(0,.09)
                    py = ya+.09+rng.uniform(0,.21)
                    w, d = rng.uniform(.78,1.13), rng.uniform(1.14,1.41)
                    h = rng.uniform(.55,.99)
                    box((px-.025, py-.025, level), (px+w+.025, py+d+.025, level+.095), "pallet")
                    material = "crate" if (col+row+shelf+pack) % 9 == 0 else "carton"
                    box((px,py,level+.095), (px+w,py+d,level+h), material, int(rng.integers(1000)))

    # Shutter, lintel, dock number and bollards at the end of the main aisle.
    box((21.56,-2.28,.015), (21.70,2.28,3.38), "shutter")
    box((21.44,-2.49,3.38), (21.72,2.49,3.66), "steel")
    box((21.40,-1.43,3.82), (21.69,1.43,4.54), "dock")
    for y in (-2.38,2.38):
        box((21.44,y-.09,0), (21.7,y+.09,3.4), "guard")
        box((20.96,y-.10,0), (21.14,y+.10,1.04), "bollard")
        footprint(20.96,y-.10,21.14,y+.10)
    # Cross beams and clerestory light fixtures.
    for x in np.arange(-5,22,3.95):
        box((x,-9.7,4.84), (x+.13,9.7,5.25), "girder")
        for y in (-6,0,6):
            box((x+.2,y-1.04,4.86), (x+.4,y+1.04,5.02), "light")
    return solids, footprints


class Warehouse:
    def __init__(self):
        self.boxes, footprints = make_scene()
        xs = X0+(np.arange(WIDTH)+.5)*RES
        ys = Y0+(np.arange(HEIGHT)[:, None]+.5)*RES
        clearance = np.full((HEIGHT,WIDTH), np.inf)
        for x0,y0,x1,y1 in footprints:
            dx = np.maximum(np.maximum(x0-xs,xs-x1),0)
            dy = np.maximum(np.maximum(y0-ys,ys-y1),0)
            clearance = np.minimum(clearance, np.hypot(dx,dy))
        self.clearance = clearance
        self.cost = np.rint(80*np.clip(1-clearance/.90,0,1)**1.25).astype(np.int8)
        self.cost[clearance < .0001] = 100
        self.az = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        self.slopes = np.tan(np.radians(np.linspace(-24,21,26)))[:,None]
        self.scan_boxes = [b for b in self.boxes if b.material not in ("tag","light","pallet")]

    def cell(self, x, y):
        return (int(math.floor((x-X0)/RES)), int(math.floor((y-Y0)/RES)))

    def clear(self, x, y):
        i,j = self.cell(x,y)
        return 0<=i<WIDTH and 0<=j<HEIGHT and self.clearance[j,i]>.31

    def route(self, start, end):
        if not self.clear(*end):
            return []
        # Plan on 20 cm cells with eight-connected edges and clearance cost.
        def key(p):
            i,j = self.cell(*p)
            return (i//2,j//2)

        def center(k):
            return (X0+(2*k[0]+1)*RES, Y0+(2*k[1]+1)*RES)

        def visible(a,b):
            n = max(1, int(math.dist(a,b)/.08))
            return all(self.clear(a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n)
                       for i in range(n+1))

        if visible(start,end):
            return [end]
        first,last = key(start),key(end)
        frontier, costs, parent = [(0,first)], {first:0}, {}
        while frontier:
            _, curr = heapq.heappop(frontier)
            if curr == last:
                way = [end]
                while curr != first:
                    way.append(center(curr))
                    curr = parent[curr]
                way.append(start)
                way.reverse()
                simplified = []
                anchor = 0
                while anchor < len(way)-1:
                    nxt = anchor+1
                    while nxt+1 < len(way) and visible(way[anchor], way[nxt+1]):
                        nxt += 1
                    simplified.append(way[nxt])
                    anchor = nxt
                return simplified
            for di,dj in ((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)):
                adj = (curr[0]+di, curr[1]+dj)
                point = center(adj)
                if not self.clear(*point):
                    continue
                if di and dj and (not self.clear(*center((curr[0]+di,curr[1])))
                                  or not self.clear(*center((curr[0],curr[1]+dj)))):
                    continue
                i,j = self.cell(*point)
                penalty = 1 + float(self.cost[j,i])/50
                candidate = costs[curr] + math.hypot(di,dj)*penalty
                if candidate < costs.get(adj,math.inf):
                    parent[adj], costs[adj] = curr,candidate
                    heapq.heappush(frontier,(candidate+math.dist(adj,last),adj))
        return []

    def scan(self, x, y, yaw):
        """Intersect 26 elevation channels with solid bodies in polar coordinates."""
        ca,sa = np.cos(self.az+yaw),np.sin(self.az+yaw)
        ca = np.where(abs(ca)<1e-8,1e-8,ca)
        sa = np.where(abs(sa)<1e-8,1e-8,sa)
        slopes = self.slopes
        radius = np.repeat(np.where(slopes<0,-LASER_Z,5.25-LASER_Z)/slopes,len(ca),axis=1)
        strength = np.full(radius.shape,18.0)
        vertical_hit = np.zeros(radius.shape,dtype=bool)
        reflect = {"wall":51,"carton":64,"steel":117,"beam":180,"guard":204,
                   "shutter":102,"bollard":195,"crate":89,"dock":138,"girder":110}
        for b in self.scan_boxes:
            a0,a1=(b.lo[0]-x)/ca,(b.hi[0]-x)/ca
            b0,b1=(b.lo[1]-y)/sa,(b.hi[1]-y)/sa
            near = np.maximum(np.minimum(a0,a1),np.minimum(b0,b1))
            far = np.minimum(np.maximum(a0,a1),np.maximum(b0,b1))
            cols = np.where((far>=near)&(far>.15)&(near<32))[0]
            if not len(cols):
                continue
            t0,t1=(b.lo[2]-LASER_Z)/slopes,(b.hi[2]-LASER_Z)/slopes
            entry = np.maximum(near[cols],np.minimum(t0,t1))
            exit_dist = np.minimum(far[cols],np.maximum(t0,t1))
            closer = (entry>.15)&(entry<=exit_dist)&(entry<radius[:,cols])
            radius[:,cols]=np.where(closer,entry,radius[:,cols])
            strength[:,cols]=np.where(closer,reflect.get(b.material,70),strength[:,cols])
            vertical_hit[:,cols] |= closer
        z = np.clip(LASER_Z+radius*slopes,0,5.25)
        # Decimate horizontal floor/roof returns to retain shelf details in the display.
        row,col = np.indices(radius.shape)
        keep=(radius<32)&(vertical_hit|((col+row*5)%5==0))
        body=np.stack((radius*np.cos(self.az),radius*np.sin(self.az),z,
                       strength+5*np.sin(col*1.7+row*.8)),axis=-1)[keep].astype('<f4')
        world=body.copy()
        c,s=math.cos(yaw),math.sin(yaw)
        world[:,0]=x+body[:,0]*c-body[:,1]*s
        world[:,1]=y+body[:,0]*s+body[:,1]*c
        return body,world
