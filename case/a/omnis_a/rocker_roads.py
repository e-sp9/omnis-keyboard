"""Check actual roads across and along the teeth and both rocker bearings."""

import json
from pathlib import Path
import sys
import zipfile

import numpy as np

from . import door, geom, rear_roads, toolpaths
from .params import DEFAULT


def ends(layers, name, p):
    """Root, middle and tip. Beyond the last two centre lines check the filled footprint."""
    f = door.frame(p)
    side = -1 if name == "right_foot" else 1
    out = {}
    def trace(tag, base, along, width, length, zs):
        origin, axis = np.array(base), np.array(along)
        across = np.array([-axis[1],axis[0]])
        stations = [.1,length/2,length-.24]
        counts = [[] for u in stations]
        holes, nose, lip = [], [], []
        # Include the last 0.24 mm of the bearing, where the nozzle returns.
        # Trim the two rounded corners but do not count an isolated tip as support.
        half = min(.50,width/2-.30)
        span = length-.04
        target = geom.rect(*(axis*span/2),*(abs(axis)*span+abs(across)*2*half))
        bounds = np.r_[origin-6,origin+6]
        for h in zs:
            paths = layers[round(h,3)]
            for bucket,u in zip(counts,stations):
                middle = origin+u*axis
                a,b = middle-(width/2+.15)*across,middle+(width/2+.15)*across
                bucket.append(toolpaths._walls(paths,a,b,.08))
            block = rear_roads.ink(paths,origin,bounds)
            holes.append((target-block).area())
            # Test the extreme 0.24 mm beyond the last transverse section.
            load = geom.rect(*(axis*(length-.14)),*(abs(axis)*.20+abs(across)*2*half))
            lip.append((load-block).area())
            strip = geom.rect(*(axis*(length-.1)),*(abs(axis)*.6+abs(across)*.5))
            reach = (strip ^ block).bounds()
            nose.append(float(max(np.dot(v,axis) for v in (reach[:2],reach[2:]))))
        out[tag] = dict(layers=len(zs), stations_mm=stations, centre_min=[min(v) for v in counts],
                        length_mm=length, tip_ink_mm=min(nose), missing_mm2=max(holes), nose_gap_mm2=max(lip))
    if name == "battery_door":
        for i,y in enumerate(f.dogs):
            trace("dog"+str(i),(door.DOG[1],y),(-1,0),p.door_dog_width,
                  door.DOG[1]-door.DOG[0],np.arange(8.,8.81,.2))
        t,w,h = p.door_leaf
        support = [toolpaths._walls(layers[round(z,3)],(door.CAM_X-.2,f.cy),(door.CAM_X+t+.2,f.cy),.08)
                   for z in np.arange(door.STRIP_TOP+.2,h+.01,.2)]
        out["spring"] = dict(layers=len(support),centre_min=[min(support)])
    elif name.endswith("_foot") or name=="door_fit_test":
        a,b,length,_ = door.PIVOT
        x = side*(f.xh+(b-a)/2)
        for i,(y,sign) in enumerate(((f.y0-f.gap,1),(f.y1+f.gap,-1))):
            trace("bearing"+str(i),(x,y),(0,sign),a+b,length,np.arange(2.8,3.81,.2))
        for i,y in enumerate(f.dogs):
            trace("catch"+str(i),(side*f.wall,y),(side,0),p.door_dog_width+1.2,
                  door.LEDGE_X-f.wall,np.arange(5.8,6.41,.2))
    return out


def bridges(layers,p, step=.05):
    """Measure actual unsupported distance along bridge roads, including internal infill."""
    from scipy.spatial import cKDTree
    total = endpoints = disconnected = 0
    span = longest = 0.
    issue = []
    for z,paths in layers.items():
        spans = [(i,a,b,w) for i,(a,b,w,k) in enumerate(paths) if k=="Bridge" and np.linalg.norm(a-b)>=.8]
        if not spans:
            continue
        last = layers[round(z-p.layer,3)]
        # A sampled lower road underestimates its continuous footprint.
        a,b,w,_ = zip(*last)
        a,b,w = np.asarray(a),np.asarray(b),np.asarray(w)
        n = np.maximum(1,np.ceil(np.linalg.norm(a-b,axis=1)/step).astype(int))+1
        ids = np.repeat(np.arange(len(n)),n)
        t = (np.arange(n.sum())-np.repeat(n.cumsum()-n,n))/(n[ids]-1)
        points = a[ids]+(b-a)[ids]*t[:,None]
        bins = np.floor(w[ids]/.04)
        trees = [(cKDTree(points[bins==key]),min(w[ids[bins==key]])) for key in np.unique(bins)]
        for index,start,end,width in spans:
            length = float(np.linalg.norm(end-start))
            count = int(np.ceil(length/step))
            ps = np.linspace(start,end,count+1)
            free = np.ones(count+1,dtype=bool)
            for tree,base in trees:
                free &= tree.query(ps)[0]>(width+base)/2
            seq = np.flatnonzero(np.diff(np.r_[False,free,False]))
            lengths = np.diff(seq.reshape((-1,2)),axis=1).ravel()*length/count
            longest = max(longest,length)
            span = max(span,float(max(lengths,default=0.)))
            total += 1
            for i in (0,-1):
                if free[i]:
                    endpoints += 1
                    adjacent = index-1 if i==0 else index+1
                    # An intermediate turn of a continuous bead is not a start or stop.
                    joins = (0<=adjacent<len(paths) and paths[adjacent][3]=="Bridge" and
                             np.linalg.norm(paths[adjacent][1 if i==0 else 0]-ps[i])<.001)
                    if not joins:
                        disconnected += 1
                    issue.append([z,*ps[i].round(3).tolist(),bool(joins)])
    return dict(spans=total,max_road_mm=longest,max_unbraced_mm=span,
                unsupported_ends=endpoints,unbacked_run_ends=disconnected,examples=issue[:12],step=step)


def inspect(folder, name, p=DEFAULT):
    with zipfile.ZipFile(folder/(name+".3mf")) as archive:
        layers, support=toolpaths._segments(archive,None)
    first = rear_roads.ink(layers[p.layer],np.zeros(2),(-120,-65,120,65))
    return dict(name=name,contact_mm2=first.area(),patches=len(first.decompose()),
                support=support,layers=len(layers),sections=ends(layers,name,p),
                bridge=bridges(layers,p),**rear_roads.adhesion(layers,p.layer))


def problems(record):
    failures=[]
    if record["patches"]!=1 or record["support"] or not record["contact_mm2"] or record["floating_islands"]:
        failures.append("contact")
    if record["bridge"]["unsupported_ends"]:
        failures.append("bridge")
    for key,detail in record["sections"].items():
        if min(detail["centre_min"])<2 or detail.get("nose_gap_mm2",0.)>1e-5:
            failures.append(key)
    return failures


def main(folder):
    failures=[]
    for name in ("left_foot","right_foot","door_fit_test","battery_door","battery_strap"):
        record=inspect(Path(folder),name)
        print(json.dumps(record),flush=True)
        failures.extend(name+" "+key for key in problems(record))
    if failures:
        raise SystemExit(", ".join(failures))


if __name__=="__main__":
    main(sys.argv[1])
