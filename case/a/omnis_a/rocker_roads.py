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
        transverse, voids, failed = [], [], []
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
            # Across the ends of a U-turn the ray along the local width misses
            # both roads. Cross the other axis as well, within the part.
            crossing=toolpaths._walls(paths,origin-.01*axis,origin+(length+.01)*axis,.08)
            transverse.append(crossing)
            block = rear_roads.ink(paths,origin,bounds)
            holes.append((target-block).area())
            # Test the extreme 0.24 mm beyond the last transverse section.
            load = geom.rect(*(axis*(length-.14)),*(abs(axis)*.20+abs(across)*2*half))
            lip.append((load-block).area())
            # Is there a continuous material path across the entire load zone?
            # Keep raw gap areas, even when the path has two or more walls.
            band=block ^ geom.rect(*(axis*(length/2)),*(abs(axis)*length+abs(across)*.8))
            links=0
            for component in band.decompose():
                box=component.bounds()
                ends=sorted(np.dot(q,axis) for q in (box[:2],box[2:]))
                if ends[0]<=.04 and ends[1]>=length-.04:
                    links+=1
            voids.append(links)
            if not links or (crossing<2 and min(c[-1] for c in counts)<2 and (load-block).area()>1e-5):
                failed.append(float(h))
            strip = geom.rect(*(axis*(length-.1)),*(abs(axis)*.6+abs(across)*.5))
            reach = (strip ^ block).bounds()
            nose.append(float(max(np.dot(v,axis) for v in (reach[:2],reach[2:]))))
        out[tag] = dict(layers=len(zs), stations_mm=stations, centre_min=[min(v) for v in counts],
                        across_min=min(transverse), paths_min=min(voids), broken=failed,
                        length_mm=length, tip_ink_mm=min(nose), missing_mm2=max(holes), nose_gap_mm2=max(lip))
    if name == "battery_door":
        for i,sign in enumerate((-1,1)):
            trace("ear"+str(i),(f.xh,f.cy+sign*26.95),(0,sign),1.2,1.65,[1.4,1.6,1.8,2.])
            trace("key"+str(i),(7.,f.cy+sign*16),(-1,0),4.,2.14,np.arange(3.2,5.01,.2))
            trace("beam"+str(i),(7.82,f.cy+sign*2.2),(0,sign),1.04,2.6,np.arange(2.8,4.41,.2))
        trace("nose",(7.35,f.cy),(-1,0),4.,.95,[3.8,4.])
    elif name.endswith("_foot") or name=="door_fit_test":
        for i,sign in enumerate((-1,1)):
            trace("bearing"+str(i),(side*22.65,f.cy+sign*29.3),(0,-sign),1.05,2.06,[2.8,3.,3.2])
            trace("catch"+str(i),(side*4.65,f.cy+sign*16),(side,0),3.,1.51,[1.2,1.4,1.6])
            trace("limit"+str(i),(side*8.3,f.cy+sign*16),(side,0),4.,1.66,[13.4,13.6])
    return out


def bridges(layers,p, step=.05):
    """Measure actual unsupported distance along bridge roads, including internal infill."""
    from scipy.spatial import cKDTree
    total = endpoints = disconnected = 0
    span = longest = 0.
    issue = []
    for z,paths in layers.items():
        spans = [(i,a,b,w) for i,(a,b,w,k) in enumerate(paths) if k=="Bridge" and np.linalg.norm(a-b)>0]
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
                    # Resolve borderline cases with the true distance to the
                    # segment and its own extrusion width, without width bins.
                    v=b-a
                    t=np.clip(((ps[i]-a)*v).sum(axis=1)/np.maximum((v*v).sum(axis=1),1e-18),0,1)
                    distance=np.linalg.norm(ps[i]-a-t[:,None]*v,axis=1)
                    if np.min(distance-(w+width)/2)<=0.:
                        continue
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


def wall_bridges(layers, p=DEFAULT):
    """Check both anchors of every overhanging perimeter in the full part.

    Keep the order of extrusion. A road over a gap is a bridge only when
    the same continuous bead rests on the previous layer at *both* ends.
    """
    from scipy.spatial import cKDTree
    total=bad=0
    longest=0.
    examples=[]
    for z,paths in sorted(layers.items()):
        if z<=p.layer:
            continue
        sub=[]
        for i,(a,b,w,k) in enumerate(paths):
            if k not in ("Outer wall","Overhang wall","Inner wall"):
                continue
            sub.append(i)
        if not sub:
            continue
        a,b,w,_=zip(*[paths[i] for i in sub])
        a,b,w=np.array(a),np.array(b),np.array(w)
        v=b-a
        length=np.linalg.norm(v,axis=1)
        cuts=np.maximum(1,np.ceil(length/.055).astype(int))
        ids=np.repeat(np.arange(len(a)),cuts)
        pt=a[ids]+v[ids]*((np.arange(len(ids))-np.repeat(cuts.cumsum()-cuts,cuts)+.5)/cuts[ids])[:,None]
        below=layers[round(z-p.layer,3)]
        aa,bb,ww,_=zip(*below)
        aa,bb,ww=np.array(aa),np.array(bb),np.array(ww)
        ab=bb-aa
        n=np.ceil(np.linalg.norm(ab,axis=1)/.15).astype(int)+1
        j=np.repeat(np.arange(len(n)),n)
        cloud=aa[j]+ab[j]*((np.arange(len(j))-np.repeat(n.cumsum()-n,n))/np.maximum(1,n[j]-1))[:,None]
        ds,ix=cKDTree(cloud).query(pt)
        free=ds>(w[ids]+ww[j[ix]])/2
        # Exact distance avoids a false gap near a turn or a change of width.
        for i in np.flatnonzero(free):
            d=pt[i]-aa
            t=np.clip((d*ab).sum(axis=1)/np.maximum((ab*ab).sum(axis=1),1e-12),0,1)
            free[i]=min(np.linalg.norm(d-t[:,None]*ab,axis=1)-(ww+w[ids[i]])/2)>1e-7
        if not free.any():continue
        first=np.r_[True,(np.diff(sub)!=1)|(np.linalg.norm(a[1:]-b[:-1],axis=1)>.01)]
        runs=first.cumsum()[ids]
        for run in np.unique(runs[free]):
            ii=np.flatnonzero(runs==run)
            edge=np.diff(np.r_[False,free[ii],False].astype(int))
            for start,stop in zip(np.flatnonzero(edge==1),np.flatnonzero(edge==-1)):
                span=ii[start:stop]
                dist=float((length/cuts)[ids[span]].sum())
                backed=start>0 and stop<len(ii)
                total+=1
                bad+=int(not backed)
                longest=max(longest,dist)
                examples.append((round(dist,4),z,pt[span[0]].round(3).tolist(),
                                 pt[span[-1]].round(3).tolist(),bool(backed)))
    return dict(spans=total,unanchored=bad,longest_mm=longest,
                largest=sorted(examples,reverse=True)[:8],failed=[v for v in examples if not v[-1]][:8])


def perimeter(layers,name,shape):
    """Keep all roads as possible support but restrict wall measurements to the battery bay."""
    def inside(a,b):
        x,y=np.minimum(a,b)
        u,v=np.maximum(a,b)
        if name=="right_foot":
            x,u=-u,-x
        return u>=8 and x<=34.8 and v>=-36 and y<=36
    if name.endswith("_foot"):
        layers={z:[(a,b,w,k if inside(a,b) else "other") for a,b,w,k in lines] for z,lines in layers.items()}
    return toolpaths.unsupported_walls(layers,shape=shape)


def layer_contacts(folder, layers, side, p):
    """Two equal-height pairs should be clear. The two layers straddling the land should meet."""
    with zipfile.ZipFile(folder/"battery_door.3mf") as archive:
        lid,_=toolpaths._segments(archive,None)
    result=[]
    f=door.frame(p)
    for x,y,h,w,l in ([(22.5,f.cy+sign*28.,2.6,1.,1.10) for sign in (-1,1)] +
                      [(33.8,f.cy+dy,3.4,.85,3.) for dy in (-22.,-7.,7.,22.)]):
        def at(paths,sign):
            centre=np.array([sign*x,y])
            fill=rear_roads.ink(paths,centre,np.r_[centre-4,centre+4])
            return fill.scale((sign,1.)) ^ geom.rect(0,0,w,l)
        lower,upper=(at(layers[round(z,2)],side) for z in (h,h+p.layer))
        before,after=(at(lid[round(z-p.door_recess,2)],1) for z in (h,h+p.layer))
        result.append(dict(x=x,y=y,h=h,below=(lower^before).area(),above=(upper^after).area(),
                           footprint=(upper^before).area()))
    return result


def load_sections(layers,name,p):
    """Local widths of the leaf and the arcs; retain taper layers, including single roads."""
    f=door.frame(p)
    rows=[]
    if name=="battery_door":
        for tag,x,dy,low,high in (("beam",7.82,3.1,2.8,4.4),("heel",17.47,25.1,1.2,3.4),
                                   ("arc",17.47,26.2,2.2,3.8)):
            for sign in (-1,1):
                y=f.cy+sign*dy
                for h in np.arange(low,high+.01,.2):
                    paths=layers[round(h,2)]
                    cs=rear_roads.ink(paths,np.array([x,y]),(x-1,y-1,x+1,y+1))
                    width=(cs ^ geom.rect(0,0,1.16,.1)).area()*10
                    lines=toolpaths._walls(paths,np.array([x-.61,y]),np.array([x+.61,y]),.08)
                    rows.append([tag,sign,h,width,lines])
    return rows


def as_printed(folder,layers,side,p):
    """Compare the full ink footprint in common layers at both new interfaces."""
    f=door.frame(p)
    result={}
    with zipfile.ZipFile(folder/"battery_door.3mf") as archive:
        cover,_=toolpaths._segments(archive,None)
    for label,x,dy,w,l in (("jaw",17.45,26.21,1.6,1.54),("pivot",22.55,27.98,2.40,1.8)):
        for sign in (-1,1):
            rows=[]
            y=f.cy+sign*dy
            def stamp(paths,mirror):
                centre=np.array([mirror*x,y])
                block=rear_roads.ink(paths,centre,np.r_[centre-4,centre+4])
                return block.scale((mirror,1.)) ^ geom.rect(0,0,w,l)
            for h in np.arange(1.2,4.61,.2):
                a=stamp(layers[round(h,2)],side)
                b=stamp(cover[round(h-p.door_recess,2)],1)
                rows.append([h,a.area(),b.area(),(a^b).area()])
            result[label+str(sign)]=rows
    return result


def hood_roads(layers):
    """Right c0r1 / c0r2. The silver case support slot is between these two sections."""
    rows=[]
    for y in (3,5,6,7,9,14,16,18,20,22,23,24,25):
        counts=[]
        for z in np.arange(14.,18.61,.2):
            a,b=np.array([-z+6.35,y]),np.array([-z+4.8,y])
            counts.append(toolpaths._walls(layers[round(z,1)],a,b,.08))
        rows.append(dict(y=y,walls=counts))
    return rows


def inspect(folder, name, p=DEFAULT):
    with zipfile.ZipFile(folder/(name+".3mf")) as archive:
        layers, support=toolpaths._segments(archive,None)
        shape=toolpaths.archive_shape(archive)
    first = rear_roads.ink(layers[p.layer],np.zeros(2),(-120,-65,120,65))
    joint = layer_contacts(folder,layers,-1 if name=="right_foot" else 1,p) if name.endswith("_foot") or name=="door_fit_test" else []
    return dict(name=name,profiles=load_sections(layers,name,p),
                common=as_printed(folder,layers,-1 if name=="right_foot" else 1,p) if joint else {},
                hood=hood_roads(layers) if name=="right_foot" else [],joint_mm2=joint,contact_mm2=first.area(),patches=len(first.decompose()),
                support=support,layers=len(layers),sections=ends(layers,name,p),
                bridge=bridges(layers,p),walls=perimeter(layers,name,shape),
                wall_spans=wall_bridges(layers,p),**rear_roads.adhesion(layers,p.layer))


def problems(record):
    failures=[]
    # A connected footprint can still have only one extrusion on a loaded arc.
    for tag in ("arc", "beam"):
        if any(label == tag and width > 0 and count < 2
               for label, _, _, width, count in record["profiles"]):
            failures.append(tag + "-single-road")
    if any(min(v["walls"])<2 for v in record["hood"]):
        failures.append("hood")
    if any(v["below"]>1e-5 or v["above"]>1e-5 or v["footprint"]<=0. for v in record["joint_mm2"]):
        failures.append("joint")
    if any(row[3]>1.e-5 for joint in record["common"].values() for row in joint):
        failures.append("as-printed")
    if record["patches"]!=1 or record["support"] or not record["contact_mm2"] or record["floating_islands"]:
        failures.append("contact")
    if record["wall_spans"]["unanchored"] or record["walls"]["floating_vertical_void_mm"]:
        failures.append("wall")
    if record["bridge"]["unbacked_run_ends"]:
        failures.append("bridge")
    for key,detail in record["sections"].items():
        if detail["broken"]:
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
