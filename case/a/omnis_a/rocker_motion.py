"""Cross-check the paths against the exported triangles independently of the flexure model."""
from itertools import product
import json
from pathlib import Path

import numpy as np
from manifold3d import Manifold

from . import assembly, door, door_checks as audit, fixtures, geom, shell


def volume(a,b):
    return abs((a^b).volume())


def side_load(p,host,lid):
    """Rigid travel before a side load meets its first stop.

    The derivative of overlap volume with displacement is projected area.
    Quote pressure only under the explicit uniform-bearing hypothesis.
    Recheck the loaded cover against a direct lift at that stop.
    """
    result=[]
    for direction in ((-1,0,0),(1,0,0),(0,-1,0),(0,1,0)):
        vec=np.array(direction)
        lo,hi=0.,1.
        for _ in range(20):
            x=(lo+hi)/2
            if volume(lid.translate(x*vec),host)>1.e-6:
                hi=x
            else:
                lo=x
        shifted=lid.translate(lo*vec)
        row=dict(direction=direction,free=lo,lift_005=volume(shifted.translate((0,0,-.05)),host))
        for dx in (.001,.01):
            area=(volume(shifted.translate(dx*vec),host)-volume(shifted,host))/dx
            row[str(dx)]=dict(projected_mm2=area,pressure_5N_MPa=5/area if area>0 else None)
        result.append(row)
    return result


def meshes(p):
    from check import load_manifold
    stl=Path(__file__).resolve().parents[1]/"stl"
    lid=door.from_print(p,load_manifold(stl/"battery_door.stl")[1])
    return lid,{side:shell.foot_from_print(p,load_manifold(stl/f"{side}_foot.stl")[1],side)
                for side in ("left","right")}


def ribbon(p,host,lid):
    f=door.frame(p)
    parts=dict(frame=host,box=door.holder(p),strap=door.strap_world(p,lift=p.door_ribbon),
               cell=door.cell(p,14.5,50.5,p.door_ribbon))
    result={}
    for raised in (False,True):
        band=door.ribbon(p,raised)
        end=band.bounding_box()[2]
        fits={k:volume(band,v) for k,v in parts.items()}
        fits.update(ends_mm=end,over_lip=f.zb-end,gap_lid=band.min_gap(lid,5.),solids=len(band.decompose()))
        if raised:
            for r in (3.,4.,5.,6.):
                for sign in (-1,1):
                    thumb=Manifold.sphere(r,48).translate((f.cx-2.26+sign*(r+.13),f.cy,end+1.0))
                    fits[f"pinch_{r}_{sign}"]={k:volume(thumb,v) for k,v in dict(parts,tab=band).items()}
        result["up" if raised else "down"]=fits
    # The root stays put on the retaining plate. A shifting box can pinch it.
    clamp=door.ribbon(p)^geom.box(15.15,15.75,f.cy-16,f.cy+16,f.top-9.0,f.top+.01)
    result["root_at_width_limits"]=[]
    for width in (-.5,0.,.5):
        for sign in (-1,1):
            dx=sign*(p.aa_play-width/2.)
            shifted=door.holder(p,dw=width).translate((dx,0,0))
            result["root_at_width_limits"].append(dict(width=f.w+width,x=dx,hit=volume(clamp,shifted)))
    # Sweep the box along the allowed horizontal travel. The root is stationary,
    # so its inner edge, not the wall of the pocket, can be the first contact.
    result["root_free_mm"]=[]
    for width in (-.5, 0., .5):
        travel=p.aa_play-width/2
        case=door.holder(p,dw=width)
        checks=[(x,volume(clamp,case.translate((x,0,0)))) for x in np.arange(-travel,travel+.001,.005)]
        good=[x for x,hit in checks if hit<1.e-6]
        result["root_free_mm"].append(dict(width=f.w+width,range=[min(good),max(good)] if good else None,
                                            centred_hit=volume(clamp,case),step=.005))
    result["blocked_return"]=volume(door.ribbon(p,True),lid)
    result["tensile_MPa_at_5N"]=[5/(n*3.5*p.door_ribbon) for n in (2,1)]
    return result


def sockets(p,host,side):
    lay=assembly.layout(p,side)
    part=fixtures.socket_envelopes(p,lay)
    out=dict(nominal=host.min_gap(part,10.))
    for xy,z in ((.15,.10),(.30,.20),(.30,.30)):
        limits=[host.min_gap(part.translate((x,y,h)),10.) for x,y,h in product((-xy,xy),(-xy,xy),(-z,z))]
        out[f"{xy}_{z}"]=min(limits)
    return out


def extraction_envelope(p,host):
    """Fixed root excluded. Carry a bounding block around either state of the free fold."""
    f=door.frame(p)
    aa=door.cell(p,14.5,50.5,p.door_ribbon)
    moving=aa+door.sling(p)
    wall=audit._local(host,p)
    width=f.w+p.aa_box_tol
    dx=audit.POSITION+(width-2*door.HOLDER.wall-14.5)/2+audit.FAT
    dy=audit.POSITION+p.aa_length_tol/2+.20+audit.FAT
    tight=wall.minkowski_sum(geom.box(-dx,dx,-dy,dy,-.60,.60))
    free=geom.box(f.cx-2.4,f.cx+7.2,f.cy-15.75,f.cy+15.75,
                  door.ribbon(p,True).bounding_box()[2],f.axis-f.radius)
    path=(moving+free).minkowski_sum(geom.box(-.00001,.00001,-.00001,.00001,-25.,0.))
    strokes={}
    for offset in (0.,.25,.6):
        part=path.translate((0,-offset,0))
        strokes[offset]=[volume(wall,part),volume(tight,part),volume(door.holder(p),part)]
    # Include the end-wall tolerance and the folded tail in the recentering trial.
    # Never replace the original path with a hand-picked passing offset.
    envelope = moving + free
    def oblique(extra):
        return max(volume(door.exchange(p, envelope,
                       q-np.interp(a, [0,7,12,15,16], [0.,0.,extra,extra,0.]), a, z), tight)
                   for q, a, z in door.extraction())

    # Deliberately stronger control than a round cell. Rectangular column
    # over the whole opening, including the ends outside the rounded cell.
    column=geom.box(f.cx-7.3,f.cx+7.3,f.box_y[0]+2,f.box_y[1]-2,f.zb-10,f.rim)
    return dict(vertical=strokes,negative_first=oblique(0.),
                recentered=[dict(extra=q, with_end_wall=oblique(q),
                                 **audit.cell_path(p,host,moving,recenter=q))
                            for q in (.10,.15,.20,.25,.30)],
                column=[volume(column,wall),volume(column,tight)])


def about(p,lid,x,deg):
    f=door.frame(p)
    return lid.translate((-x,0,-f.zh)).rotate((0,deg,0)).translate((x,0,f.zh))


def pitch(p,lid,t):
    f=door.frame(p)
    y=f.cy-16.
    return lid.translate((0,-y,-f.zh)).rotate((-t,0,0)).translate((0,y,f.zh))


def mobility(p,host,lid):
    """Try to bypass the detent with a different centre, including a single catch."""
    from .rocker_force import rigid, follower
    f=door.frame(p)
    free=rigid(p,lid)
    sample=follower(p,host,lid)
    c=door.cell(p,14.5,50.5,p.door_ribbon)
    band=door.ribbon(p)
    box=door.holder(p)
    keep=box+c+band
    def lift(m):
        path=m.minkowski_sum(geom.box(-1e-5,1e-5,-1e-5,1e-5,-18.,0.))
        return volume(path,host)
    def room(m,direction):
        lo,hi=0.,2.
        for _ in range(13):
            q=(lo+hi)/2
            if volume(m.translate(np.multiply(direction,q)),host)>audit.ZERO:
                hi=q
            else:
                lo=q
        return lo
    shifted=[]
    for a in (0.,2.,6.,12.,18.,22.,24.,25.,26.,27.,28.,29.,30.):
        turned=door.tilt(p,free,a)
        shifted.append(dict(a=a,overlap=volume(turned,host),lift=lift(turned),
                            room=[room(turned,v) for v in ((1,0,0),(-1,0,0),(0,0,1),(0,0,-1))]))
    # The whole leaf and cam are present here. A postulated pivot is not imposed
    # on the free cover. Keep the worst clash over each trajectory, not just its end.
    bypass=[]
    for x in (5.4,11.,18.,20.,21.,22.,22.5):
        path=[about(p,lid,x,a) for a in np.arange(0.,28.01,.25)]
        hits=[volume(m,host) for m in path]
        pulled=path[-1]
        bypass.append(dict(axis=x,worst=max(hits),first=next((i/4 for i,v in enumerate(hits) if v>audit.ZERO),None),
                            desk_2=p.pad_lift+path[8].bounding_box()[2]-f.zb,
                            release=lift(pulled),service=max(volume(m,keep) for m in path[::4])))
    # Try an end-to-end tilt, then translate toward the open side. A near-flat
    # assembly error is included, not just the obviously raised case.
    missed=[]
    for a,t in ((0.,.3),(0.,1.),(0.,2.),(5.,1.),(12.,1.),(21.,1.5),(25.,1.)):
        m=pitch(p,about(p,lid,11.,a),t)
        capture=[]
        for sign in (-1,1):
            key=door.keys(p)^geom.box(3.,10.,f.cy+16*sign-3,f.cy+16*sign+3,f.zb,0.)
            grip=pitch(p,about(p,key,11.,a),t)
            capture.append(lift(grip))
        missed.append(dict(angle=a,twist=t,hit=volume(m,host),lift_each=capture,
                           desk=p.pad_lift+m.bounding_box()[2]-f.zb))
    # Warp only the span above the skin. Use a fixed end shape with a rigid
    # central boss. Resample the few long triangles before deflecting them.
    beam=(lid-free).refine_to_length(.6)
    def deflect(pts):
        u=np.clip((abs(pts[:,1]-f.cy)-2.)/(p.door_leaf[0]/2-2.),0,1)
        pts[:,0]+=delta*(1-3*u**2+2*u**3)
        return pts
    contact=[]
    for a in np.arange(0.,28.01,.25):
        delta=sample(a)[0]
        b=beam.warp_batch(deflect) if delta else beam
        moved=door.tilt(p,b,a)
        contact.append([a,delta,volume(host,moved),volume(keep,moved)])
    return dict(trajectories=bypass,play=shifted,partial=missed,beam=contact,
                minimum_band=min(door.tilt(p,free,a).min_gap(band,6) for a in np.arange(0.,28.01,.5)))


def hand(p,host,lid):
    f=door.frame(p)
    angle=p.door_tilt
    raised=door.moving(p,lid,angle)
    out=[]
    for r in (5.,6.,7.):
        tip=Manifold.sphere(r,48).translate((0,f.cy,f.zb-r-.1))
        for tx in np.arange(45.,20.,-.05):
            if volume(tip.translate((tx,0,0)),raised)>1.e-6:
                break
        index=tip.translate((tx+.05,0,0))
        for x in (11.,12.,13.,14.,15.,16.):
            pad=Manifold.sphere(r,48).translate((x,f.cy,f.zb+p.door_recess-r))
            normal=[]
            vertical=[]
            for a in np.arange(0.,angle+.01,1.):
                t=np.radians(a)
                h=(f.xh-x)*np.tan(t)+(p.door_pivot_z-p.door_recess+r)*(1-1/np.cos(t))
                straight=pad.translate((0,0,h))
                normal.append(door.tilt(p,pad,a).min_gap(host,8.))
                vertical.append(straight.min_gap(host,8.))
            out.append(dict(diameter=2*r,x=x,normal=min(normal),vertical=min(vertical),
                            raised_edge=f.zb-raised.bounding_box()[2],grip=raised.bounding_box()[3]-tx-.05+r,
                            approach=max(volume(tip.translate((q,0,0)),host) for q in np.arange(tx+.05,45.,.5)),
                            separation=straight.min_gap(index,35.),
                            withdrawal=max(volume(host,m.translate((0,0,-z)))
                                           for z in np.arange(0,18.1,.5) for m in (index,straight))))
    return out


def inclined(p,host,side):
    from .rocker_limits import tilt_limits
    f=door.frame(p)
    dz,sx,sy=tilt_limits(p,side)["plane"]
    aa=door.cell(p,14.5,50.5,p.door_ribbon)
    moving=aa+door.sling(p)
    wall=audit._local(host,p)
    tr=[[1,0,-sx,sx*f.top],[0,1,-sy,sy*f.top],[sx,sy,1,dz-sx*f.cx-sy*f.cy]]
    path=[door.exchange(p,moving,*i).transform(tr) for i in door.extraction()]
    return dict(plane=[dz,sx,sy],shell=volume(door.holder(p).transform(tr),host),
                fixed_root=volume(door.ribbon(p),door.holder(p).transform(tr)),
                vertical=[max(volume(wall,path[0].translate((0,-q,-z))) for z in np.arange(0.,24.,.25))
                          for q in (0.,.25,.6)],negative_first=max(volume(wall,v) for v in path))


def main():
    from .params import DEFAULT as p
    lid,hosts=meshes(p)
    for side,base in hosts.items():
        host=audit._local(base,p)
        for name,data in (("mobility",lambda:mobility(p,host,lid)),("fingers",lambda:hand(p,host,lid)),
                          ("ribbon",lambda:ribbon(p,base,lid)),("lateral",lambda:side_load(p,host,lid)),
                          ("inclined",lambda:inclined(p,base,side)),("exchange",lambda:extraction_envelope(p,base)),
                          ("socket",lambda:sockets(p,base,side))):
            print(json.dumps([side,name,data()],allow_nan=False),flush=True)


if __name__=="__main__":
    main()
