"""Reach probes, ribbon length and the difference between opening a fold and lifting the AA."""
import json
import numpy as np
from manifold3d import Manifold

from . import door, door_checks as audit, assembly, battery, shell
from .rocker_motion import meshes, volume
from .rocker_start import yaw
from .params import DEFAULT


def rods(p,host,lid,side):
    f=door.frame(p)
    lay=assembly.layout(p,side)
    solid=host+door.holder(p)+door.strap_world(p,lift=p.door_ribbon)
    rod=Manifold.cylinder(63,.50,.50,48).translate((0,0,-63))
    views={"closed":lid,"press":door.tilt(p,lid,5.),"raised":door.tilt(p,lid,28.),
           "partial":yaw(p,door.tilt(p,lid,18.,.3),-.4)}
    targets={}
    for sign in (-1,1):
        wire=battery.fixed_ends(p,lay,0.,sign<0)[0]
        end=f.box_y[sign>0]
        targets["lug"+str(sign)]=(f.cx,end+sign*(1.05 if sign<0 else p.lug_setback+2),f.rim+p.terminal_lift+.8)
        targets["wire"+str(sign)]=wire[-8]
        targets["contact"+str(sign)]=(f.cx,f.box_y[1]-(3.3 if sign>0 else 53.05),f.axis-.05)
    for i,(a,b,c,d) in enumerate(shell.weight_bays(p,lay)):
        targets["weight"+str(i)]=(a+.5,(c+d)/2,p.foot_h-p.weight_bay_d+.5)
    result={}
    for label,dest in targets.items():
        counts={k:0 for k in ("samples","open",*views)}
        for tilt in range(0,76,5):
            for az in range(0,360 if tilt else 1,15):
                m=rod.rotate((0.,tilt,az)).translate(dest)
                if m.bounding_box()[2]>f.zb-1:
                    continue
                counts["samples"]+=1
                if volume(m,solid)>audit.ZERO:
                    continue
                counts["open"]+=1
                for state,cover in views.items():
                    if volume(m,cover)<audit.ZERO:
                        counts[state]+=1
                        counts.setdefault(state+"_example",[tilt,az])
        result[label]=counts
    return result


def unfold(p,host,lid):
    f=door.frame(p)
    t=p.door_ribbon
    centre=np.array([f.cx-2.35,f.cy,f.axis-t-f.radius-.09])
    from .geom import box
    arm=box(0,9.50,-15.75,15.75,-.18,.025)
    deployed=door.ribbon(p,True)
    cell=door.cell(p,14.5,50.5,p.door_ribbon)
    # Rotation in free space about the crease. It assumes it is already held.
    obstacles=dict(frame=host,box=door.holder(p),cell=cell)
    sweep=[arm.rotate((0,t,0)).translate(centre) for t in range(0,91)]
    pickup=[]
    for r in (3.,5.,6.,7.):
        for q in (0.,30.,60.,90.):
            # Approach from the cell side of the flap at a point 1 mm from its edge.
            finger=Manifold.sphere(r,48).translate((8.5,0,r+.025)).rotate((0,q,0)).translate(centre)
            pickup.append(dict(r=r,angle=q,**{k:volume(finger,s) for k,s in obstacles.items()}))
    def length(diameter):
        r=diameter/2+t/2
        x=f.cx-r
        z=door.cell_axis(p,diameter)-t
        return x-15.45+abs(f.top-door.HOLDER.low-.85-z)+1.5*np.pi*r
    return dict(folded=np.hypot(9.50,.065)+.065+9.25,standing=9.50+.18+9.,
                swept={k:max(volume(m,s) for m in sweep) for k,s in obstacles.items()},pickup=pickup,
                location=centre.tolist(),closed=volume(lid,arm.translate(centre)),up=volume(lid,deployed),
                excess={d:length(14.5)-length(d) for d in (13.5,13.7,14.5)})


def coupon(p,lid,hosts):
    from pathlib import Path
    from check import load_manifold
    from .geom import box
    from .rocker_force import rigid
    f=door.frame(p)
    frame=load_manifold(Path(__file__).resolve().parents[1]/"stl/door_fit_test.stl")[1].translate((0,0,f.zb))
    # Restrict the comparison to the supports and their neighbouring walls.
    masks={"bearing":box(21.,24.38,f.cy-29.2,f.cy+29.2,f.zb,f.zb+3.4),
           "jaw":box(16.3,19.,f.cy-27.,f.cy+27.,f.zb,f.zb+4.6),
           "key":box(4.25,9.45,f.cy-18.6,f.cy+18.6,f.zb,f.zb+6.2),
           "stop":box(4.6,9.95,f.cy-18.8,f.cy+18.8,f.zb+8.,f.zb+13.65),
           "cam":box(4.6,7.5,f.cy-3.,f.cy+3.,f.zb,f.zb+8.8)}
    core=rigid(p,lid)
    result={}
    for side,m in hosts.items():
        delta=(frame-m)+(m-frame)
        result[side]={name:volume(delta,mask) for name,mask in masks.items()}
    result["stop_check"]={}
    for a in (28.5,29.,30.,31.):
        m=door.tilt(p,lid,a)
        result["stop_check"][a]=[volume(m,frame),*[volume(m^frame,b) for b in hosts.values()],
                                 *[volume(m,b) for b in hosts.values()]]
    result["sweep"]=max(volume(door.tilt(p,core,a,z),frame) for a,z in audit.travel(p))
    result["over"]=volume(door.tilt(p,core,29.),frame)
    return result


if __name__=="__main__":
    p=DEFAULT
    lid,hosts=meshes(p)
    print(json.dumps(coupon(p,lid,hosts)),flush=True)
    for side,host in hosts.items():
        print(json.dumps(dict(side=side,rods=rods(p,host,lid,side),strip=unfold(p,host,lid))),flush=True)
