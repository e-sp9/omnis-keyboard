"""Planar, quasi-static sliding limits. No empirical friction or interlayer rating is assumed."""
import json
import math
import numpy as np

from . import door, door_fem
from .params import DEFAULT


def sample(p,x,angle,mu,grip,change=0.,*,scan=False):
    """Solve force and moment balance at sliding contact; reject tensile reactions.

    X increases towards the opposite edge. Z increases into the keyboard.
    grip is the tangential component at the thumb divided by its normal force.
    Positive means pushing the cover towards the outer wall.
    """
    f=door.frame(p)
    a=math.radians(angle)
    s,c=math.sin(a),math.cos(a)
    u,h=door.displacement(p,angle)
    du=(door.displacement(p,angle+.0001)[0]-door.displacement(p,angle-.0001)[0])/math.radians(.0002)
    def point(x,z):
        return np.array([u+(x-f.xh)*c+(z-door.PRESS_TOP)*s,
                         h-door.STROKE-(x-f.xh)*s+(z-door.PRESS_TOP)*c])
    def wrench(arm,force):
        return np.array([*force,arm[1]*force[0]-arm[0]*force[1]])
    # Pivot tangent, direction of the instantaneous velocity of the slider at the pivot.
    along=np.array([c,-s])
    normal=np.array([s,c])
    slip=np.sign(du+door.STROKE-h)
    pivot=wrench((0,0),-normal-mu*slip*along)
    thumb=point(x,door.RECESS)
    finger=wrench(thumb,normal-grip*along)
    xs=door.PAD_X+p.door_pad[0]*(np.arange(24)+.5)/24
    zs=door.contact_height(p,angle,xs)
    depths=door.pad_preload(p)+change+zs-door.STRIP_TOP
    load=door_fem.foam(p,depths)/len(xs)
    horizontal=-mu*np.sign(du+zs-door.PRESS_TOP-h)*load
    pad=np.array([horizontal.sum(),-load.sum(),
                  np.sum((zs-door.PRESS_TOP-door.STROKE)*horizontal+(xs-f.xh)*load)])
    far=point(door.BEARING,door.LEDGE_Z)
    outer=point(f.x0-door.TOE,door.OUTER_Z)
    tip=point(6.1,1.4)
    slope=door.GUIDE_SLOPE
    if abs(outer[0]+f.xh-f.x0+door.TOE+door.TRAVEL)<1e-6:
        tag="wall"
        second=wrench(outer,(1.,-mu))
    elif abs(tip[1]+door.PRESS_TOP+door.STROKE-slope*(tip[0]+f.xh)-door.GUIDE_Z)<1.e-6:
        tag="cam"
        second=wrench(tip,np.array([slope-mu,-1.-mu*slope])/math.hypot(1.,slope))
    elif far[0]+f.xh>=f.x1+1.44:
        tag="ledge"
        second=wrench(far,(mu,1.))
    else:
        # Only the pivot is active. The tangential force is an unknown here.
        tag="slide"
        finger=wrench(thumb,normal)
        second=wrench(thumb,-along)
    if scan and tag!="slide":
        # A scan covers both directions of tangential load. No claim is made
        # that a finger will apply exactly the best force at each angle.
        ratios=np.arange(-.8,.801,.005)
        forces=normal[None,:]-ratios[:,None]*along[None,:]
        last=np.column_stack([forces,thumb[1]*forces[:,0]-thumb[0]*forces[:,1]])
        matrices=np.empty((len(last),3,3))
        matrices[:,:,0]=pivot
        matrices[:,:,1]=second
        matrices[:,:,2]=last
        rhs=np.broadcast_to(-pad[None,:,None],(len(last),3,1))
        solutions=np.linalg.solve(matrices,rhs)[:,:,0]
        valid=(solutions>=0).all(axis=1)
        if not valid.any():
            return None
        applied=solutions[:,2]*np.hypot(1.,ratios)
        i=int(np.argmin(np.where(valid,applied,np.inf)))
        good=ratios[valid&(applied<=5.5)]
        return dict(angle=angle,stage=tag,force_N=float(applied[i]),tangential_ratio=float(ratios[i]),
                    interval_5_5=[float(good.min()),float(good.max())] if len(good) else None)
    A=np.column_stack([pivot,second,finger])
    n,q,thumb_n=np.linalg.solve(A,-pad)
    ratio=q/thumb_n if tag=="slide" else grip
    return dict(angle=angle,stage=tag,pivot=n,other=q,thumb_N=thumb_n,
                tangential_ratio=ratio,force_N=thumb_n*math.hypot(1,ratio),
                compressive=bool(n>=0 and thumb_n>=0 and (tag=="slide" or q>=0)))


def survey(p):
    results=[]
    # The initial rocking before pivot contact is treated in door_fem.effort.
    for mu,change in ((0.,-.3),(.15,0.),(.35,.3),(.55,.3)):
        for x in (13.,14.,14.75,15.,15.5,16.,16.5):
            series=[]
            for a in np.r_[np.arange(3.18,3.65,.01),np.arange(3.65,32.,.25),32.]:
                vertical=sample(p,x,a,mu,math.tan(math.radians(a)),change)
                row=dict(angle=a,stage=vertical["stage"],vertical=vertical)
                if row["stage"]=="slide":
                    row["minimum"]=vertical if vertical["compressive"] else None
                else:
                    row["minimum"]=sample(p,x,a,mu,0,change,scan=True)
                series.append(row)
            stages={}
            for tag in ("ledge","slide","wall","cam"):
                part=[v for v in series if v["stage"]==tag]
                if not part:
                    continue
                good=[v["minimum"] for v in part if v["minimum"] is not None]
                stages[tag]=dict(deg=[part[0]["angle"],part[-1]["angle"]],count=len(part),unresolved=len(part)-len(good),
                    wrong_sign_vertical=sum(not v["vertical"]["compressive"] or
                           (tag=="slide" and abs(v["vertical"]["tangential_ratio"]-math.tan(math.radians(v["angle"])))>.0001)
                           for v in part),
                    over_5_5=sum(v["force_N"]>5.5 for v in good),
                    min_ratio=min((v["tangential_ratio"] for v in good),default=None),
                    peak=max(good,key=lambda v:v["force_N"],default=None),
                    max_ratio=max((v["tangential_ratio"] for v in good),default=None))
            results.append(dict(x=x,mu=mu,stages=stages))
    return results


if __name__=="__main__":
    print(json.dumps(survey(DEFAULT),default=lambda x:x.item()))
