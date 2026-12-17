"""Rejected starting ramps in the short ends, plus constant-direction thumb controls."""
import json
import math
import numpy as np

from . import assembly, door, door_checks as audit, geom, rocker_force, shell
from .params import DEFAULT


def ramp(p,host,lid,x,z,k):
    f=door.frame(p)
    guides=[]
    trimmed=lid
    for y,side in ((f.y0,1),(f.y1,-1)):
        guides.append(door._along_y([(x-1.8,f.zb+z+k*1.8),(x,f.zb+z),(x,f.sill),(x-1.8,f.sill)],
                                    *sorted((y+side*.51,y-side*.6))))
        trimmed-=door._along_y([(x-.25,f.zb+2.2),(x+.55,f.zb+1.4),(x+3.5,f.zb+1.4),
                                (x+3.5,f.zb+3.),(x-.25,f.zb+3.)],*sorted((y+side*1.6,y-side*.2)))
    return host+geom.union_all(guides),trimmed


def trial(p,host,lid,x,z,k):
    f=door.frame(p)
    wall,cover=ramp(p,host,lid,x,z,k)
    paths=[]
    for gr in (0.,.15):
        w=audit._fat(wall,gr) if gr else wall
        l=audit._fat(cover,gr) if gr else cover
        rows=[]
        for a in np.r_[np.arange(0,5.001,.05),np.arange(5.25,32.01,.25)]:
            s,c=np.sin(np.radians(a)),np.cos(np.radians(a))
            travel,_=door.displacement(p,a,growth=gr)
            first=(door.BEARING-f.xh+gr)*s+(door.LEDGE_Z-door.PRESS_TOP)*(1-c)
            tip=x-.25+gr
            X=f.xh+(tip-f.xh)*c
            Z=door.PRESS_TOP+first+(f.xh-tip)*s
            pushed=(z+k*(x-X-gr)-Z)/k
            u=min(travel,pushed) if a<3.65 else travel
            u=max(u,f.x0-door.TOE-door.TRAVEL+gr-(f.xh+(f.x0-door.TOE-gr-f.xh)*c-.6*s))
            dz=min(first,door.STROKE-(u+gr)*s/c)
            pose=door.tilt(p,l,a).translate((u,0,dz))
            hit=pose^w
            rows.append([float(a),float(u),float(dz),abs(hit.volume()),float(pushed)])
        stops=[v for v in rows if v[3]>audit.ZERO]
        paths.append(dict(growth=gr,at_3_2=rows[64],at_4=rows[80],interferences=len(stops),
                          first=stops[0] if stops else None,worst=max(rows,key=lambda v:v[3]),
                          closed_pull=abs((l.translate((0,0,-.05))^w).volume())))
    # At the toe and ramp, both surfaces resist sliding to the outside. Positive
    # values are necessary to drive the slide using only a normal squeeze.
    return dict(end_x=x,floor_Z=z,slope=k,paths=paths,drive=[
        dict(mu=mu,outward_per_N=(k-mu)/math.hypot(1,k),after_two_faces=k*(1-mu*mu)-2*mu)
        for mu in (0.,.15,.35,.55)])


def fixed(p,x):
    out=[]
    angles=np.r_[np.arange(3.18,3.65,.01),np.arange(3.65,32.,.25),32.]
    for mu,change in ((0.,-.3),(.15,0.),(.35,.3),(.55,.3)):
        for push in ("normal",-20,-10,0,10,20):
            failed=[]
            peaks=[]
            for angle in angles:
                grip=0. if push=="normal" else math.tan(math.radians(angle+push))
                row=rocker_force.sample(p,x,angle,mu,grip,change)
                # A single-support slide determines the reaction ratio. A fixed
                # direction cannot balance a mismatch without another constraint.
                bad=(not row["compressive"] or
                     (row["stage"]=="slide" and abs(row["tangential_ratio"]-grip)>1e-4))
                if bad:
                    failed.append([angle,row["stage"]])
                else:
                    peaks.append(row["force_N"])
            out.append(dict(mu=mu,direction=push,fail_count=len(failed),samples=len(angles),
                            first=failed[0] if failed else None,peak_supported_N=max(peaks,default=None)))
    return out


if __name__=="__main__":
    p=DEFAULT
    host=audit._local(shell.foot(p,assembly.layout(p,"left")),p)
    for spec in ((21.05,2.46,.55),(21.05,2.30,.50),(20.2,2.46,.55),(20.2,2.46,.35),(21.05,2.70,.55)):
        print(json.dumps(trial(p,host,door.door(p),*spec)),flush=True)
    print(json.dumps(dict(fixed=fixed(p,15.))))
