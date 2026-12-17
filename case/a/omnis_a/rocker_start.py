"""Keep the unsuccessful short-end variants, including the one without radial retention."""
import json
import numpy as np

from . import door, door_checks as audit, geom
from .params import DEFAULT
from .rocker_motion import meshes, about, volume


def yaw(p,m,a):
    f=door.frame(p)
    return m.translate((-f.xh,-f.cy,0)).rotate((0,0,a)).translate((f.xh,f.cy,0))


def shoulders(p,lid,host):
    f=door.frame(p)
    block=audit._local(host,p)
    key,seat=door.jaws(p)
    blank=lid-(key-geom.prism(door.panel(p),f.zb,f.zb+1.4))
    bare=block-(seat ^ geom.box(15.,20.,-30.,30.,f.zb+1.6,0.))
    motion=geom.box(-1e-5,1e-5,-1e-5,1e-5,-18.,0.)
    # Remove only the two shoulders; keep the original detent, circular seats and keys.
    old=[]
    for x in (5.4,11.,18.):
        path=[about(p,blank,x,a) for a in np.arange(0.,28.01,.25)]
        old.append(dict(x=x,worst=max(volume(m,bare) for m in path),
                        exit=volume(path[-1].minkowski_sum(motion),bare)))
    # Insertion at 20..28 degrees with XY error at both faces and unequal Z.
    entry=[]
    for a in (18.,19.,20.,21.,22.,23.,24.,25.,26.,27.,28.):
        state=door.tilt(p,lid,a)
        slot=state.minkowski_sum(motion)
        hits=[volume(slot.translate((x,0.,0.)),block) for x in (-.35,-.15,0.,.15,.35)]
        entry.append([a,*hits])
    one=[]
    halves=[geom.box(2.,39.,*sorted((f.cy,f.cy+30*s)),f.zb-24.,15.) for s in (-1,1)]
    for a in np.arange(18.,25.01,.5):
        for q in (-.40,-.20,.20,.40):
            # A partially inserted lid 0.30 mm above both seats. Test whether
            # only one end is still captive if lifted straight up from there.
            m=yaw(p,door.tilt(p,lid,a,.3),q)
            if volume(m,block)>audit.ZERO:
                continue
            hit=m.minkowski_sum(motion)^block
            areas=[abs((hit^half).volume()) for half in halves]
            if min(areas)<audit.ZERO<max(areas):
                one.append(dict(a=a,yaw=q,exit=areas,desk=p.pad_lift+m.bounding_box()[2]-f.zb))
    # Force a second centre during the initial stroke. For each rotation also
    # allow the bearing to move away and along the tangent, without any preload.
    test=[]
    for x in (11.,18.,20.,21.,22.,22.5):
        for sign in (-1.,0.,1.):
            def pose(a):
                return about(p,lid,x,a).translate((sign*min(.4,a*.04),0,0))
            first=None
            for a in np.arange(.25,28.01,.25):
                if volume(pose(a),block)>audit.ZERO:
                    first=a
                    break
            last=pose(28. if first is None else first-.25)
            test.append(dict(x=x,dx_per_deg=.04*sign,first=first,
                             last_desk=p.pad_lift+last.bounding_box()[2]-f.zb))
    # Sweep a key nearer the virtual axis. The housing and lid remain at the
    # original height. Record intrusion into the protected terminal floor.
    bounds=geom.box(19.31,30.15,f.cy+27.49,f.cy+35.,f.zb+2.74,f.rim-p.aa_terminal_well)
    bounds+=geom.box(20.81,28.65,f.cy-35.,f.cy-27.07,f.zb+2.74,f.rim-p.aa_terminal_well)
    choices=[]
    for spec in ((16.95,5.72,26.73,.02),(17.20,5.85,26.93,.02),
                 (18.,5.08,27.65,.02),(18.35,4.86,28.0,.02),(19.,4.08,28.3,.02)):
        lug,lip=door.jaws(p,*spec)
        poses=[door.tilt(p,lug,t) for t in range(29)]
        key_gap=lug.translate((0,0,-.10))
        choices.append(dict(spec=spec,seat_push=volume(key_gap,lip),frame=max(volume(m,bare) for m in poses),
                            floor=max(volume(m,bounds) for m in poses),
                            pull=volume(poses[-1].minkowski_sum(motion),bare+lip),
                            cell_gap=min(m.min_gap(door.cell(p,14.5,50.5,.05),5) for m in poses)))
    return dict(removed=old,alternatives=choices,entry=entry,one=one,offset=test)



def worn_guide(p, lid, host, axes=(5.4, 11., 18., 20., 21., 22.)):
    """Recede only the diagonal seat. Leave the rest of the host and the leaf intact."""
    f = door.frame(p)
    block = audit._local(host, p)
    _, seat = door.jaws(p)
    guide = seat ^ geom.box(15., 20., -30., 30., f.zb + 1.6, 0.)
    vertical = geom.box(-1.e-5, 1.e-5, -1.e-5, 1.e-5, -18., 0.)
    # The curved floor rises toward +X. Shift it toward +X and down in Z,
    # removing only material above the solid skin of the frame.
    cases = {}
    for dx, dz in ((0., .05), (.15, .15), (.30, .25)):
        rest = block - (guide - seat.translate((dx, 0., -dz)))
        cases[dx, dz] = rest
    rows = []
    for x in axes:
        path = [about(p, lid, x, a) for a in np.arange(0., 28.01, .25)]
        pull = path[-1].minkowski_sum(vertical)
        for (dx, dz), rest in cases.items():
            hits = [volume(pose, rest) for pose in path]
            first = next((i for i, v in enumerate(hits) if v > audit.ZERO), None)
            last = path[-1 if first is None else first-1]
            rows.append(dict(x=x, dx=dx, dz=dz, peak_mm3=max(hits),
                             first_deg=None if first is None else first / 4,
                             desk_mm=p.pad_lift + last.bounding_box()[2] - f.zb,
                             pull_mm3=volume(pull, rest)))
    return rows


def arc_tolerance(p,host,lid):
    f=door.frame(p)
    jaw,seat=door.jaws(p)
    zone=geom.box(16.,19.,f.cy-27.,f.cy+27.,f.zb+1.61,f.zb+5.)
    case=host^zone^seat
    hook=lid^zone^jaw
    tight=audit._fat(hook,.15)
    wall=audit._fat(case,.15)
    # One worn contact is shifted by .05 along Z. Pure translations are independent controls.
    return [[a,*[volume(door.tilt(p,tight,a).translate((0,0,d)),wall) for d in (-.25,0.,.2)],
             volume(door.tilt(p,hook,a,.05),case)] for a in range(0,29)]


def centres(p,lid):
    """First-order location study; changing X here does not rebuild either seat."""
    result=[]
    f=door.frame(p)
    cell=door.cell(p,14.5,50.5,p.door_ribbon)
    band=door.ribbon(p)
    for x in (22.,22.5,23.,24.,24.73,25.,26.,27.):
        rows=[]
        for angle in range(15,33):
            pose=about(p,lid,x,angle)
            rows.append(dict(a=angle,edge=f.zb-pose.bounding_box()[2],cell=pose.min_gap(cell,6.),
                             ribbon=pose.min_gap(band,6.),press_depth=pose.bounding_box()[5]-f.zb))
        result.append(dict(x=x,torque5=5*(f.x1-x),thumb=[5*(f.x1-x)/(x-u) for u in range(11,17)],
                           rows=rows))
    return result


if __name__=="__main__":
    lid,hosts=meshes(DEFAULT)
    print(json.dumps(dict(locations=centres(DEFAULT,lid))),flush=True)
    for side,host in hosts.items():
        print(json.dumps(dict(side=side,**shoulders(DEFAULT,lid,host),
                              worn=worn_guide(DEFAULT,lid,host), fit=arc_tolerance(DEFAULT,host,lid))),flush=True)
