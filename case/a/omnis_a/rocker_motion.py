"""Cross-check the paths against the exported triangles independently of the flexure model."""
from itertools import product
import json
from pathlib import Path
import sys

import numpy as np
from manifold3d import Manifold

from . import assembly, door, door_checks as audit, door_fem, fixtures, geom, manifest, shell


def volume(a,b):
    return abs((a^b).volume())


def maximum(entries):
    return max(entries, key=lambda r:r[0])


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


def mobility(p,host,lid):
    """At both ends of each angular increment recompute rigid contact, including the transfer."""
    f=door.frame(p)
    rows=[]
    pivots=host ^ door.pivots(p)
    makes=[]
    # A closed pocket can carry a pulling load only if the bottom faces overlap.
    for x,z in ((7.55,1.6),(35.55,2.6)):
        for y in f.dogs:
            window=geom.rect(x,y,1.15,5.6)
            seat=host.slice(f.zb+z-.001)^window
            tooth=lid.slice(f.zb+z+.001)^window
            makes.append(dict(x=x,y=y,overlap_mm2=(seat^tooth).area()))
    for a in (0.,1.,2.85,3.,3.2,3.3,3.4,4.,4.55,6.,10.,14.,17.,19.,22.,24.,26.,30.,32.,33.5,35.):
        m=door.moving(p,lid,a)
        u,h=door.displacement(p,a)
        below=m.translate((0,0,-.05))
        above=m.translate((0,0,.05))
        offsets=[dx for dx in np.arange(-.6,.601,.05) if volume(m.translate((dx,0,0)),host)<1e-7]
        rows.append(dict(angle=a,x=u,z=h,hit=volume(m,host),into_pivot=volume(above,pivots),
                         into_host=volume(above,host),out_of_host=volume(below,host),
                         dx_bounds=[min(offsets),max(offsets)] if offsets else []))
    angles=sorted(set(np.round(np.arange(0.,32.01,.1),3))|set(np.round(np.arange(2.9,4.01,.01),3)))
    sweep={}
    for key,solid,wall,path in (("nominal",lid,host,door.moving),
                                ("xy_plus",audit._fat(lid,.15),audit._fat(host,.15),audit.fitted)):
        sweep[key]=maximum((volume(path(p,solid,a,0),wall),a) for a in angles)
        for a in (14.,32.):
            if key=="xy_plus":
                start=path(p,solid,a,0)
                sweep[f"{key}_lift_{a:g}"]=maximum((volume(start.translate((0,0,-d)),wall),d)
                                                     for d in np.arange(0,15.01,.1))
                continue
            # Minkowski sum covers every intermediate vertical translation.
            vertical=path(p,solid,a,0).minkowski_sum(geom.box(-.000001,.000001,-.000001,.000001,-15.,0.))
            sweep[f"{key}_lift_{a:g}"]=volume(vertical,wall)
        sweep[key+"_vertical_push"]=maximum((volume(door.tilt(p,solid,a).translate((0,0,door.displacement(p,a)[1])),wall),a)
                                           for a in (1.,3.,4.,6.,8.,10.,12.,15.))
    # Reproduce pulling without the press. The lifted ends rotate about the opposite contact.
    motion={}
    for sign in (-1,1):
        for axis in (0,1,2):
            move=np.eye(3)[axis]*sign
            motion[f"translation_{axis}_{sign}"]=next((t for t in np.arange(.01,1.51,.01)
                                                        if volume(host,lid.translate(move*t))>1e-6),None)
            pole=np.array([7.4 if sign>0 else 35.7,f.cy+16.8*sign,f.zb+2.6])
            motion[f"rotation_{axis}_{sign}"]=next((a for a in np.arange(.05,5.01,.05)
                    if volume(host,lid.translate(-pole).rotate(move*a).translate(pole))>1e-6),None)
    # Correct horizontal shifts for rolling on a fixed support. A pure lateral
    # translation at constant height underestimates the usable interval.
    guided=[]
    for a in (3.5,4.,5.,6.,10.,14.,19.,24.,28.,32.):
        u,h=door.displacement(p,a)
        pose=door.moving(p,lid,a)
        offsets=[dx for dx in np.arange(-1.,1.01,.1)
                 if volume(pose.translate((dx,0,-dx*np.tan(np.radians(a)))),host)<1e-6]
        guided.append([a,min(offsets),max(offsets)])
    return dict(lateral=side_load(p,host,lid),seats=makes,registrations=rows,sweep=sweep,probes=motion,along_pivot=guided)


def hand(p,host,lid):
    f=door.frame(p)
    motion=[]
    a=p.door_tilt
    raised=door.moving(p,lid,a)
    # A thumb remaining normal to the face follows one material point. A straight
    # thumb centred on a fixed world X is the other limit in door_checks.stack.
    for x in np.arange(10.,18.26,.25):
        sphere=Manifold.sphere(6,48).translate((x,f.cy,f.zb+door.RECESS-6))
        gaps=[(door.moving(p,sphere,t).min_gap(host,8.),t) for t in np.arange(0,32.01,1)]
        fixed=[]
        for t in np.arange(0,32.01,1):
            u,h=door.displacement(p,t)
            a=np.radians(t)
            height=h+(f.xh+u-x)*np.tan(a)+(p.door_pivot_z-door.RECESS+6)*(1-1/np.cos(a))
            fixed.append((sphere.translate((0,0,height)).min_gap(host,8),t))
        motion.append(dict(x=x,from_edge=x-6.1,min_gap=min(gaps),fixed_gap=min(fixed)))
    grips=[]
    for r in (3.,4.,5.,6.):
        # Move an index fingertip horizontally in from the inner side; stop at first contact.
        sphere=Manifold.sphere(r,48).translate((0,f.cy,f.zb-r-.1))
        press=door.moving(p,Manifold.sphere(6,48).translate((14.5,f.cy,f.zb+door.RECESS-6)),a)
        for x in np.arange(45.,20.,-.1):
            tip=sphere.translate((x,0,0))
            if volume(tip,raised)>1e-6 or volume(tip,host)>1e-6:
                grips.append(dict(radius=r,x=x,host=volume(tip,host),thumb=tip.min_gap(press,30),
                                  depth=raised.bounding_box()[3]-x+r))
                break
    return dict(pad=motion,hook=grips,edge_from_body=f.zb-raised.bounding_box()[2])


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
    clamp=door.ribbon(p)^geom.box(15.8,16.18,f.cy-16,f.cy+16,f.top-9.0,f.top+.01)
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


def support_audit(p):
    """Check the cut specimen at the same station as each full foot."""
    from check import load_manifold
    stl=Path(__file__).resolve().parents[1]/"stl"
    f=door.frame(p)
    result={}
    for side in ("left","right","coupon"):
        obj=load_manifold(stl/("door_fit_test.stl" if side=="coupon" else side+"_foot.stl"))[1]
        foot=obj.translate((0,0,f.zb)) if side=="coupon" else shell.foot_from_print(p,obj,side)
        widths=[]
        for y in f.dogs:
            for z in (f.zb+.5,f.zb+1.5,0.,2.,4.,5.2):
                hits=[q.position[0] for q in foot.ray_cast((-2,y,z),(14,y,z))]
                widths.append(dict(y=y,z=z,faces=hits,wall=hits[1]-hits[0] if len(hits)>=2 else None))
        zones={}
        for key,shape in (("pivot",door.pivots(p)),("return",door.pad_seat(p))):
            zones[key]=dict(volume=shape.volume(),missing=abs((shape-foot).volume()))
        # Short nails. Sample insertion along the free tab. Retain failed depths as well.
        grip={}
        tab=door.ribbon(p,True)
        for depth in (.25,.50,.75,1.,1.25,1.50):
            row={}
            for r in (4.,5.,6.):
                hits=[]
                for sign in (-1,1):
                    finger=Manifold.sphere(r,48).translate((f.cx-2.26+sign*(r+.13),f.cy,tab.bounding_box()[2]+depth))
                    hits.append([volume(finger,o) for o in (foot,door.holder(p),door.cell(p,14.5,50.5,p.door_ribbon),tab)])
                row[r]=hits
            grip[depth]=row
        result[side]=dict(walls=widths,zones=zones,grip=grip)
    return result


def replay(p,host,lid,grams):
    """Reorient the actual STL, then interpolate only the elastic residual at its vertices.

    This is a diagnostic for overclosure from the mean-plane contact model,
    not a second equilibrium solve. Retain self-intersections and negative margins.
    """
    from scipy.spatial import cKDTree
    from scipy.spatial.transform import Rotation
    f=door.frame(p)
    origin=np.array([f.xh,f.cy,f.zh])
    cell=door.cell(p,14.5,50.5,p.door_ribbon)+door.sling(p)
    band=door.ribbon(p)
    model=door_fem.lid_model(p,.6)
    tree=cKDTree(model.xyz)
    def overlay(name,nodes,q,elastic):
        mat=Rotation.from_rotvec(q[3:]).as_matrix()
        offset=origin+q[:3]-mat@origin
        rigid=lid.transform(np.column_stack((mat,offset)))
        def warp(points):
            d,i=tree.query(points,k=4)
            weights=np.maximum(d,.001)**-2
            shift=np.einsum("ijk,ij->ik",elastic[i],weights)/weights.sum(axis=1)[:,None]
            return points@mat.T+offset+shift
        bent=lid.warp_batch(warp)
        probes=audit.rod_sweep(p,host,bent)
        return dict(rigid_mm3=volume(rigid,host),deformed_mm3=volume(bent,host),
                    probes={k:v["closed"] for k,v in probes.items()},
                    angle_deg=np.degrees(np.linalg.norm(q[3:])),
                    cell_mm=bent.min_gap(cell,6.),band_mm=bent.min_gap(band,6.),
                    elastic_max_mm=np.linalg.norm(elastic,axis=1).max())
    results=door_fem.press(p,model=model,lid_grams=grams,replay=overlay)
    return {k:v["replay"] for k,v in results.items() if "replay" in v}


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
    free=geom.box(f.cx-2.4,f.cx+3.9,f.cy-15,f.cy+15,
                  door.ribbon(p,True).bounding_box()[2],f.axis-f.radius)
    path=(moving+free).minkowski_sum(geom.box(-.00001,.00001,-.00001,.00001,-25.,0.))
    strokes={}
    for offset in (0.,.25,.6):
        part=path.translate((0,-offset,0))
        strokes[offset]=[volume(wall,part),volume(tight,part),volume(door.holder(p),part)]
    oblique=max(volume(door.exchange(p,moving+free,*pose),tight) for pose in door.extraction())
    # Deliberately stronger control than a round cell. Rectangular column
    # over the whole opening, including the ends outside the rounded cell.
    column=geom.box(f.cx-7.3,f.cx+7.3,f.box_y[0]+2,f.box_y[1]-2,f.zb-10,f.rim)
    return dict(vertical=strokes,negative_first=oblique,
                column=[volume(column,wall),volume(column,tight)])


def extra_loads(p,grams):
    model=door_fem.lid_model(p,.60)
    for label,kwargs in (("both",dict(compare_ends=True)),("light",dict(load=.05)),("unit",dict(load=1.)),("bare",dict(no_pad=True)),
                         ("front_high",dict(skew=.25)),("back_high",dict(skew=-.25)),
                         ("lost_inner",dict(missed="inner1")),("lost_outer",dict(missed="outer1"))):
        yield label,door_fem.press(p,model=model,lid_grams=grams,**kwargs)


def main():
    from check import load_manifold
    stl=Path(__file__).resolve().parents[1]/"stl"
    _,p,files=manifest.load_intact_set(stl,None,None)
    def load(name):
        return load_manifold(stl/files[name])[1]
    lid=door.from_print(p,load("battery_door"))
    coupon=load("door_fit_test").translate((0,0,-p.foot_extra))
    left=shell.foot_from_print(p,load("left_foot"),"left")
    print(json.dumps(dict(hand=hand(p,left,lid),ribbon=ribbon(p,left,lid),supports=support_audit(p))),flush=True)
    for side in ("left","right","coupon"):
        foot=coupon if side=="coupon" else shell.foot_from_print(p,load(side+"_foot"),side)
        local=audit._local(foot,p)
        extra={} if side=="coupon" else dict(socket=sockets(p,foot,side))
        print(json.dumps(dict(side=side,**extra,**mobility(p,local,lid))),flush=True)
    if len(sys.argv)==1:
        return
    sliced=json.loads(Path(sys.argv[1]).read_text())
    assert sliced["fingerprint"]==manifest.fingerprint(stl,files)
    grams=sliced["parts"]["battery_door.stl"]["grams"]
    for side in ("left","right"):
        host=shell.foot_from_print(p,load(side+"_foot"),side)
        print(json.dumps(dict(side=side,envelope=extraction_envelope(p,host),
                              overlays=replay(p,audit._local(host,p),lid,grams))),flush=True)
    for label,row in extra_loads(p,grams):
        print(json.dumps(dict(scenario=label,contact=row)),flush=True)


if __name__=="__main__":
    main()
