"""Compare elastic opening, dimensional errors and the mass distribution from sliced roads."""

from dataclasses import replace
from pathlib import Path
import argparse
import json
import zipfile

import numpy as np

from . import analysis, assembly, door, door_checks as audit, door_fem, manifest, shell, toolpaths


# Measured outputs of the previous revision. Preserve failures as negative controls.
PREVIOUS = dict(commit="d759d77", fingerprint="f9e2ff3df8b6",
                cone_roads_at_0_70_mm=1, roof_gap_mm2=1.348,
                magnet_max_Nmm=21.53, required_Nmm=32.,
                loose_cell_mm3=10.649872, loose_antenna_mm=6.483698151458906,
                right_tip_N=3.983048807955)


def print_centre(folder, side, p):
    """Weight each road by length × stadium-section area. Coordinates are before reflection."""
    with zipfile.ZipFile(folder / (side + "_foot.3mf")) as archive:
        layers, _ = toolpaths._segments(archive,None)
    moments = np.zeros(3)
    total = 0.
    for z, paths in layers.items():
        a,b,w,_ = zip(*paths)
        start,end,width = np.array(a),np.array(b),np.array(w)
        section = p.layer*(width-(1-np.pi/4)*p.layer)
        weights = np.linalg.norm(start-end,axis=1)*section
        moments[:2] += weights @ ((start+end)/2)
        moments[2] += weights.sum()*(z-p.layer/2-p.foot_extra)
        total += weights.sum()
    if side=="right":
        moments[0] *= -1
    return moments/total


def tipping(p, side, folder, sliced):
    shell_mass = 58.5 if side=="left" else 71.
    mass = sliced["parts"][side+"_foot.stl"]["grams"]
    assert shell_mass <= mass
    geometric = analysis.centroid(assembly.half(p,side,knurl=False)["foot"])[0]
    roads = print_centre(folder,side,p)
    cell = analysis.centroid(door.cell(p,14.5,50.5,p.door_ribbon))[0]
    effects = {}
    for g in (0.,23.,31.):
        # Replace only the black base moment and mass in the standard model.
        delta = mass-shell_mass+g
        mom = mass*roads-shell_mass*geometric+g*cell
        for mode,load in (("uniform",(g,cell)),("roads",(delta,mom/delta))):
            obj = analysis.stability(p,side,"centres","box",extra=load)
            effects.setdefault(mode,{})[g] = min(obj.tip_force.values())
    return dict(side=side, mass_g=mass, centre_geometric=geometric.tolist(),
                centre_roads=roads.tolist(), tip_N_by_added_grams=effects)


def fit(p,side):
    """Two opposite heights, with matching abutments. Test each axis independently."""
    from itertools import product
    f = door.frame(p)
    samples = []
    for dh in (-p.aa_box_tol,p.aa_box_tol):
        q = replace(p,aa_measured_h=p.aa_height+dh)
        host = shell.foot(q,assembly.layout(q,side))
        wall = host + door.strap_world(q,lift=door.STRAP_LIFT)
        for dw,dl in product((-.5,.5),repeat=2):
            box = door.holder(q,dw,dh,dl)
            hits = [float(abs((box.translate(.5*s)^wall).volume())) for s in np.vstack((np.eye(3),-np.eye(3)))]
            shift_xy = [p.aa_play-d/2+audit.FAT+audit.WEAR for d in (dw,dl)]
            samples.append(dict(delta=[dw,dl,dh],at_rest=abs((box^wall).volume()),axis_hits=hits,
                                shift_xy=shift_xy,corner_support=f.top-q.aa_measured_h-.14))
    return samples


def tilt_limits(p,side):
    """Bound tip-up by two upper contacts and four lower seats.

    Use the planes through every triple of constraints. Linearized contact
    heights are tested with and without a lateral allowance for roll above
    the cradle. The strap itself is assumed rigid here.
    """
    from itertools import combinations,product
    from . import geom
    f=door.frame(p)
    zone=audit.antenna_zone(p,side)
    extra=p.aa_play+audit.FAT+audit.WEAR
    up=door.STRAP_LIFT+2*audit.Z_PRINT+audit.WEAR
    down=.14+audit.Z_PRINT+audit.WEAR
    corners=list(product((-6.7,6.7),(-27.5,27.5)))
    points=[(-6.2,-27.5),(7.3,18.),*corners]
    matrix=np.array([[1.,*v] for v in points])
    matrix[2:] *= -1
    bounds=np.array([up,up,down,down,down,down])
    cases=[]
    for ix in combinations(range(6),3):
        try:
            plane=np.linalg.solve(matrix[list(ix)],bounds[list(ix)])
        except np.linalg.LinAlgError:
            continue
        if np.max(matrix@plane-bounds)>1e-7:
            continue
        z,sx,sy=plane
        gaps=[]
        for height in (0.,f.top-p.foot_h):
            x=f.w/2+extra+height*abs(sx)
            y=f.length/2+extra+height*abs(sy)
            body=geom.box(-x,x,-y,y,-p.aa_height-.5,0.)
            body=body.transform([[1,0,0,f.cx],[0,1,0,f.cy],[sx,sy,1,f.top+z]])
            gaps.append(zone.min_gap(body,20))
        cases.append(dict(contacts=ix,plane=plane.tolist(),gap=gaps))
    return min(cases,key=lambda row:row["gap"][1])


def terminal_stack(p,side):
    """Test both insulated tabs with independent length and location tolerances."""
    from . import geom
    f=door.frame(p)
    base=shell.foot(p,assembly.layout(p,side))
    insulation=p.lug_wrap+p.lug_tolerance
    root=f.box_y[1]+p.lug_setback
    width,depth,thickness=p.aa_lug
    bottom=f.rim+p.terminal_lift
    plus=geom.box(f.cx-width/2,f.cx+width/2,root,root+depth,bottom,bottom+thickness)
    width,depth,height=p.minus_tab
    minus=geom.box(f.cx-width/2,f.cx+width/2,f.box_y[0]-depth,f.box_y[0],bottom,f.rim+height)
    out={}
    for label,y,down in (("constrained",p.aa_play+audit.FAT+audit.WEAR,.14+audit.Z_PRINT+audit.WEAR),
                         ("free",audit.POSITION+p.aa_box_tol/2,audit.POSITION+audit.Z_PRINT)):
        dx=audit.POSITION+insulation+audit.FAT
        dy=y+insulation+audit.FAT
        dz=insulation+p.aa_box_tol+audit.Z_PRINT
        spread=geom.box(-dx,dx,-dy,dy,-dz-down,dz+.60)
        out[label]=[float(abs((m.minkowski_sum(spread)^base).volume())) for m in (plus,minus)]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder",type=Path)
    ap.add_argument("sliced",type=Path)
    ap.add_argument("--stl",type=Path,default=Path(__file__).resolve().parents[1]/"stl")
    args=ap.parse_args()
    _,p,files=manifest.load_intact_set(args.stl,None,None)
    sliced=json.loads(args.sliced.read_text())
    assert manifest.fingerprint(args.stl,files) == sliced["fingerprint"]
    print(json.dumps(dict(previous=PREVIOUS)))
    for side in ("left","right"):
        print(json.dumps(dict(**tipping(p,side,args.folder,sliced), extremes=fit(p,side),
                              corner=tilt_limits(p,side), terminals=terminal_stack(p,side))))
    for h in (.60,.53):
        print(json.dumps(dict(pitch=h,coupled=door_fem.coupled(p,h),FEM=door_fem.press(p,model=door_fem.lid_model(p,h)),
                              spring=door_fem.effort(p,.32 if h==.60 else .22)),ensure_ascii=False))


if __name__=="__main__":
    main()
