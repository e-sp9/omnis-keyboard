"""Compare elastic opening, dimensional errors and the mass distribution from sliced roads."""

from dataclasses import replace
from pathlib import Path
import argparse
import json
import zipfile

import numpy as np

from . import geom, analysis, assembly, door, door_checks as audit, door_fem, manifest, shell, toolpaths


# Measured outputs of the previous revision. Preserve failures as negative controls.
PREVIOUS = dict(commit="d759d77", fingerprint="f9e2ff3df8b6",
                cone_roads_at_0_70_mm=1, roof_gap_mm2=1.348,
                magnet_max_Nmm=21.53, required_Nmm=32.,
                loose_cell_mm3=10.649872, loose_antenna_mm=6.483698151458906,
                right_tip_N=3.983048807955)


SHORT_LEAF = dict(commit="a707dc4", fingerprint="7c55d91a8a1d", leaf_length=4.6,
                  stroke=.0718, high_MPa=142., loose_Nmm=0., tilt_mm=6.449,
                  unsupported_bridge_ends=[1,1,2], airborne_wall_mm=7.938)
# Centre-loaded foam, 0.4 mm compression. Lid remains hooked but reaches the desk.
OLD_PAD = dict(width=2.8, height=10.89, preload=.4, k=.32, pitch=.53,
               lid_grams=3.59, nominal_desk_mm=-1.1441513667115752)
OPEN_END = dict(fingerprint="3c4157c050bd", rod_minus=57, rod_plus=3, right_sparse_20_unanchored=1)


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
    shell_mass = 78. if side=="left" else 82.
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
        for dw,dl in product((-.5,.5),(-1.,1.)):
            q=replace(p,aa_measured_h=p.aa_height+dh,aa_measured_l=f.length+dl)
            host=shell.foot(q,assembly.layout(q,side))
            wall=host + door.strap_world(q,lift=door.STRAP_LIFT)
            box=door.holder(q,dw,dh,dl)
            hits = [float(abs((box.translate(.5*s)^wall).volume())) for s in np.vstack((np.eye(3),-np.eye(3)))]
            shift_xy = [v-d/2+audit.FAT+audit.WEAR for v,d in zip((p.aa_play,p.aa_end_play),(dw,dl))]
            shift_xy[1]=min(shift_xy[1],p.aa_end_play+audit.FAT+audit.WEAR)
            drop=min(.14,f.top-q.aa_measured_h-f.sill-.02)
            seat=f.top-q.aa_measured_h-drop
            contacts=[]
            for sx,sy in product((-1,1),repeat=2):
                pos=(sx*(p.aa_play-dw/2),sy*min(p.aa_end_play,p.aa_end_play-dl/2),-drop)
                resting=box.translate(pos)
                footprints=resting.slice(seat+.005)^host.slice(seat-.005)
                corners=[]
                for ix,iy in product((-1,1),repeat=2):
                    corners.append((footprints^geom.rect(f.cx+ix*7,f.cy+iy*28,5.,3.8)).area())
                ceiling=door.strap_world(q,lift=door.STRAP_LIFT)
                faces=box.translate((*pos[:2],door.STRAP_LIFT)).slice(f.top+door.STRAP_LIFT-.005)^ceiling.slice(f.top+door.STRAP_LIFT+.005)
                arm=door._strap_frame(q).arm
                contacts.append(dict(offset=pos,area=corners,hit=abs((resting^host).volume()),
                                     strap_contacts=[(faces^geom.rect(f.cx-6.4,f.cy-20.,4.,12.)).area(),
                                                     (faces^geom.rect(f.cx+5.,sum(arm)/2,7.,2.6)).area()],
                                     upper=(box.translate((pos[0],pos[1],.31))^door.strap_world(q,lift=.3)).volume()))
            ends = [abs((box.translate((0,s*dl/2,0))^wall).volume()) for s in (-1.,1.)]
            samples.append(dict(delta=[dw,dl,dh],at_rest=abs((box^wall).volume()),axis_hits=hits,
                                shift_xy=shift_xy,contacts=contacts,one_end_datum=ends,corner_support=seat))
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
            y=f.length/2+p.aa_end_play+audit.FAT+audit.WEAR+height*abs(sy)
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
    for label,y,down in (("constrained",p.aa_end_play+audit.FAT+audit.WEAR,.14+audit.Z_PRINT+audit.WEAR),
                         ("free",audit.POSITION+p.aa_length_tol/2,audit.POSITION+audit.Z_PRINT)):
        dx=(p.aa_play+audit.FAT+audit.WEAR+.25 if label=="constrained" else audit.POSITION)+insulation+audit.FAT
        dy=y+insulation+audit.FAT
        dz=insulation+p.aa_box_tol+audit.Z_PRINT
        spread=geom.box(-dx,dx,-dy,dy,-dz-down,dz+.60)
        out[label]=[float(abs((m.minkowski_sum(spread)^base).volume())) for m in (plus,minus)]
    return out


def internal(p):
    """Unmeasured PP deflection and spring length are separate from the printed opening."""
    from itertools import product
    f=door.frame(p)
    cell=door.cell(p,14.5,50.5,p.door_ribbon)+door.sling(p)
    poses=[door.exchange(p,cell,*row) for row in door.extraction()]
    out=[]
    for dl,dw,end in product((-1.,1.),(-.5,.5),(1.8,2.2)):
        pp=door.holder(p,dw,.5,dl,.5,end=end)
        # Put the positive terminal 0.80 mm inside the positive end wall as in cell().
        offset=dl/2+door.HOLDER.end-end
        shifted=pp.translate((0,-offset,0))
        hits=[abs((m^shifted).volume()) for m in poses]
        out.append(dict(length=f.length+dl,width=f.w+dw,end=end,offset=offset,
                        spring_after_push=f.length+dl-2*end-.8-50.5-.6,
                        fit_mm=f.w+dw-2*door.HOLDER.wall-14.5-2*p.door_ribbon,
                        rest=hits[0],sweep=max(hits),worst_index=int(np.argmax(hits))))
    return out


def route_clearance(p,side):
    """Minimum nominal clearance to both entire insulated leads, including the bends."""
    from . import battery
    lay=assembly.layout(p,side)
    lid=door.door(p)
    band=door.cell(p,14.5,50.5,p.door_ribbon)+door.sling(p)
    parts=dict(lid=[door.moving(p,lid,*row) for row in audit.travel(p)],
               band=[door.exchange(p,band,*row) for row in door.extraction()])
    return {name:{k:min(wire.min_gap(obj,10) for obj in seq) for k,seq in parts.items()}
            for name,wire in [(s,battery.lead(p,lay,0.,n)[0]) for s,n in (("plus",False),("minus",True))]}


def wing_space(p,side):
    """The photograph suggests inward curving ends. Check flat and tapered ends separately."""
    from . import geom
    f = door.frame(p)
    lay = assembly.layout(p,side)
    base = shell.foot(p,lay)
    # The high ears run for about 18 mm. Include 1 mm at each end, 1.36 mm of axial
    # play of the shortest holder and a further 0.15 mm of print error.
    half = 9.+1.+p.aa_end_play+p.aa_length_tol/2+audit.FAT+audit.WEAR+audit.FAT
    z0,z1 = f.top-13.5-.29-audit.Z_PRINT,f.top-7.6+.55+audit.Z_PRINT
    strip=geom.box(-60,60,f.cy-half,f.cy+half,z0,z1)
    core=base^strip
    limits=[]
    for sign in (-1,1):
        part=core^geom.box(*sorted((f.cx,f.cx+sign*20)),f.cy-12,f.cy+12,z0,z1)
        near=part.bounding_box()[3 if sign<0 else 0]
        distance=abs(near-f.cx)
        usable=distance-audit.FAT-p.aa_play-audit.FAT-audit.WEAR
        free=distance-audit.FAT-audit.POSITION-p.aa_box_tol/2
        # 10.4 mm and 1 mm are estimates, not dimensions called out in the drawing.
        limits.append(dict(sign=sign,nearest=near,nominal=distance-f.w/2,
                           flat=usable-f.w/2,flat_free=free-f.w/2,
                           tapered=usable-5.2-1.,tapered_free=free-5.2-1.,
                           max_outer_for_2_35=usable-2.35))
    nominal=geom.box(f.cx-10.85,f.cx+10.85,f.cy-half,f.cy+half,z0,z1)
    sockets=assembly.half(p,side,knurl=False)["sockets"]
    # Moving the entire bay to recover the distance lost on the weight side.
    def interference(shift):
        x=f.cx-shift
        envelope=geom.box(x-9.12,x+9.12,f.cy-29.36,f.cy+29.36,-.39,14.95)
        return abs((sockets^envelope).volume())
    return dict(limits=limits,length=2*half,z=[z0,z1],flat_hit=abs((nominal^base).volume()),
                socket_control_mm3={dx:interference(dx) for dx in (0.,1.65,2.36)})


def alternate(p,side):
    """Vertical two-band extraction and the reverse oblique path. Separate rib B from the end wall."""
    from . import geom
    f=door.frame(p)
    base=shell.foot(p,assembly.layout(p,side))
    wall=audit._local(base,p)
    width=f.w+p.aa_box_tol
    dx=audit.POSITION+(width-2*door.HOLDER.wall-14.5)/2
    dy=audit.POSITION+p.aa_length_tol/2+.20
    tight=wall.minkowski_sum(geom.box(-dx-audit.FAT,dx+audit.FAT,-dy-audit.FAT,dy+audit.FAT,-.60,.60))
    band=door.cell(p,14.5,50.5,p.door_ribbon)+door.sling(p)
    y=f.box_y[1]-2.
    z=f.top-1.3
    rib=geom.box(f.cx+2.5,f.cx+4.,y-2.,y,z-6.,z)
    vertical=band.minkowski_sum(geom.box(-.00001,.00001,-.00001,.00001,-25.,0.))
    # A shifted AA needs no new geometry in the case. The available spring travel is unknown.
    cases={}
    for offset in (0.,.25,.60):
        target=vertical.translate((0,-offset,0))
        cases[offset]=dict(frame=abs((wall^target).volume()),loose=abs((tight^target).volume()),
                           pp=abs((door.holder(p)^target).volume()),B=abs((rib^target).volume()))
    reverse=[door.exchange(p,band,*pose) for pose in reversed(list(door.extraction()))]
    # ±0.20 end wall thickness also changes the contact's neutral position.
    oblique={name:max(abs((part^target).volume()) for part in reverse) for name,target in (("frame",tight),("B",rib))}
    diameter=13.7
    small=door.cell(p,diameter,49.5,p.door_ribbon)
    play=width-2*door.HOLDER.wall-diameter
    small_envelope=small.minkowski_sum(geom.box(-play/2,play/2,-1.3,.1,-25.,.01))
    # Installed lug trial, not the overall 8.8 mm length projected out of the box.
    lugs=[]
    for sign in (-1,1):
        end=f.cy+sign*f.length/2
        button=geom.box(f.cx-2.5,f.cx+2.5,*sorted((end,end+sign*.35)),f.top-11.,f.top-6.)
        tail=geom.box(f.cx-1.,f.cx+1.,*sorted((end+sign*.9,end+sign*1.2)),f.top-3.4,f.top-1.4)
        model=door.Manifold.batch_hull([button,tail])
        wrap=p.lug_wrap+p.lug_tolerance
        padded=model.minkowski_sum(geom.box(-wrap,wrap,-wrap,wrap,-wrap,wrap))
        lugs.append(dict(sign=sign,nominal=abs((padded^base).volume()),
                         ribbon_gap=min(padded.min_gap(obj,10) for obj in reverse)))
    # Negative travel available before spring solid length, not an estimate of its force.
    clearance=[]
    for end in (1.8,2.,2.2):
        for length in (56.,57.,58.):
            clearance.append(dict(length=length,end=end,room_at_025=length-2*end-.8-50.5-.25))
    return dict(vertical=cases,negative_first=oblique,spring_allowance=clearance,B_at_rest=abs((rib^band).volume()),
                both_B_at_rest=abs(((rib+rib.translate((-6.5,0,0)))^band).volume()),
                min_diameter_play=play,min_cell_hit=abs((small_envelope^wall).volume()),lug=lugs)


def end_probes(p,side):
    """Enlarge the end seam and force the loose lid against the opposite end."""
    f=door.frame(p)
    base=audit._local(shell.foot(p,assembly.layout(p,side)),p)
    cover=door.door(p)
    cell=door.cell(p,14.5,50.5,p.door_ribbon)
    tool=door.Manifold.cylinder(28.,.5,.5,48).translate((0,0,-28.))
    result={}
    for sign in (-1,1):
        y=f.box_y[1]-2.80 if sign>0 else f.box_y[1]-2.80-50.50
        block=base.translate((0,sign*audit.FAT,0))+door.holder(p)
        offset=-sign*(f.gap-door.END_LIP+3*audit.FAT+audit.WEAR)
        covers=[cover.translate((0,offset,z)) for z in (-.25,.25)]
        paths=0
        hits=[]
        for dx in (0.,1.8,-1.8):
            for angle in np.arange(.5,22.1,.5):
                for aim_z in (-1.5,0.,1.5):
                    target=(f.cx+dx,y-sign*.25,f.axis+aim_z)
                    rod=tool.rotate((float(angle*sign),0.,0.)).translate(target)
                    if abs((rod^block).volume())>1e-7 or abs((rod^cell).volume())<1e-5:
                        continue
                    paths+=1
                    for i,m in enumerate(covers):
                        if abs((rod^m).volume())<1e-7:
                            hits.append([i,dx,float(angle),aim_z])
        result[sign]=dict(tested=paths,open_paths=len(hits),example=hits[:2])
    return result


def contacts(p,lid_grams=None):
    for h in (.60,.53):
        mesh=door_fem.lid_model(p,h)
        contact={str(i):door_fem.press(p,model=mesh,error=i,lid_grams=lid_grams) for i in (-1,0,1)}
        yield dict(pitch=h,contact=contact,spring=door_fem.effort(p))



def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder",type=Path)
    ap.add_argument("sliced",type=Path)
    ap.add_argument("--stl",type=Path,default=Path(__file__).resolve().parents[1]/"stl")
    args=ap.parse_args()
    _,p,files=manifest.load_intact_set(args.stl,None,None)
    sliced=json.loads(args.sliced.read_text())
    assert manifest.fingerprint(args.stl,files) == sliced["fingerprint"]
    print(json.dumps(dict(previous=PREVIOUS, short_leaf=SHORT_LEAF, open_end=OPEN_END, old_pad=OLD_PAD, internal=internal(p))))
    for side in ("left","right"):
        print(json.dumps(dict(**tipping(p,side,args.folder,sliced), extremes=fit(p,side), leads=route_clearance(p,side),
                              wings=wing_space(p,side), alternative=alternate(p,side),
                              seam=end_probes(p,side),
                              corner=tilt_limits(p,side), terminals=terminal_stack(p,side))))
    for sample in contacts(p,sliced["parts"]["battery_door.stl"]["grams"]):
        print(json.dumps(sample,ensure_ascii=False))


if __name__=="__main__":
    main()
