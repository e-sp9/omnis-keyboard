"""Check how much the central beam has to bend and whether the bearing can react the load."""
import json
from itertools import product
import numpy as np
from . import door, geom
from .params import DEFAULT


def rigid(p,lid):
    f=door.frame(p)
    return lid-geom.box(5.,9.,f.cy-p.door_leaf[0]/2+.01,f.cy+p.door_leaf[0]/2-.01,f.zb+2.7,f.zb+5.6)


def follower(p,host,lid):
    # Extract the two profiles from the triangles. In local lid coordinates, the
    # left boundary of the beam must clear the rightmost point of the cam at
    # every shared height. Piecewise linear extrema occur at the vertices.
    f=door.frame(p)
    def section(m):
        return m.translate((0,-f.cy,0)).rotate((-90,0,0)).slice(0).to_polygons()
    tip=section(lid ^ geom.box(5.,9.,f.cy-1,f.cy+1,f.zb+2.7,f.zb+5.6))
    teeth=section(host ^ geom.box(4.75,8.,f.cy-1,f.cy+1,f.zb+3.65,f.zb+9.))
    def shell(paths):
        return np.vstack([np.stack((q,np.roll(q,-1,axis=0)),axis=1) for q in paths])
    nose=shell(tip)
    wall=shell(teeth)
    centre=[f.xh,f.zh]
    def sample(a,dx=0.,dz=0.,bias=0.):
        t=np.radians(a)
        s,c=np.sin(t),np.cos(t)
        tr=np.array([[c,s],[-s,c]])
        edges=(wall-centre-[dx,dz])@tr+centre
        best=(0.,0.,0.,0.)
        for (x,z),(y,h) in edges:
            if abs(h-z)<1e-7 or h<z:
                continue
            # Outward normal on the +X side of the stationary wall.
            nx,nz=np.array([h-z,x-y])/np.hypot(h-z,x-y)
            for (u,v),(w,k) in nose:
                if v<=k+1e-7:
                    continue
                lo,hi=max(z,k),min(h,v)
                if lo>hi:
                    continue
                for level in (lo,hi):
                    xx=x+(y-x)*(level-z)/(h-z)
                    delta=xx-u-(w-u)*(level-v)/(k-v)+bias
                    if delta>best[0]:
                        best=(delta,xx-f.xh,level-f.zh,nz/nx)
        return best
    return sample


def demand(p,samples,E,mu):
    # Lower-bound drive with a vertical thumb. At a given deflection the spring
    # balances cam force along local X. Tangent friction opposes the velocity
    # including the change of deflection. Test the remaining bearing force
    # against the normal cone of the actual circular sector.
    span,w,h=p.door_leaf
    k=16*E*h*w**3/span**3
    rows=[]
    # A cam corner can bear on the nose rather than the other way round.
    # Infer the normal from the actual contact motion in the lid frame.
    rates=np.gradient([r[1][0] for r in samples],np.radians([r[0] for r in samples]))
    for rate,(angle,(d,x,z,_)) in zip(rates,samples):
        if d==0:
            continue
        slope=(z+rate)/x
        a=np.radians(angle)
        c,s=np.cos(a),np.sin(a)
        if 1+mu*slope<=0:
            return dict(jam=angle)
        fx=k*d
        fz=fx*(slope-mu)/(1+mu*slope)
        moment=max(0.,x*fz-z*fx)
        cx,cz=c*fx+s*fz,c*fz-s*fx
        rows.append((angle,d,moment,cx,cz))
    result={}
    for x in range(11,17):
        needed=[]
        outside=[]
        for angle,d,m,cx,cz in rows:
            # Bearing friction torque mu R N. Solve the torque equation with
            # N=|reaction|/sqrt(1+mu²); one resultant contact, no preload.
            arm=door.frame(p).xh-x
            load=m/arm
            for _ in range(16):
                load=(m+mu*p.door_radius*np.hypot(cx,cz+load)/np.hypot(1,mu))/arm
            needed.append(load)
            phi=np.degrees(np.arctan2(cx,cz+load)-np.arctan(mu))
            low=max(np.degrees(np.arcsin(-.4/p.door_radius)),angle-np.degrees(np.arcsin(1.8/p.door_radius)))
            high=np.degrees(np.arcsin(1.25/p.door_radius))
            if not low<=phi<=high:
                outside.append(angle)
        result[x]=dict(peak=max(needed,default=0.),missing_reaction=len(outside),first=next(iter(outside),None))
    return dict(k=k,peak_moment=max((r[2] for r in rows),default=0.),press=result)


def audit(p,host,lid):
    sample=follower(p,host,lid)
    results=[]
    span,w,h=p.door_leaf
    for dx,dz,bias in ((0.,0.,0.),(0.,.2,.30),(0.,-.25,-.35),(.44,0.,0.),(-.44,0.,0.),(.74,-.25,-.35),(-.74,.2,.3)):
        curve=[(a,sample(a,dx,dz,bias)) for a in np.arange(0,p.door_tilt+.001,.1)]
        angle,(maximum,*_)=max(curve,key=lambda r:r[1][0])
        loads=[dict(E=E,mu=mu,**demand(p,curve,E,mu)) for E,mu in product((2320.,2690.,2750.,2810.),(.0,.15,.35,.55))]
        results.append(dict(dx=dx,dz=dz,bias=bias,max_mm=maximum,at=angle,
                            closed=curve[0][1][0],opened=curve[-1][1][0],
                            strain=12*w*maximum/span**2,loads=loads))
    return results


def seats(p,host,lid):
    """Optimistic simultaneous sliding contact; allow only compressive reactions.

    Edge normals of both bearing sectors form a cone. A first solution with
    positive reactions would still require closure of all corresponding gaps.
    """
    f=door.frame(p)
    follow=follower(p,host,lid)
    hook,seat=door.jaws(p)
    hook=hook^lid
    seat=seat^host
    span,w,h=p.door_leaf
    k=16*2750*h*w**3/span**3
    cases=[]
    # Sample the radial limits of the common arcs after seating by 0.05 mm.
    for t in np.arange(5.7,8.51,.1):
        d,x,z,_=follow(t)
        if d==0:
            continue
        rate=(follow(t+.01)[0]-follow(t-.01)[0])/np.radians(.02)
        slope=(z+rate)/x
        a=np.radians(t)
        c,s=np.cos(a),np.sin(a)
        contact=door.tilt(p,hook,t,.05)^seat
        normals=[]
        for shoe,direction,r in ((contact,1.,5.72),(door.tilt(p,lid,t).translate((0,0,.05))^door.bearings(p)^host,-1.,2.2)):
            if shoe.volume()<1.e-6:
                continue
            for u in shoe.bounding_box()[::3]:
                nx=np.clip((u-f.xh)/r,-1,1)
                normals.append([direction,r,nx,np.sqrt(1-nx**2)])
        for mu in (0.,.15,.35,.55):
            fx=k*d
            fz=fx*(slope-mu)/(1+mu*slope)
            torque=x*fz-z*fx
            cam=np.array([c*fx+s*fz,c*fz-s*fx,-torque])
            # Sum of XY forces in section and positive opening torque.
            cols=[[j*u-mu*v,j*v+mu*u,-mu*r] for j,r,u,v in normals]
            for pos in (11.,13.,16.,34.2):
                sign=1 if pos<f.xh else -1
                solutions=[]
                for i,col in enumerate(cols):
                    for other in cols[:i]:
                        mat=np.column_stack([col,other,[0.,sign,abs(f.xh-pos)]])
                        if abs(np.linalg.det(mat))<1e-9:
                            continue
                        q=np.linalg.solve(mat,-cam)
                        if min(q)>-1.e-7:
                            solutions.append(q)
                cases.append(dict(angle=t,mu=mu,x=pos,contact=contact.volume(),
                                  forces=min(solutions,key=lambda q:q[-1]).tolist() if solutions else None))
    return cases


if __name__=="__main__":
    from .rocker_motion import meshes
    lid,hosts=meshes(DEFAULT)
    print(json.dumps(dict(beam=audit(DEFAULT,hosts["left"],lid),reaction=seats(DEFAULT,hosts["left"],lid))))
