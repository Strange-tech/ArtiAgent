"""Operation-aware, reduced snap contact replay. Unit system mm, N, MPa."""
import math
import numpy as np
import manifold3d as md
from synthesis.snap_fit import measure, ranges, validate_profile
from .snap_beam import solve_beam
from ..solids import path_check

SCOPE = ("A local displacement-controlled, geometrically nonlinear, reversible beam FEM. "
         "Worst sampled meridional obstacle replicated on symmetric arms. Axial force uses "
         "elastic work plus first-order Coulomb work from transverse reactions. No shell, "
         "fillet stress, self-contact away from sampled planes, dynamics of snap-through, "
         "yield, permanent set, creep, fatigue or calibrated material claim.")


def _rigid(g, shift):
    """Keep a 3D swept collision test for material outside the slotted span."""
    d = g.summary
    z = d["root_z_mm"]
    plug, socket = g.moving,g.fixed
    flex=socket if d["flex_sign"]==1 else plug
    upper,lower=flex.split_by_plane((0,0,1),z)
    parts=upper.decompose()
    arms=[p for p in parts if p.bounding_box()[5] > d["tip_z_mm"]-.05 and
          p.bounding_box()[2] <= z+.01 and p.volume() > 0]
    if len(arms)!=d["petals"]:
        raise ValueError("Slotted arms are not independently connected to the clamp")
    remainder=md.Manifold.batch_boolean([lower]+[p for p in parts if p not in arms],md.OpType.Add)
    if d["flex_sign"]==1:socket=remainder
    else:plug=remainder
    if plug.is_empty() or socket.is_empty():
        raise ValueError("No load-bearing root outside the fitted slotted region")

    def pose(t):
        a=np.eye(4)
        a[2,3]=shift*t
        return a
    state,f=path_check(plug,socket,pose,abs(shift),depth=17,budget=4096)
    hit={"state":state,"offset_mm":None if f is None else float(f*shift),
         "scope":"3D axial path excluding only the independently segmented slotted arms. Interior treated separately."}
    if state=="blocked":
        cut=plug.translate([0,0,shift*f])^socket
        hit.update(overlap_mm3=cut.volume(),bounds_mm=list(cut.bounding_box()))
        # Measure the obstruction on the true meridian through the witness volume.
        # Report it separately from the clamp-adjacent transition on the fingers.
        if g.summary["flex_sign"]>0:
            box=hit["bounds_mm"]
            z_mid=(box[2]+box[5])/2
            e1,e2=g.profiles[0]
            radius=float(ranges(e1,np.array([z_mid]))[0][0])
            axis_positions=np.linspace(0,shift,1001)
            ri,ro,_=ranges(e2,z_mid-axis_positions)
            eligible=np.isfinite(ro)&(ri<radius)
            if math.isfinite(radius) and np.any(eligible):
                head=float(np.max(ro[eligible]))
                hit.update(z_mm=z_mid, bore_radius_mm=radius, maximum_passing_radius_mm=head,
                           sampled_radial_interference_mm=max(0.,head-radius))
    return hit


def _geometry(g,full):
    d=g.summary
    ball=d["mode"]=="ball"
    inward=d["flex_sign"]<0
    shift=(g.fixed.bounding_box()[5]-g.moving.bounding_box()[2]+.4 if ball else
           g.fixed.bounding_box()[2]-g.moving.bounding_box()[5]-.4)
    if abs(shift)>150 or shift*(1 if ball else -1)<=0:
        raise ValueError("Unsupported insertion distance or sign")
    rigid=_rigid(g,shift)
    root,L=d["root_z_mm"],d["length_mm"]
    steps=max(20,math.ceil(abs(shift)/(.065 if full else .13)))
    offsets=np.linspace(shift,0,steps+1)
    stations=np.linspace(.002,L-.002,min(1000,math.ceil(L/(.048 if full else .09))+1))
    if len(stations)<5:raise ValueError("Short arm")
    # Include true stations at slope changes as well as uniform samples.
    extra=np.unique(np.concatenate([a[int(inward)][:,:,1].ravel()-root for a in g.profiles]))
    extra=extra[(extra>.005)&(extra<L-.005)]
    if len(extra)<600:stations=np.unique(np.r_[stations,extra-.0001,extra+.0001])
    z=stations+root
    delta=np.zeros((len(offsets),len(z)))
    free=np.full(len(z),np.inf)
    data=[]
    min_gap=np.inf
    for index,(socket,plug) in enumerate(g.profiles):
        # Evaluate stationary beam stations once. The opposing obstacle is
        # resampled independently at each relative placement from both meshes.
        a,b,outer=ranges(plug if inward else socket,z)
        free=np.minimum(free, a if inward else outer-b)
        # Reuse samples of the opposing profile along its axis. At a discontinuous
        # ledge, do not interpolate through an empty slice or across a step.
        st=.005 if full else .01
        lo=min(z[0],z[0]+shift*(1 if inward else -1))-.04
        hi=max(z[-1],z[-1]+shift*(1 if inward else -1))+.04
        grid=np.arange(lo,hi+st,st)
        inn,out,_=ranges(socket if inward else plug,grid)
        j=np.rint((z[None,:]+offsets[:,None]*(1 if inward else -1)-lo)/st).astype(int)
        if inward:
            gap=inn[j]-np.where(np.isfinite(b),b,0.)
            bad=(out[j] <= a)|(~np.isfinite(b))
        else:
            gap=a-out[j]
            bad=(inn[j]>=b)|(~np.isfinite(out[j]))
        gap[bad]=np.inf
        if not np.isfinite(gap).any():
            if index>=d["petals"]:continue
            raise ValueError("Missing mating meridian")
        if min(gap[-1])<-.025:raise ValueError("Undeformed seated overlap. Inspect seating geometry.")
        min_gap=min(min_gap,float(min(gap[-1])))
        delta=np.maximum(delta,-gap)
        data.append(round(float(max(0,-gap.min())),5))
    if np.any(~np.isfinite(delta)):
        raise ValueError("Unbounded radial obstacle")
    if np.max(delta)<1e-5:
        raise ValueError("No elastic capture along path. Check throat, head and declared section.")
    core=data[:d["petals"]]
    if min(core)<.85*max(core):raise ValueError("Nonuniform petal interference needs individual geometry")
    if len(data)>len(core):d["tab_side_obstacles_mm"]=data[len(core):]
    peak=int(np.argmax(delta))
    _,j=np.unravel_index(peak,delta.shape)
    hit=np.flatnonzero(np.max(delta,axis=1)>1e-5)
    # Only a sampled separation along the removal axis, not a free-motion upper bound.
    axial_free=[float(abs(offsets[min(int(hit[-1])+1,steps)])),float(abs(offsets[hit[-1]]))]
    edge=g.profiles[0][int(inward)]
    radial=ranges(edge,z)[int(inward)][j]
    d.update(zoom_mm=[float(radial),float(z[j])],required_deflection_mm=float(np.max(delta)),
             arm_deflections_mm=core,first_contact_extra_mm=axial_free,
             seated_radial_clearance_mm=None if not np.isfinite(min_gap) else min_gap,
             simple_beam_strain=float(np.max(1.5*d["thickness_mm"]*delta/stations[None,:]**2)),
             travel_step_mm=float(abs(shift)/steps),section_step_mm=st)
    return offsets,stations,delta,free,rigid


def _forces(samples,coefficients):
    """Conservative elastic work derivative and sliding-work approximation."""
    u=np.array([q["energy_nmm"] for q in samples])
    x=np.cumsum([0]+[abs(q["offset_mm"]-p["offset_mm"]) for p,q in zip(samples,samples[1:])])
    base=np.gradient(u,x)
    normal=np.array([q["contact_n"] for q in samples])
    for i,q in enumerate(samples):
        q["axial_n"]=float(base[i]+coefficients[0]*normal[i])
    return {str(mu):float(max(0,max(base+mu*normal))) for mu in coefficients}


def _trial(g,host,full):
    offsets,s,delta,free,rigid=_geometry(g,full)
    d=g.summary
    prof=host["snap_profile"]
    mat=prof["provisional_simulation"]
    tol=prof["fabrication_constraints"]
    E=mat["youngs_modulus_mpa"]
    n=d["petals"]
    mu=[mat["friction_coefficient"],*mat["friction_sensitivity_range"]]
    L=d["length_mm"]
    inward=d["mode"]=="squeeze"
    params=(L,d["thickness_mm"],d["width_mm"],E)
    elements=20 if full else 10
    issues=[]
    if rigid["state"]!="clear":issues.append("unintended_rigid_obstruction" if rigid["state"]=="blocked" else "unresolved_rigid_route")
    if d["min_shank_mm"]+1e-4<tol["minimum_structural_wall_mm"]:issues.append("thin_elastic_arm")
    radial=d["seated_radial_clearance_mm"]
    if radial is None or radial+1e-5<tol["radial_clearance_mm"]:issues.append("check_radial_fit")
    if d["first_contact_extra_mm"][0]<tol["axial_clearance_mm"]-1e-6:issues.append("check_axial_fit")
    # An obstructed uncut collar invalidates the route, including the adjoining
    # clamped fillet. Isolate only the distal lip for an explicitly conditional
    # counterfactual. Never treat that load as a successful insertion.
    root_bad=(s < min(L*.18,d["thickness_mm"])) & (delta.max(axis=0)>1e-6)
    if np.any(root_bad):
        issues.append("contact_at_clamp")
        d["clamp_transition_interference_mm"]=float(delta[:,root_bad].max())
        if rigid["state"]!="blocked":
            raise ValueError("Contact at clamp outside beam assumptions. Increase root bore clearance.")
        delta[:,root_bad]=0.
        d["simple_beam_strain"]=None
    def solve(bounds):
        r=solve_beam(*params,bounds,elements=elements)
        if r["status"]!="solved":raise ValueError(r["reason"])
        return r
    unloaded=solve([])
    def frame(i,stage,sol,press=0.):
        nodes=np.asarray(sol["nodes"])
        y=np.interp(s,nodes[:,0],nodes[:,2])
        clearance=float(min(free-y))
        if clearance<0 and "insufficient_deflection_space" not in issues:
            issues.append("insufficient_deflection_space")
        return dict(stage=stage,offset_mm=float(offsets[i]),nodes=sol["nodes"],
                    peak_strain=sol["peak_strain"],stress_mpa=sol["peak_strain"]*E,
                    energy_nmm=n*sol["energy_nmm"],contact_n=max(n*sol["reaction_n"]-press,0.),
                    min_free_mm=clearance if np.isfinite(clearance) else None,
                    press_n=press,axial_n=0.,tip_mm=float(nodes[-1,2]))
    # Keep all potential contact stations. Remove inactive constraints only
    # after checking the displacement field against every sampled obstacle.
    def contact(row):
        ids=np.flatnonzero(row>1e-7)
        if not len(ids):return unloaded
        chosen=[int(ids[np.argmax(row[ids]/s[ids]**1.5)])]
        for _ in range(12):
            r=solve([(s[k],row[k])for k in chosen])
            nodes=np.array(r["nodes"])
            err=row-np.interp(s,nodes[:,0],nodes[:,2])
            err[chosen]=-1
            if max(err)<.0005:return r
            chosen.append(int(np.argmax(err)))
        return solve(list(zip(s[ids],row[ids])))
    rises=delta.max(axis=1)
    active=np.flatnonzero(rises>1e-6)
    if not len(active):
        raise ValueError("No remaining elastic engagement after excluding a clamped-root collision")
    # A jump straight to the full obstacle gives no evidence of camming.
    # Prescribed radial motion can otherwise disguise a square entry shoulder.
    if rises[active[0]]>=max(rises)-1e-5:
        issues.append("unresolved_lead_in")
    if d["mode"]=="pull" and rises[active[-1]]>=max(rises)-1e-5:
        issues.append("unresolved_pull_ramp")
    ins=[frame(i,"insert",contact(row))for i,row in enumerate(delta)]
    if ins[-1]["tip_mm"]>.001:issues.append("residual_contact")
    forces=_forces(ins,mu)
    unassisted=[dict(q,stage="extract") for q in reversed(ins)]
    resistance=_forces(unassisted,mu)
    coarse=[dict(x) for x in unassisted[::2]]
    if len(unassisted)%2==0:coarse.append(dict(unassisted[-1]))
    step_sensitivity={"twice_step_removal_n":_forces(coarse,mu),
                      "twice_step_insertion_n":_forces(list(reversed(coarse)),mu),
                      "scope":"Differentiate the same sampled work curve at two spacings. Sharp shoulders may be unresolved."}
    rest=frame(-1,"seated",unloaded)
    sequence=ins+[rest,dict(rest,stage="hold")]
    release_stroke=None
    assisted=None
    press_force=0.
    if inward:
        press=d["press_z_mm"]-d["root_z_mm"]
        demand=np.max(delta,axis=0)
        def uncover(stroke):
            b=solve([(press,stroke)])
            nodes=np.array(b["nodes"])
            y=np.interp(s,nodes[:,0],nodes[:,2])
            return b,float(np.min((y-demand)[demand>0]))
        # A small positive separation avoids interpreting tangent engagement as release.
        low=0.
        high=min(press*.40,max(.5,float(np.max(demand))*2.5))
        if uncover(high)[1]<.01: raise ValueError("Insufficient pressure-pad leverage to clear the catch")
        for _ in range(16):
            mid=(high+low)/2
            if uncover(mid)[1]<.01:low=mid
            else:high=mid
        release_stroke=high
        pressure=uncover(high)[0]
        press_force=pressure["reaction_n"]*n
        for h in np.linspace(0,high,24):
            b=solve([(press,h)])
            sequence.append(frame(-1,"release",b,n*b["reaction_n"]))
        # Hold the buttons until the hook is guided by the throat. Then
        # unload against the actual contact constraints and finish sliding.
        lift=int(np.argmax(np.max(delta,axis=1)[::-1]))
        lift=len(offsets)-1-lift
        for outer,inner in g.profiles:
            m=d["press_z_mm"]
            pad=ranges(inner,np.array([m]))[1][0]
            _,barrier,_=ranges(outer,m+offsets[lift:])
            if np.any(np.isfinite(barrier)&(barrier>pad-high)):
                if "pad_access_during_extraction" not in issues:issues.append("pad_access_during_extraction")
        pulled=[]
        for i in range(len(offsets)-1,lift-1,-1):
            pulled.append(frame(i,"extract",pressure,press_force))
        sequence.extend(pulled)
        # Transfer load without erasing contact energy at the transition.
        for h in np.linspace(high,0,14):
            bounds=[(s[j],delta[lift,j]) for j in np.flatnonzero(delta[lift]>1e-6)]
            b=solve([(press,h)]+bounds)
            f=sum(c["force_n"] for c in b["contacts"] if abs(c["s_mm"]-press)<1e-7)
            sequence.append(frame(lift,"release",b,n*f))
        tail=[dict(ins[i],stage="extract") for i in range(lift,-1,-1)]
        assisted=_forces(tail,mu) if len(tail)>1 else None
        sequence.extend(tail)
    elif d["mode"]=="pull":
        sequence.extend(unassisted)
    if not d["mode"]=="ball":sequence.append(frame(0,"recover",unloaded))
    peak=max(q["stress_mpa"] for q in sequence)
    if peak>mat["screening_tensile_stress_mpa"]:issues.append("provisional_stress_screen")
    if not any(q["contact_n"]>0 for q in ins):issues.append("no_contact_response")
    if not max(resistance.values())>0:issues.append("no_release_barrier")
    out=dict(geometry=d,rigid_remainder=rigid,issues=issues,scope=SCOPE,young_mpa=E,
             calibrated=False,friction=mu[0],allowable_mpa=mat["screening_tensile_stress_mpa"],
             elements=elements,force_sensitivity=step_sensitivity,peak_stress_mpa=peak,peak_strain=peak/E,press_n_total=press_force,
             press_stroke_mm_per_arm=release_stroke,press_assisted_extraction_n=assisted,
             insertion_n=forces,unassisted_removal_n=resistance,
             nominal_recovery_mm=ins[-1]["tip_mm"],predicted_barrier_nmm=max(q["energy_nmm"] for q in ins),
             residual_set_mm=None,service_pull_capacity_n=None,frames=sequence,
             pending=["Measured recovery and yield", "Service retention under specified loads",
                      "Layer adhesion, creep and repeated-life tests"])
    out["status"]="conflict" if rigid["state"]=="blocked" else ("review" if issues else "conditional")
    return out


def simulate(meshes,plan,host,full=False):
    """Fail closed on missing/unresolved dimensions. No substitution of nominal catalog values."""
    validate_profile(host)
    g=measure(meshes,plan,host["snap_task"])
    return _trial(g,host,full)


def attach(report, meshes, plan, host, full, out):
    """Save a separate replay; retain the rigid control even for a compliant route."""
    import hashlib
    from pathlib import Path
    from modeling.export import save
    from ..joint_protocols.evidence import mesh_digest
    from trimesh.transformations import euler_matrix
    rows=report.setdefault("checks",[])
    try:
        r=simulate(meshes,plan,host,full)
        r["mesh_sha256"]=mesh_digest(meshes)
        r["verification"]="full" if full else "draft"
        g=r["geometry"]
        folder=Path(out)
        angles=plan.get("print_rotation_deg",{})
        axis={}
        for k in [g["flex_part"],g["plug"],g["socket"]]:
            rot=euler_matrix(*np.deg2rad(angles.get(k,[0,0,0])),axes="sxyz")
            axis[k]=np.round(rot[:3,:3].T@[0,0,1],6).tolist()
        r["build_axes_local"]=axis
        aim=host["snap_profile"]["fabrication_constraints"].get("build_direction_local")
        if aim and any(not np.allclose(v,aim) for v in axis.values()):
            r["issues"].append("print_direction_differs")
            if r["status"]=="conditional":r["status"]="review"
        replay=folder/"snap-trace.json"
        save(replay,r)
        brief={k:v for k,v in r.items() if k!="frames"}
        brief.update(trace=replay.name,trace_sha256=hashlib.sha256(replay.read_bytes()).hexdigest())
        proto=report.get("joint_protocols",{}).get("joints",{}).get(g["joint"],{})
        if proto:
            proto["checks"].append(dict(check="as_built_splay",basis="mesh",status="measured",
                deflection_mm=g["required_deflection_mm"],per_arm_mm=g["arm_deflections_mm"]))
        gate={"conditional":"pass","review":"unknown","conflict":"fail"}[r["status"]]
        for c in rows:
            if (c.get("stage")=="assembly" and c.get("part")==g["plug"] and
                    c.get("state")=="blocked" and c.get("obstacle")==g["socket"] and
                    list(c.get("insertion",[]))==plan["assembly"][1]["insert"]):
                old=dict(c)
                c.clear()
                c.update(stage="assembly",part=g["plug"],status=gate,
                         state="elastic_screen" if gate=="pass" else "blocked" if gate=="fail" else "unknown",
                         rigid_control=old,reason="Reduced snap path: "+(", ".join(r["issues"]) or "local screen only"),
                         issues=r["issues"])
        row=dict(stage="snap_contact",status=gate,issues=r["issues"],joint=g["joint"],
                 reason="Uncalibrated local beam screen: "+(", ".join(r["issues"]) or "no sampled discrepancy"))
    except (ValueError,TypeError,IndexError,RuntimeError,KeyError,ArithmeticError,OSError) as exc:
        brief=dict(status="unknown",reason=str(exc),scope=SCOPE)
        row=dict(stage="snap_contact",status="unknown",reason=str(exc))
    report["snap_contact"]=brief
    rows.append(row)

