"""Section-based C1 design measurements for slotted axial snaps, in mm.

A declaration locates the interface. Dimensions are always recovered from
the two final solids, never from the starter catalog or editable assertions.
"""
from dataclasses import dataclass
import math
import numpy as np
import manifold3d as md

MODES = ("ball", "pull", "squeeze")


def _num(x):
    return type(x) in (float, int) and math.isfinite(x)


def validate_profile(contract):
    p = contract.get("snap_profile")
    if p is None:
        if "snap_task" in contract:
            raise ValueError("snap_task requires a frozen snap_profile")
        return
    if not isinstance(p, dict) or contract.get("snap_task") not in MODES:
        raise ValueError("snap_profile requires a frozen snap_task: ball, pull or squeeze")
    validate_material_profile(p)


def validate_material_profile(p):
    """Shared bounded material and FDM inputs for axial and rotary contact."""
    if not isinstance(p, dict):
        raise ValueError("Missing frozen material profile")
    for group, keys in (("manufacturing", ("wall_loops", "joint_infill_ratio",
                              "nozzle_temperature_c", "bed_temperature_c", "layer_height_mm", "nozzle_diameter_mm")),
                        ("provisional_simulation", ("youngs_modulus_mpa", "screening_tensile_stress_mpa")),
                        ("fabrication_constraints", ("radial_clearance_mm", "axial_clearance_mm",
                                                    "minimum_structural_wall_mm"))):
        item = p.get(group)
        if not isinstance(item, dict) or any(not _num(item.get(k)) or item[k] <= 0 for k in keys):
            raise ValueError("Incomplete or invalid snap profile: " + group)
    density=p.get("material_reference",{}).get("density_kg_m3")
    if not _num(density) or density<=0:
        raise ValueError("Positive material density required")
    mat, m = p["provisional_simulation"], p["manufacturing"]
    interval = mat.get("friction_sensitivity_range")
    mu = mat.get("friction_coefficient")
    if (not isinstance(interval, list) or len(interval) != 2 or
            not all(_num(v) for v in [*interval, mu]) or not 0 <= interval[0] <= mu <= interval[1] <= 2):
        raise ValueError("Invalid friction range")
    if (type(m["wall_loops"]) is not int or m["wall_loops"] > 50 or m["joint_infill_ratio"] > 1
            or m["nozzle_temperature_c"] > 250 or m["bed_temperature_c"] > 90):
        raise ValueError("Invalid PLA screening profile")


def declaration(plan, mode):
    protocols = plan.get("joint_protocols", {})
    if len(protocols) != 1:
        raise ValueError("One axial snap joint is required")
    name, proto = next(iter(protocols.items()))
    ball = mode == "ball"
    if mode not in MODES or proto["family"] != ("snap_ball" if ball else "conical_snap"):
        raise ValueError("Keep the host snap family and operation")
    parts = proto["parts"]
    fixed, moving = parts["socket"], parts["ball" if ball else "plug"]
    if set(plan["parts"]) != {fixed, moving} or fixed == moving:
        raise ValueError("Expected a two-piece snap")
    steps = plan["assembly"]
    if (len(steps) != 2 or steps[0].get('part') != fixed or steps[1].get('part') != moving or
            steps[1].get("insert") != [0, 0, -1 if ball else 1] or "thread" in steps[1]):
        raise ValueError("Place the socket first and press the head axially along the required Z direction")
    arm = moving if mode == "squeeze" else fixed
    spec = plan.get("snap_fit", {})
    if not isinstance(spec, dict) or set(spec) - {"mode","flex_part","petals","phi_deg","press_z_mm"}:
        raise ValueError("snap_fit accepts mode, flex_part, petals, phi_deg and press_z_mm only")
    if spec.get("flex_part", arm) != arm or spec.get("mode", mode) != mode:
        raise ValueError("Wrong flexible member or operation")
    n = spec.get("petals", 2 if mode == "squeeze" else 4)
    phi = spec.get("phi_deg", 0 if mode == "squeeze" else 45)
    if type(n) is not int or not 2 <= n <= 8 or not _num(phi) or abs(phi) > 360:
        raise ValueError("Supply 2..8 regularly spaced arms and a center-plane angle in degrees")
    press = spec.get("press_z_mm")
    if mode == "squeeze" and (not _num(press) or n != 2):
        raise ValueError("Two opposing push pads require snap_fit.press_z_mm at their exposed face")
    return dict(joint=name, mode=mode, socket=fixed, plug=moving, flex_part=arm, petals=n,
                phi_deg=phi, press_z_mm=press, flex_sign=-1 if mode=="squeeze" else 1, axial_sign=1)


def _sector_sections(obj, z, count):
    # Each isolated arm must appear as a separate azimuthal component.
    parts = []
    for c in obj.slice(float(z)).decompose():
        if c.area() < .01:
            continue
        a, b, x, y = c.bounds()
        if a <= 0 <= x and b <= 0 <= y and (x-a)*(y-b) > 0:
            # A large collar may enclose the arms. Decide by angular support,
            # rather than suppressing a rounded arm crossing both axes.
            v = np.concatenate(c.to_polygons())
            t = np.sort(np.arctan2(v[:,1],v[:,0]))
            if np.max(np.diff(np.r_[t,t[0]+2*np.pi])) < 2.8:
                continue
        parts.append(c)
    if len(parts) != count:
        return []
    angles = np.sort([math.atan2(b+d,a+c) for a,b,c,d in (item.bounds() for item in parts)])
    spacing = np.diff(np.r_[angles, angles[0]+2*np.pi])
    if np.max(abs(spacing-2*np.pi/count)) > .25:
        return []
    return parts


def _span(obj, count):
    top = obj.bounding_box()[5]
    bottom = obj.bounding_box()[2]
    # Start at the free end, bracket loss of separation, then bisect.
    zs = np.arange(top-.01, max(bottom,top-100), -.20)
    ok = []
    for z in zs:
        if _sector_sections(obj,z,count):
            ok.append(float(z))
        elif ok:
            break
    if len(ok) < 4:
        raise ValueError("No continuous set of separated slotted arms at the declared count")
    a,b=ok[-1]-.20,ok[-1]
    for _ in range(12):
        mid=(a+b)/2
        if _sector_sections(obj, mid, count):
            b=mid
        else:
            a=mid
    lo,hi=ok[0],min(top,ok[0]+.2)
    for _ in range(12):
        mid=(lo+hi)/2
        if _sector_sections(obj,mid,count):lo=mid
        else:hi=mid
    return float(b), float(lo)


def section(mesh, phi, lateral=0.):
    """True central meridian through the finished mesh. Return radial edge segments."""
    r = math.radians(phi)
    cs, sn = math.cos(r), math.sin(r)
    v = np.asarray(mesh.vertices) @ np.array([[cs,0,sn],[sn,0,-cs],[0,1,0]])
    obj = md.Manifold(md.Mesh64(v.copy(), np.asarray(mesh.faces, dtype=np.uint64).copy()))
    edges = []
    for poly in obj.slice(float(lateral)).simplify(1e-5).to_polygons():
        edges.extend(zip(poly,np.roll(poly,-1,axis=0)))
    if not edges:
        raise ValueError("Section misses mesh")
    return np.asarray(edges)


def ranges(edges, z):
    """Innermost radius and the outside/next inside of the first positive solid."""
    z = np.asarray(z)
    values = np.full((len(z),4), np.inf)
    parity = np.zeros(len(z),dtype=bool)
    for (r,a),(s,b) in edges:
        if abs(a-b) < 1e-9:continue
        j = np.flatnonzero((z>=min(a,b)) & (z<max(a,b)))
        if not len(j):continue
        t=r+(s-r)*(z[j]-a)/(b-a)
        parity[j[t<=0]] ^= True
        q=j[t>0]
        values[q,-1] = t[t>0]
        values[q] = np.sort(values[q],axis=1)
    values[parity,1:] = values[parity,:-1].copy()
    values[parity,0]=0
    return values[:,:3].T


@dataclass
class Geometry:
    summary: dict
    profiles: list
    fixed: object
    moving: object


def measure(meshes, plan, mode):
    from verification.solids import solid
    data=declaration(plan,mode)
    fixed, moving = (solid(meshes[data[k]]) for k in ("socket","plug"))
    flex=moving if mode=="squeeze" else fixed
    n=data["petals"]
    start,tip=_span(flex,n)
    L=tip-start
    zs=start+L*np.linspace(.16,.72,24)
    profiles=[]
    widths=[]
    for i in range(n):
        angle=data["phi_deg"]+i*360/n
        outer,inner=(section(meshes[data[k]],angle) for k in ("socket","plug"))
        flex_edges=inner if mode=="squeeze" else outer
        lo,hi,_=ranges(flex_edges,zs)
        if not np.isfinite(hi).all() or np.any(lo<=0) or min(hi-lo)<.03:
            raise ValueError("Arm centerline falls outside isolated stock. Check phi_deg or slot separation.")
        widths.extend(hi-lo)
        profiles.append((outer,inner))
    t=float(np.median(widths))
    areas=[c.area() for c in _sector_sections(flex,start+.5*L,n)]
    if not areas:raise ValueError("No arm midsection")
    w=float(np.median(areas)/t)
    r=np.linspace(start+.008,tip-.008,182)
    le,ri,free=ranges(profiles[0][1 if mode=="squeeze" else 0],r)
    if not np.isfinite(ri).all() or min(le)<=0:
        raise ValueError("Declared centerline does not cross the complete slotted span")
    if mode=="squeeze":
        press=data["press_z_mm"]
        if not start<press<tip:
            raise ValueError("Press pad must lie on the actual flexible arm")
        for outer,inner in profiles:
            q=np.array([press-.08,press,press+.08])
            p0,p1,barrier=ranges(inner,q)
            f0,f1,_=ranges(outer,q)
            if not np.isfinite(p1).all() or np.any(np.isfinite(barrier)) or np.any((f1>p1)&np.isfinite(f1)):
                raise ValueError("No exposed opposing press surface at press_z_mm")
        # Parallel cuts at both sides of each tab detect corner interference
        # that a radial centreline alone can miss. Half widths come from the
        # two actual cross sections, not a claimed pad width.
        stations=[]
        for i in range(n):
            angle=data["phi_deg"]+i*360/n
            u=np.array([math.cos(math.radians(angle)),math.sin(math.radians(angle))])
            coords=[np.concatenate(v.to_polygons()) for v in _sector_sections(flex,start+.5*L,n)]
            v=max(coords,key=lambda v:np.mean(v@u))
            offsets=v@np.array([u[1],-u[0]])
            if min(offsets)>=0 or max(offsets)<=0:raise ValueError("Tab centerline misses the midsection")
            for side in (min(offsets),max(offsets)):
                for frac in (.45,.80,.975):
                    offset=float(frac*side)
                    profiles.append(tuple(section(meshes[data[k]],angle,offset) for k in ("socket","plug")))
                    stations.append(offset)
        data["tab_side_planes_mm"]=stations
    data.update(root_z_mm=start,tip_z_mm=tip,length_mm=L,thickness_mm=t,
                min_shank_mm=float(min(widths)),max_shank_mm=float(max(widths)),
                width_mm=w,region_radius_mm=[float(min(le)),float(max(ri))],
                section_method="Finished mesh, segmented transverse sections and arm meridians. "
                    "Effective prismatic width = median midsection area / median radial shank thickness.")
    return Geometry(data,profiles,fixed,moving)

