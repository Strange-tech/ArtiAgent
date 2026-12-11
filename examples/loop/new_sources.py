"""Four virtual objects. Author each through the project's isolated Blender worker."""

from pathlib import Path
from math import radians, pi
from modeling.blender import build
from modeling.export import save

COMMON = """import bpy, math

def finish(o, m):
    bpy.context.view_layer.objects.active=o
    bpy.ops.object.modifier_apply(modifier=m.name)
    return o

def round_edges(o,r):
    if r:
        m=o.modifiers.new("edge","BEVEL")
        m.width=r
        m.segments=3
        finish(o,m)
    return o

def box(size,xyz,r=0):
    bpy.ops.mesh.primitive_cube_add(size=1,location=xyz)
    o=bpy.context.object
    o.dimensions=size
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    return round_edges(o,r)

def disk(r,h,xyz,b=0):
    bpy.ops.mesh.primitive_cylinder_add(vertices=64,radius=r,depth=h,location=xyz)
    return round_edges(bpy.context.object,b)

def op(a,b,cut=False):
    m=a.modifiers.new("solid","BOOLEAN")
    m.operation="DIFFERENCE" if cut else "UNION"
    m.solver="EXACT"
    m.object=b
    finish(a,m)
    bpy.data.objects.remove(b,do_unlink=True)
    return a

"""
# These are separate solids. No physical guide or connector is supplied.
CASES = {
    "11": (
        "弧形刻度指针",
        "A tabletop sector gauge. The raised pointer points along +X at rest and turns about Z. Preserve the recessed scale, long pointer and round central boss. Dial radius 42, top z=7. Pointer boss radius 10, bottom z=8, top z=14.",
        ["dial", "pointer"],
        "read",
        "revolute",
        [0, 0, 7.5],
        [0, 0, 1],
        [-radians(55), radians(75)],
        [[[-16, -16, -2], [16, 16, 16]]],
        """
def build(part):
    if part=="pointer":
        a=op(disk(10,6,(0,0,11),1.0),box((33,4,3.4),(17,0,11),1.2))
        return op(a,disk(3,3.4,(32,0,11),0.6))
    a=disk(42,7,(0,0,3.5),1.4)
    for i in range(14):
        t=math.radians(-55+10*i)
        a=op(a,disk(1.35 if i in (0,13) else .82,2,(36*math.cos(t),36*math.sin(t),7),0),True)
    return a
""",
    ),
    "12": (
        "翻盖名片盒",
        "A slim business card case. Body spans x ±49, y ±32, z=0..13 with a 3 mm floor and walls. Lid spans the same XY, z=14..18. The hinge axis lies just behind the rear edge (+Y) along -X. Open upward. Keep the cavity, finger notch and front outline.",
        ["tray", "lid"],
        "open",
        "revolute",
        [0, 33, 13.5],
        [-1, 0, 0],
        [0, radians(105)],
        [[[-47, 24, 4], [47, 41, 21]]],
        """
def build(part):
    if part=="lid":
        a=box((98,64,4),(0,0,16),1.8)
        return op(a,box((43,15,2),(0,0,18.45),.7),True)
    a=box((98,64,13),(0,0,6.5),2.6)
    a=op(a,box((92,58,16),(0,0,11),1.6),True)
    return op(a,disk(12,18,(0,-36,13)),True)
""",
    ),
    "13": (
        "直线标尺游标",
        "A linear position marker. Ruler spans x ±55, y ±15, z=0..6. Raised cursor spans x=-9..9 and y=-9..9, z=7..11, with a grip above. It slides from -32 to +32 mm on X. Preserve the recessed ticks along +Y, end hole and grip.",
        ["ruler", "cursor"],
        "slide",
        "prismatic",
        [0, 0, 6.5],
        [1, 0, 0],
        [-32, 32],
        [[[-46, -9, -1], [46, 9, 11]]],
        """
def build(part):
    if part=="cursor":
        a=box((18,18,4),(0,0,9),1.1)
        return op(a,box((7,13,8),(0,0,13),2))
    a=box((110,30,6),(0,0,3),2.2)
    a=op(a,disk(3,10,(-49,0,3)),True)
    for i in range(-8,9):
        a=op(a,box((.9,5 if i%2==0 else 3,2),(4*i,12.4,6.3)),True)
    return a
""",
    ),
    "14": (
        "桌面线轴",
        "A freely spinning spool on a low round foot. Do not add angular stops. Foot radius 32, top z=7. Spool radius 26, bottom z=9, top z=44. Its central drum radius is 12. Keep the flanges and finger holes clear while retaining the spool axially.",
        ["foot", "spool"],
        "spin",
        "continuous",
        [0, 0, 8],
        [0, 0, 1],
        [-pi, pi],
        [[[-12, -12, -1], [12, 12, 46]]],
        """
def build(part):
    if part=="foot":
        return disk(32,7,(0,0,3.5),2)
    a=op(disk(26,4,(0,0,11),1.2),disk(12,30,(0,0,26.5),.5))
    a=op(a,disk(26,4,(0,0,42),1.2))
    for i in range(6):
        t=i*math.pi/3
        a=op(a,disk(4,7,(19*math.cos(t),19*math.sin(t),42)),True)
    return a
""",
    ),
}


def author(folder, case):
    title, task, links, name, kind, origin, axis, limits, boxes, body = CASES[case]
    folder.mkdir(parents=True)
    spec = dict(
        links=links,
        joints=[
            dict(
                name=name,
                type=kind,
                parent=links[0],
                child=links[1],
                axis=axis,
                origin_mm=origin,
                limits=limits,
            )
        ],
    )
    save(folder / "spec.json", spec)
    save(folder / "brief.json", dict(title=title, task=task, boxes_mm=boxes))
    result = build(folder / "virtual", COMMON + body, spec)
    save(folder / "author.json", result)
    if result["intersections"] or not all(
        m["status"] == "pass" for m in result["motion"]
    ):
        raise ValueError(f"{case} failed its virtual sweep")
    print(case, title, "passed", flush=True)


if __name__ == "__main__":
    import sys

    for case in sys.argv[2:] or CASES:
        author(Path(sys.argv[1]) / case, case)
