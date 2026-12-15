import bpy, math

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


def build(part):
    if part=="pointer":
        a=op(disk(10,6,(0,0,11),1.0),box((33,4,3.4),(17,0,11),1.2))
        return op(a,disk(3,3.4,(32,0,11),0.6))
    a=disk(42,7,(0,0,3.5),1.4)
    for i in range(14):
        t=math.radians(-55+10*i)
        a=op(a,disk(1.35 if i in (0,13) else .82,2,(36*math.cos(t),36*math.sin(t),7),0),True)
    return a
