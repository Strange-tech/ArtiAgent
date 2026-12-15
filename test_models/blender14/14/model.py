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
    if part=="foot":
        return disk(32,7,(0,0,3.5),2)
    a=op(disk(26,4,(0,0,11),1.2),disk(12,30,(0,0,26.5),.5))
    a=op(a,disk(26,4,(0,0,42),1.2))
    for i in range(6):
        t=i*math.pi/3
        a=op(a,disk(4,7,(19*math.cos(t),19*math.sin(t),42)),True)
    return a
