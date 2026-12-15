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
    if part=="cursor":
        a=box((18,18,4),(0,0,9),1.1)
        return op(a,box((7,13,8),(0,0,13),2))
    a=box((110,30,6),(0,0,3),2.2)
    a=op(a,disk(3,10,(-49,0,3)),True)
    for i in range(-8,9):
        a=op(a,box((.9,5 if i%2==0 else 3,2),(4*i,12.4,6.3)),True)
    return a
