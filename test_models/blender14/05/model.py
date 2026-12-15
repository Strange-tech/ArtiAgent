import bpy
from math import pi, sin, cos

def apply(a,m):
    bpy.context.view_layer.objects.active=a
    if 'FINISHED' not in bpy.ops.object.modifier_apply(modifier=m.name):
        raise ValueError("Modifier failed")
    return a

def rounded(a,b):
    if b:
        m=a.modifiers.new("Soft edges","BEVEL")
        m.width=b
        m.segments=4
        m.limit_method='ANGLE'
        m.angle_limit=.45
        apply(a,m)
    return a

def box(p,d,b=0,rot=(0,0,0)):
    bpy.ops.mesh.primitive_cube_add(size=1,location=p)
    a=bpy.context.object
    a.dimensions=d
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    rounded(a,b)
    a.rotation_euler=rot
    bpy.context.view_layer.update()
    return a

def drum(p,r,h,b=0,axis="z"):
    rot={"z":(0,0,0),"y":(pi/2,0,0),"x":(0,pi/2,0)}[axis]
    bpy.ops.mesh.primitive_cylinder_add(vertices=64,radius=r,depth=h,location=p,rotation=rot)
    return rounded(bpy.context.object,b)

def join(a,*others,cut=False):
    for other in others:
        m=a.modifiers.new("Shape","BOOLEAN")
        m.operation="DIFFERENCE" if cut else "UNION"
        m.solver="MANIFOLD"
        m.object=other
        apply(a,m)
        bpy.data.objects.remove(other,do_unlink=True)
    return a

def build(part):
    if part=="cradle":
        plate=box((0,0,50),(66,7,100),3.3)
        # Long air slots leave the upper hinge band solid.
        join(plate,*[box((x,0,39),(6,16,35),2.8) for x in (-16,-8,0,8,16)],cut=True)
        for x in (-19,19):
            join(plate,box((x,-9,3),(20,21,6),2.4),
                 box((x,-18,7),(20,4.5,13),2.1))
        return plate
    leg=box((0,12,38),(42,8,76),3.6)
    # Broad feet and a window for the kickstand.
    return join(leg,box((0,12,34),(29,30,49),5.3),cut=True)
