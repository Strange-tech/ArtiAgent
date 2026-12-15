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
    if part=="case":
        shell=box((0,0,22.5),(72,67,45),3.2)
        return join(shell,box((0,-7.5,22.5),(65,74,37),1.0),cut=True)
    tray=box((0,-2.75,22.5),(63,62.5,35),1.55)
    join(tray,box((0,-2.75,32),(57,56.5,48),1.3),cut=True)
    face=box((0,-35.95,22.5),(71,4.1,43),1.5)
    stem=drum((0,-40,22.5),4.1,7,.5,"y")
    knob=drum((0,-45.2,22.5),9,5,1.9,"y")
    return join(tray,face,stem,knob)
