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
    if part=="stand":
        foot=box((0,0,3.2),(48,47,6.4),2.8)
        foot=join(foot,*[drum((x,y,3),2.4,10) for x in (-17,17) for y in (-15,15)],cut=True)
        stem=box((0,3,24),(18,15,46),3)
        return join(foot,stem,drum((0,1,47),12,22,1.5,"y"))
    rim=drum((0,-17,47),33,8,1.6,"y")
    rim=join(rim,drum((0,-17,47),26,14,axis="y"),cut=True)
    wheel=drum((0,-17,47),10,12,1,"y")
    for i in range(3):
        t=i*2*pi/3
        spoke=box((16*cos(t)-2*sin(t),-17,47+16*sin(t)+2*cos(t)),
                  (25,5,5),1.6,(0,-t-.18,0))
        join(wheel,spoke)
    join(wheel,rim)
    grip=drum((29,-26,47),3.6,15,.7,"y")
    return join(wheel,grip,drum((29,-39,47),5.4,14,2,"y"))
