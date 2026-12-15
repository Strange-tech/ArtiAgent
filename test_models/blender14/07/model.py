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

def shade_shell():
    def taper(z,h,lower,upper):
        bpy.ops.mesh.primitive_cone_add(vertices=64,radius1=lower,radius2=upper,depth=h,location=(66,1.5,z))
        return bpy.context.object
    shell=rounded(taper(87.5,37,21,11),.75)
    join(shell,drum((66,1.5,70),21.5,3,.8))
    join(shell,taper(80.4,33,19.9,10.98),cut=True)
    crown=drum((66,1.5,108),8,7,1.5)
    # Embossed cooling cap above the lamp.
    join(shell,crown)
    for y in (-2.5,1.5,5.5):
        join(shell,box((66,y,111.4),(8.5,1.6,3.5),.7),cut=True)
    return shell

def build(part):
    if part=="base":
        foot=drum((13,0,4.5),37,9,2.6)
        switch=drum((29,-14,9.8),5.5,3.2,1)
        stem=box((0,6,15),(18,11,19),2.8)
        return join(foot,switch,stem,drum((0,6,23),10,12,1.1,"y"))
    if part=="arm":
        # Centreline runs (30,0,78) between the two round end pads.
        from math import atan2
        rot=(0,atan2(30,78),0)
        beam=box((15,-5.5,62),(15,8,81),2.4,rot)
        join(beam,box((15,-5.5,62),(6.5,22,54),3.1,rot),cut=True)
        return join(beam,drum((0,-5.5,23),10,9,.9,"y"),
                    drum((30,-5.5,101),10,9,.9,"y"))
    head=drum((30,6,101),10,12,1.1,"y")
    neck=box((46,6,101.4),(32,7.4,7.2),1.6)
    return join(head,neck,shade_shell())
