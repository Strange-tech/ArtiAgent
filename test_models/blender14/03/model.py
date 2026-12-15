import bpy, math
from math import pi, sin, cos

def active(o):
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True)
    bpy.context.view_layer.objects.active=o

def bake(o,mod):
    active(o)
    bpy.ops.object.modifier_apply(modifier=mod.name)
    return o

def bevel(o,r):
    if r:
        m=o.modifiers.new("Edge","BEVEL")
        m.width=r
        m.segments=4
        m.limit_method='ANGLE'
        bake(o,m)
    return o

def cyl(r,h,at,b=0,rot=(0,0,0),n=64):
    bpy.ops.mesh.primitive_cylinder_add(vertices=n,radius=r,depth=h,location=at,rotation=rot)
    return bevel(bpy.context.object,b)

def box(size,at,b=0,rot=(0,0,0)):
    bpy.ops.mesh.primitive_cube_add(size=1,location=at)
    o=bpy.context.object
    o.dimensions=size
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    bevel(o,b)
    o.rotation_euler=rot
    bpy.context.view_layer.update()
    return o

def combine(o,*tools,op='UNION'):
    for t in tools:
        m=o.modifiers.new("Cut","BOOLEAN")
        m.operation=op
        m.solver='EXACT'
        m.object=t
        bake(o,m)
        bpy.data.objects.remove(t,do_unlink=True)
    return o

def cut(o,*tools):
    return combine(o,*tools,op='DIFFERENCE')

def build(part):
    z=54
    if part=='stand':
        base=combine(cyl(27,6,(0,0,3),2.3),box((18,16,13),(0,0,9),3.4),box((73,13,7),(0,0,16),3))
        for x in [-34,34]:
            combine(base,box((6.4,13.4,39),(x,0,35),2.3),cyl(6.7,6.4,(x,0,z),1.2,(0,pi/2,0)))
        return base
    if part=='head':
        def drum(r,h,y,b=0):
            return cyl(r,h,(0,y,z),b,(pi/2,0,0),80)
        ring=cut(drum(29,17,0,1.9),drum(24,23,0))
        for i in range(6):
            a=pi*(i+.07)/6
            combine(ring,box((50,2.4,1.7),(0,-6.1,z),0,(0,a,0)))
        combine(ring,drum(6.8,15,0,1.2),drum(7.6,2.6,-7.5,.55))
        for i in range(5):
            a=2*pi*i/5
            combine(ring,box((17,3.2,9),(12*cos(a),0,z-12*sin(a)),1.55,(.24,a,0)))
        return ring
    raise ValueError(part)
