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
        m.solver='MANIFOLD'
        m.object=t
        bake(o,m)
        bpy.data.objects.remove(t,do_unlink=True)
    return o

def cut(o,*tools):
    return combine(o,*tools,op='DIFFERENCE')

def lathe(profile,n=64):
    verts=[(r*cos(2*pi*i/n),r*sin(2*pi*i/n),z) for r,z in profile for i in range(n)]
    faces=[tuple(reversed(range(n)))]
    for j in range(len(profile)-1):
        for i in range(n):
            a=j*n+i
            b=j*n+(i+1)%n
            faces.append((a,b,b+n,a+n))
    faces.append(tuple(range(len(verts)-n,len(verts))))
    m=bpy.data.meshes.new("Turned")
    m.from_pydata(verts,[],faces)
    m.update()
    o=bpy.data.objects.new("Turned",m)
    bpy.context.collection.objects.link(o)
    return o

def build(part):
    if part=='housing':
        housing=lathe([(27,0),(28.2,.3),(29.6,1.5),(30,3),(30,4.5),(29.2,5),(29.2,5.8),(30,6.3),(30,11),(29.6,12.6),(28.5,13.65),(27,14)])
        for i in range(24):
            a=2*pi*i/24+.013
            length=4.4 if i%3==0 else 2.4
            r=27-length/2
            combine(housing,box((length,1.25,1.1),(r*cos(a),r*sin(a),14.1),0,(0,0,a)))
        return housing
    if part=='dial':
        wheel=lathe([(19,14.6),(20.3,15),(21,16),(21,20),(20.7,21.2),(19.6,22),(18.8,22.2)])
        combine(wheel,box((10,37,11),(0,0,25),3.1))
        return cut(wheel,box((2,7,3),(0,11,30),.37))
    raise ValueError(part)
