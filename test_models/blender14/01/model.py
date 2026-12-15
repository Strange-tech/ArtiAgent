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
    if part=='flask':
        return lathe([(16,0),(18.4,.5),(20,1.8),(20.8,3.3),(21,5),(21,45),(20.8,47),(20,49),(18,51),(16,52.5),(16,55),(16.9,55.5),(17,56.5),(16,57),(16,61.6),(15.6,62),(12.4,62),(12,61.6),(12,51),(16,48),(17.6,46),(18,44),(18,5),(17,3.5),(16,3)])
    if part=='cap':
        lid=combine(cyl(16.8,7.4,(0,0,66.3),1.6),box((14,8,3.6),(0,-16.4,65.6),1.5))
        return cut(lid,cyl(11.6,6,(0,0,63),.7))
    raise ValueError(part)
