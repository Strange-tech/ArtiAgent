import bpy, math
from math import *
from mathutils import Matrix, Vector
def apply(a,md):
    bpy.context.view_layer.objects.active=a
    bpy.ops.object.modifier_apply(modifier=md.name)
    bpy.context.view_layer.update()
    return a
def box(x,y,z,dx,dy,dz,r=0):
    bpy.ops.mesh.primitive_cube_add(size=1,location=(x,y,z))
    a=bpy.context.object
    a.data.transform(Matrix.Diagonal((dx,dy,dz,1)))
    if r:
        md=a.modifiers.new('fillet','BEVEL')
        md.width=min(r,0.499*min(dx,dy,dz))
        md.segments=5
        apply(a,md)
    return a
def cone(x,y,z,r1,r2,h,axis='Z',n=64):
    bpy.ops.mesh.primitive_cone_add(vertices=n,radius1=r1,radius2=r2,depth=h,location=(x,y,z))
    a=bpy.context.object
    if axis=='X':a.data.transform(Matrix.Rotation(pi/2,4,'Y'))
    if axis=='Y':a.data.transform(Matrix.Rotation(-pi/2,4,'X'))
    return a
def cyl(x,y,z,r,h,axis='Z',n=64):
    return cone(x,y,z,r,r,h,axis,n)
def ball(x,y,z,r):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=48,ring_count=24,radius=r,location=(x,y,z))
    return bpy.context.object
def combine(a,b,op):
    bpy.context.view_layer.update()
    md=a.modifiers.new('join_stock','BOOLEAN')
    md.operation=op
    md.solver='EXACT'
    md.object=b
    apply(a,md)
    bpy.data.objects.remove(b,do_unlink=True)
    return a
def union(a,b,*others):
    for b0 in (b,)+others:combine(a,b0,'UNION')
    return a
def cut(a,b,*others):
    for b0 in (b,)+others:combine(a,b0,'DIFFERENCE')
    return a
def rot(a,axis,deg,pivot=(0,0,0)):
    bpy.context.view_layer.update()
    M=Matrix.Translation(Vector(pivot))
    a.matrix_world=M@Matrix.Rotation(radians(deg),4,axis)@M.inverted()@a.matrix_world
    bpy.context.view_layer.update()
    return a
def move(a,x,y,z):
    a.location+=Vector((x,y,z))
    bpy.context.view_layer.update()
    return a

def body(part):
    if part == "base":
        tower = cone(0, 0, -14.7, 11, 6.13, 21.8)
        plate = cyl(0, 0, -26, 19.3, 3.4)
        cuff = cyl(0, 0, -5.4, 7.8, 2.9)
        stock = union(tower, plate, cuff)
        return cut(stock, cyl(0, 0, -12, 4.3, 23.6))
    hub = cyl(0, 0, 17.6, 4.2, 11.75)
    dome = ball(0, 0, 24.2, 4.4)
    beam = box(0, 0, 18.2, 56.4, 3.75, 3.85, 1.15)
    fin = box(-25.7, 0, 18.2, 14.6, 3.12, 12.4, 1.3)
    pointer = cone(28.5, 0, 18.2, 5.75, .85, 12.6, 'X')
    vane = union(hub, dome, beam, fin, pointer)
    return cut(vane, cyl(-25.8, 0, 18.2, 2.92, 9, 'Y'))

def build(part):
    return body(part)
