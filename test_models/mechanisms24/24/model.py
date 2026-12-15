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
        plate = box(0, 0, -5.7, 56, 40, 4.9, 2.1)
        pedestal = cyl(0, 0, -4.41, 15.2, 3.2)
        mount = union(plate, pedestal)
        for x in (-21.8, 21.8):
            for y in (-13.95, 13.95):
                mount = cut(mount, cyl(x, y, -5.7, 2.35, 9),
                            cyl(x, y, -3.3, 3.45, 2.75))
        return mount
    top = box(0, 0, 8.0, 33, 24, 3.95, 1.62)
    end = box(-14.25, 0, 11.32, 3.99, 21, 4.64, .87)
    back = box(-.4, 9.75, 11.35, 29.3, 3.94, 4.86, .87)
    stock = union(top, end, back)
    return cut(stock, box(10.3, -.7, 8, 4, 11, 9, 1.8),
               box(-6.6, -.7, 8, 4, 11, 9, 1.8))

def build(part):
    return body(part)
