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
        spine = box(0, -7.95, -2, 21.8, 6.8, 42, 1.25)
        deck = box(0, 14, -22.4, 37, 52, 6.3, 2.2)
        platform = cyl(0, 21, -18.9, 14.3, 1.55)
        return cut(union(spine, deck, platform), cyl(0, 21, -20, 8, 20))
    arm = box(0, 10.4, .25, 10, 10.8, 8.8, 1.65)
    grip = box(0, 7.9, .5, 21.7, 4.18, 9.6, 1.2)
    lens = cyl(0, 21, .7, 8.3, 17.5)
    collar = cyl(0, 21, 8.2, 9.5, 3.3)
    bezel = cone(0, 21, 10.7, 9.35, 7.8, 2.4)
    lower = cone(0, 21, -8.35, 6.8, 8.1, 2.35)
    barrel = union(arm, grip, lens, collar, bezel, lower)
    return cut(barrel, cyl(0, 21, 0, 5.5, 35))

def build(part):
    return body(part)
