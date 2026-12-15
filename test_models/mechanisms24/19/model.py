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
    md.solver="MANIFOLD"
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

import bmesh
def seal(a):
    bpy.context.view_layer.update()
    bm=bmesh.new()
    bm.from_mesh(a.data)
    bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=0.00012)
    bmesh.ops.dissolve_degenerate(bm,edges=list(bm.edges),dist=0.000025)
    bmesh.ops.triangulate(bm,faces=list(bm.faces),ngon_method="BEAUTY")
    bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=0.00006)
    bm.normal_update()
    bm.to_mesh(a.data)
    a.data.update()
    bm.free()
    return a

def body(part):
    if part == "base":
        beam = box(13.25, .6, 0, 11.7, 5.45, 46, 1.1)
        jaw = box(24, 3.45, 20.4, 28.5, 12.5, 5.6, 1.15)
        toe = box(35.1, 5.6, 17.5, 6.1, 8.5, 2, .55)
        body = union(beam, jaw, toe)
        marks = [box(10.2 if i % 3 else 11.7, 3.39, 3*i, 3.4 if i % 3 else 6.4, .96, .68) for i in range(-5, 6)]
        return cut(body, *marks)
    jaw = box(15.6, 7.35, 0, 44.8, 5.1, 5.7, 1.15)
    face = box(35.1, 7.15, 3.3, 5.7, 5.7, 2.2, .55)
    grip = box(-.9, 8.1, 0, 12, 6, 11.5, 1.4)
    marks = [box(-1, 11.2, z, 8, 1.6, .9, .3) for z in (-2.7, 0, 2.7)]
    return cut(union(jaw, face, grip), *marks)

def build(part):
    return seal(body(part))
