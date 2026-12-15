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
        # Low, rounded microphone stand and push-to-mute pad.
        a = union(cyl(0,0,-21,21,3.8),cyl(0,0,-17.9,16.2,3.2),
                  cyl(0,0,-13,5.5,7.3))
        return union(a,box(0,-10.3,-15.66,8.4,4,2.35,0.7))
    mic = union(cyl(0,0,13,5.1,7.1),box(0,0,32.5,22,17,34.5,7.45))
    for z in (26,30,34,38,42):
        mic = cut(mic,box(0,-8.35,z,13.4,3.7,1.8,0.72))
    return union(mic,cyl(0,-8.15,20.5,2.8,3.5,'Y'))

def build(part):
    return seal(body(part))
