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
    # A removable arm with its own ring foot. The second tube carries the shorter hook.
    if part == "base":
        tube = cyl(34, 0, 0, 3.95, 22, "X")
        bend = ball(44.8, 0, 0, 4.16)
        post = cyl(44.8, 0, -23, 4, 46)
        foot = cyl(44.8, 0, -47, 22, 3.6)
        flange = cone(44.8, 0, -43, 11.5, 5, 5.7)
        hook = cyl(44.8, 0, 5.9, 3.3, 12)
        knob = ball(44.8, 0, 12.25, 4.75)
        return union(tube, bend, post, foot, flange, hook, knob)
    tube = cyl(0, 33.6, 0, 3.85, 20, "Y")
    collar = cyl(0, 25.5, 0, 4.65, 2.3, "Y")
    bend = ball(0, 43.4, 0, 4.05)
    hook = cyl(0, 43.4, 5.7, 3.2, 11.6)
    knob = ball(0, 43.4, 12.1, 4.55)
    return union(tube, collar, bend, hook, knob)

def build(part):
    return seal(body(part))
