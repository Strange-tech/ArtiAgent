import bpy
from math import sin, cos, pi, radians


def solid(name, vertices, faces):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def active(obj):
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj


def boolean(obj, tool, op='DIFFERENCE'):
    active(obj)
    mod = obj.modifiers.new('cut', 'BOOLEAN')
    mod.operation = op
    mod.solver = 'EXACT'
    mod.object = tool
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(tool, do_unlink=True)
    return obj


def prism(points, low, high):
    n = len(points)
    verts = [(x, y, z) for z in (low, high) for x, y in points]
    faces = [tuple(reversed(range(n))), tuple(range(n, 2*n))]
    for i in range(n):
        j = (i+1) % n
        faces.append((i, j, j+n, i+n))
    return solid('prism', verts, faces)


def bevel(obj,width,segments=3):
    active(obj)
    m=obj.modifiers.new('soft_edges','BEVEL')
    m.width=width
    m.segments=segments
    m.limit_method='ANGLE'
    m.angle_limit=radians(28)
    bpy.ops.object.modifier_apply(modifier=m.name)
    return obj


def rounded(x,y,w,d,r):
    pts=[]
    for sx,sy,start in [(1,1,0),(-1,1,90),(-1,-1,180),(1,-1,270)]:
        for i in range(9):
            a=radians(start+90*i/8)
            pts.append((x+sx*(w/2-r)+r*cos(a),y+sy*(d/2-r)+r*sin(a)))
    return pts


def upright(obj,y,z):
    obj.rotation_euler.x=pi/2
    obj.location=(0,y,z)
    active(obj)
    bpy.ops.object.transform_apply(location=True,rotation=True,scale=True)
    return obj


def disc(r,lo,hi,x=0,y=0,n=72):
    return prism([(x+r*cos(2*pi*i/n),y+r*sin(2*pi*i/n)) for i in range(n)],lo,hi)


def build(part):
    if part=='stand':
        foot=bevel(prism(rounded(5,2,85,50,10),0,7),1.9,4)
        profile=[(-27,4),(18,4),(9,8),(7,12),(7,16),(9,24),(13,36),(13,43)]
        profile += [(13*cos(pi*i/32),43+13*sin(pi*i/32)) for i in range(1,33)]
        profile += [(-13,37),(-14,30),(-17,21),(-21,13)]
        brace=upright(bevel(prism(profile,-20.2,-10.2),1.5),0,0)
        return boolean(foot,brace,'UNION')
    if part=='spool':
        # Wide rims with a recessed tape bed. Curved slots follow the spool radius.
        disk=disc(26,-8,8)
        disk=boolean(disk,disc(31,-9,-6.1),'UNION')
        disk=boolean(disk,disc(31,6.1,9),'UNION')
        for k in range(6):
            angle=k*pi/3
            pts=[]
            for r,half,offset,step in [(23,21,7,1),(11.5,15,-3,-1)]:
                for j in range(11):
                    a=angle+radians(offset+step*half*(j/5-1))
                    pts.append((r*cos(a),r*sin(a)))
            disk=boolean(disk,prism(pts,-11,11))
        disk=bevel(disk,.55,2)
        # One raised finger pad makes the rotation readable.
        pad=bevel(disc(3.4,8.1,14,26.4,0,32),.8)
        return upright(boolean(disk,pad,'UNION'),0,43)
    raise ValueError(part)
