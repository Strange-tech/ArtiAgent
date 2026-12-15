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


def build(part):
    if part=='palette':
        tray=bevel(prism(rounded(0,0,108,60,8),0,12.5),1.25,4)
        for x in (-37,-15,7):
            for y in (-10,10):
                well=bevel(prism(rounded(x,y,19,17.5,4.5),3,15),1.8)
                tray=boolean(tray,well)
        return tray
    if part=='lid':
        cap=bevel(prism(rounded(0,0,108,60,8),13.2,17.2),1.1,4)
        # Rounded finger depression and five sculpted grip grooves.
        thumb=bevel(prism(rounded(35,0,24,34,10),16.1,20),.95,4)
        cap=boolean(cap,thumb)
        for x in (29,32,35,38,41):
            length=17-.12*(x-35)**2
            cap=boolean(cap,prism(rounded(x,0,1.55,length,.74),15.25,18))
        # Water-drop mark and two ripples, engraved into the cover.
        drop=[(-13+8*cos(radians(a)),1+8*sin(radians(a))) for a in range(146,399,7)]
        drop.append((-13,16))
        cap=boolean(cap,prism(drop,16.3,19))
        for y,w in [(-10,29),(-14,17)]:
            cap=boolean(cap,prism(rounded(-13,y,w,1.6,.75),16.3,19))
        return cap
    raise ValueError(part)
