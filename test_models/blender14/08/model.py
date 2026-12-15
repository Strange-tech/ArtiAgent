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


def turned(profile):
    # Trace the outside counterclockwise in radius-height space.
    n = 80
    verts = [(r*cos(2*pi*i/n),r*sin(2*pi*i/n),z) for r,z in profile for i in range(n)]
    faces = [tuple(reversed(range(n)))]
    for row in range(len(profile)-1):
        for i in range(n):
            a = row*n+i
            b = row*n+(i+1)%n
            faces.append((a,b,b+n,a+n))
    top = (len(profile)-1)*n
    faces.append(tuple(range(top,top+n)))
    return solid('turned_shell',verts,faces)


def build(part):
    # Both mirror surfaces are integral recessed discs, surrounded by raised bezels.
    if part=='tray':
        return turned([(30,0),(31.4,.25),(32.6,.92),(33.52,2.05),(34,3.5),
            (34,4.1),(33.55,4.4),(33.55,5.1),(34,5.4),(34,6.65),
            (33.65,7),(30.2,7),(29.4,6.2),(29.4,5.55),(28.9,5.25),
            (28.3,5.25),(27.9,5.55)])
    if part=='cover':
        lid = turned([(32.5,7.8),(33.65,7.8),(34,8.15),(34,10.9),
            (33.78,12.1),(33.1,13.1),(32,13.85),(30.5,14.2),(27,14.2),
            (26.5,13.75),(25.8,13.75),(25.3,14.2)])
        # Front opening reveals a second mirror field seated behind its protective rim.
        seat = turned([(30.15,6),(30.15,7.85),(29.4,8.6),(29.4,9.35),
                       (28.9,9.65),(28.3,9.65),(27.9,9.35)])
        # Leave material for the bevel at the inner lip.
        lid = boolean(lid, seat)
        star = []
        for i in range(16):
            a = pi*i/8
            r = 5 if i%2 else (19 if i%4==0 else 12)
            star.append((r*cos(a),r*sin(a)))
        return boolean(lid,prism(star,13.3,16))
    raise ValueError(part)
