"""Two-stage screw lift, ideal bearing centres. Millimetres in the assembly frame."""
import bpy, math, bmesh
from math import cos, sin, pi, sqrt
L=76.
D=50.
H=sqrt(L*L-D*D)
Z=20.
X=32-D
T=40+2*H

def make(verts,faces):
    m=bpy.data.meshes.new('body')
    m.from_pydata(verts,[],faces)
    m.update()
    o=bpy.data.objects.new('body',m)
    bpy.context.collection.objects.link(o)
    return o

def loft(rows):
    n=len(rows[0])
    faces=[tuple(reversed(range(n))),tuple(range((len(rows)-1)*n,len(rows)*n))]
    for k in range(len(rows)-1):
        for a in range(n):
            i=k*n+a
            j=k*n+(a+1)%n
            faces.append((i,j,j+n,i+n))
    return make([v for row in rows for v in row],faces)

def plate(poly,l,r,axis='z'):
    if axis=='z':return loft([[(x,y,t) for x,y in poly] for t in (l,r)])
    if axis=='y':return loft([[(x,t,y) for x,y in poly[::-1]] for t in (l,r)])
    return loft([[(t,x,y) for x,y in poly] for t in (l,r)])

def roundbox(a,b,c,d,f,n=6):
    pts=[(b-f,d-f),(a+f,d-f),(a+f,c+f),(b-f,c+f)]
    return [(u+f*cos((j+i/n)*pi/2),v+f*sin((j+i/n)*pi/2)) for j,(u,v) in enumerate(pts) for i in range(n+1)]

def capsule(a,b,r,n=22):
    return [(x+r*cos(q),r*sin(q)) for x,p in [(b,-pi/2),(a,pi/2)] for q in [p+i*pi/n for i in range(n+1)]]

def op(a,b,kind='UNION'):
    bpy.context.view_layer.objects.active=a
    mod=a.modifiers.new('feature','BOOLEAN')
    mod.operation=kind
    mod.object=b
    mod.solver='MANIFOLD'
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(b,do_unlink=True)
    return a

def fillet(o,r):
    bpy.context.view_layer.objects.active=o
    m=o.modifiers.new('soften','BEVEL')
    m.limit_method='ANGLE'
    m.angle_limit=.64
    m.width=r
    m.segments=3
    bpy.ops.object.modifier_apply(modifier=m.name)
    return o

def turn(rows,n=64):
    return loft([[(x,r*cos(i*2*pi/n),Z+r*sin(i*2*pi/n)) for i in range(n)] for x,r in rows])

def build(part):
    if part in ('base','deck'):
        top=part=='deck'
        def z(t):return T-t if top else t
        a=fillet(plate(roundbox(-54,54,-54,54,5.5),min(z(0),z(9.3 if top else 7.6)),max(z(0),z(9.3 if top else 7.6))),2.2)
        for sign in (-1,1):
            y=sign*33
            for x0,x1 in [(-32,32)]:
                shape=[(x0-8.45,4.3),(x1+8.45,4.3)]
                shape+=[(x+8.45*cos(t),20+8.45*sin(t)) for x,p in [(x1,0),(x0,pi/2)] for t in [p+i*pi/32 for i in range(17)]]
                if top:shape=[(x,z(v)) for x,v in shape[::-1]]
                op(a,fillet(plate(shape,y-2.5,y+2.5,'y'),.78))
            if not top:
                for x in (-32,32):
                    foot=fillet(plate(roundbox(x-7.3,x+7.3,30.95,47.75,6.2) if sign==1 else roundbox(x-7.3,x+7.3,-47.75,-30.95,6.2),6,14),.86)
                    op(a,foot)
                    fy=sign*41.4
                    def disc(r,l,h):
                        return plate([(x+r*cos(i*pi/24),fy+r*sin(i*pi/24)) for i in range(48)],l,h)
                    op(a,disc(5,12.7,16.0),'DIFFERENCE')
                    op(a,fillet(disc(4.39,12,14.45),.34))
                    op(a,plate(roundbox(x-3.55,x+3.55,fy-.8,fy+.8,.58),13.43,15.1),'DIFFERENCE')
        if not top:
            pedestal=plate(roundbox(42.8,53,-17.8,17.8,1.5),4,19.75)
            op(a,fillet(pedestal,.42))
            op(a,turn([(42,6.76),(54,6.76)]),'DIFFERENCE')
        return a
    if part=='carriage':
        b=fillet(plate(roundbox(-26.5,-9.5,-19.05,19.05,1.1),10.5,29.5),.82)
        return op(b,turn([(-28,4.95),(-8,4.95)]),'DIFFERENCE')
    if part=='spindle':
        n=84
        rows=[]
        for x,r,w in [(-45,3.9,0),(-44.4,4.4,0),(39.2,4.4,0),(39.2,7.9,0),(39.65,8.35,0),(41.94,8.35,0),(42.34,7.95,0),(42.34,6.3,0),(53.46,6.3,0),(53.46,12.9,1),(53.86,13.45,1),(54.55,13.85,1),(65.3,13.85,1),(65.99,13.45,1),(66.39,12.9,1)]:
            row=[]
            for i in range(n):
                ang=2*pi*i/n
                rad=r-w*[0,.16,2.87,3.26,2.87,.16][i%6]
                row.append((x,rad*cos(ang),Z+rad*sin(ang)))
            rows.append(row)
        return loft(rows)
    rise=part.startswith('rise')
    tier=1 if '2_' in part else 0
    y=(22 if rise else 27.5)*(-1 if part.endswith('front') else 1)
    c,s=D/L,(H if rise else -H)/L
    def profile(a,b,r,k):
        poly=[(X+c*u-s*v,Z+H*(tier+(0 if rise else 1))+s*u+c*v) for u,v in capsule(a,b,r)]
        return plate(poly,y-2.5-k,y+2.5+k,'y')
    arm=profile(0,76,7.45,0)
    for t in (0,38):
        for raw in [[(8.6,-4.45),(21.15,-4.45),(8.6,4.45)],[(29.4,4.45),(16.85,4.45),(29.4,-4.45)]]:
            scaled=[]
            for i,(u,v) in enumerate(raw):
                for j in range(5):
                    a=j/4
                    p,q=raw[(i-1)%3]
                    g,h=raw[(i+1)%3]
                    du=(1-a)**2*(p-u)*.14+a*a*(g-u)*.14
                    dv=(1-a)**2*(q-v)*.14+a*a*(h-v)*.14
                    scaled.append((u+du+t,v+dv))
            shape=[(X+c*u-s*v,Z+H*(tier+(0 if rise else 1))+s*u+c*v) for u,v in scaled]
            op(arm,plate(shape,y-4,y+4,'y'),'DIFFERENCE')
    return fillet(arm,.32)
