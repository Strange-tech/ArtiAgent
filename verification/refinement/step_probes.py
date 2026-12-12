"""Section and appearance probes for an actual C2 witness, in shared world coordinates."""

import cadquery as cq
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from PIL import Image
import trimesh

from verification.step_motion import ZERO, move
from verification.views import project


def figure(rows, cols, size):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig = Figure(figsize=size, layout="constrained")
    FigureCanvasAgg(fig)
    return fig, fig.subplots(rows, cols, squeeze=False)


def witness_frames(feedback):
    contact = feedback['nominal']['contact']
    pair = contact['pairs'][-1]
    angle = contact['clear_sample_deg']
    for a,b in zip(feedback['witness']['path'],feedback['witness']['path'][1:]):
        if a[0] <= angle < b[0] and a[1:]==b[1:] and any(a[1:]):
            return pair, angle, a[1:], b[0]
    raise ValueError("No verified constant-offset opening across the nominal stop")


def planar_shape(shape, x, center, span):
    plane = cq.Face.makePlane(span,span,(x,*center),(1,0,0))
    return shape.intersect(plane)


def draw_section(ax, shape, center, color):
    from matplotlib.collections import PolyCollection
    for face in shape.Faces():
        vertices, triangles = face.tessellate(.002,.04)
        if not triangles:
            continue
        yz = np.array([p.toTuple()[1:] for p in vertices])-center
        ax.add_collection(PolyCollection(yz[np.array(triangles)],facecolor=color,
                                         edgecolor='face',linewidth=.18))


def probe_sections(source, candidate, feedback, output, title):
    pair, nominal, shift, end = witness_frames(feedback)
    i,j = pair['moving'],pair['fixed']
    center = np.array(pair['point_mm'][1:])
    x = (max(source.mb[i,0,0],source.fb[j,0,0])+min(source.mb[i,1,0],source.fb[j,1,0]))/2
    # Pick the tightest sampled clearance near the first stopped pose on the ORIGINAL path.
    upper = min(feedback['nominal']['cap_deg'],end)
    angles = np.linspace(nominal,upper,45)
    critical = min(angles, key=lambda q: source.at(i,q,tuple(shift)).distance(source.fixed[j]))
    radius = max(3.,np.ptp(source.fb[j],axis=0)[1]/2)
    fig,axes = figure(2 if candidate else 1,3,(10,5.0 if candidate else 2.8))
    records = []
    for row,scene in enumerate([source,candidate] if candidate else [source]):
        for col,(angle,offset) in enumerate(((nominal,ZERO),(nominal,shift),(critical,shift))):
            ax = axes[row,col]
            # Generous plane extents: distance uses the original section, not the visible crop.
            span=4*max(np.linalg.norm(scene.fb[j,1]-scene.fb[j,0]),np.linalg.norm(scene.mb[i,1]-scene.mb[i,0]))
            fixed = planar_shape(scene.fixed[j],x,center,span)
            moving = planar_shape(scene.at(i,angle,tuple(offset)),x,center,span)
            if not fixed.Faces() or not moving.Faces():
                raise ValueError("Section misses a named contact body")
            overlap = moving.intersect(fixed)
            area = overlap.Area()
            distance = BRepExtrema_DistShapeShape(moving.wrapped,fixed.wrapped)
            if not distance.IsDone():
                raise ValueError("Section distance unavailable")
            gap = float(distance.Value())
            nearest = [list(p.Coord()) for p in (distance.PointOnShape1(1),distance.PointOnShape2(1))]
            draw_section(ax,fixed,center,'#527d90')
            draw_section(ax,moving,center,'#eda548')
            if area>1e-7:
                draw_section(ax,overlap,center,'#b53438')
            else:
                pts=np.asarray(nearest)[:,1:]-center
                ax.plot(*pts.T,'-o',color='#8b2353',lw=1,ms=2.4)
            ax.set(xlim=(-1.3*radius,1.3*radius),ylim=(-.55*radius,.55*radius),aspect='equal')
            ax.set_xticks([]); ax.set_yticks([])
            ax.set_xlabel(f'Overlap {area:.2f} mm²' if area>1e-7 else f'Section gap {gap:.3f} mm')
            caption=('Nominal contact','Lifted at same angle','Tightest sampled passage')[col]
            ax.set_title(f'{caption}  ·  {angle:.2f}°',fontsize=10)
            if col==0: ax.set_ylabel('Candidate' if row else 'Source')
            records.append(dict(row=row,angle_deg=angle,offset_mm=offset,section_x_mm=x,
                                moving=i,fixed=j,gap_mm=gap,overlap_mm2=area,nearest_xyz_mm=nearest))
    fig.suptitle(title + '   /   Orange: lid tab    Blue: fixed stop    Red: attempted overlap',fontsize=11)
    fig.savefig(output,dpi=145)
    return records


def meshes(scene, angle):
    result=[]
    for shapes,color,moving in ((scene.fixed,(96,132,149),False),(scene.moving,(230,160,80),True)):
        for shape in shapes:
            if moving:
                shape=move(shape,scene.origin,angle)
            verts,faces=shape.copy(mesh=False).tessellate(.02,.11)
            result.append((trimesh.Trimesh([v.toTuple() for v in verts],faces,process=False),color))
    return result


def appearance_probes(source,candidate,angle,output):
    views=(('Front, closed',(0,1,.12),0),('Side, closed',(1,0,.12),0),
           ('Rear, open',(.8,-1.2,.8),angle))
    fig,axes=figure(2,3,(10,4.5))
    measured=[]
    for col,(name,eye,pose) in enumerate(views):
        direction=np.array(eye,dtype=float);direction/=np.linalg.norm(direction)
        right=np.cross([0,0,1],direction);right/=np.linalg.norm(right)
        frame=np.array([right,-np.cross(direction,right),direction])
        groups=[meshes(scene,pose) for scene in (source,candidate)]
        pts=np.vstack([mesh.vertices for group in groups for mesh,_ in group])@frame.T
        center=(pts.min(0)+pts.max(0))/2
        size=np.array([680,400])
        scale=.94*min(size/np.maximum(np.ptp(pts[:,:2],axis=0),.01))
        def projection(vertices):
            return (vertices@frame.T-center)*scale+[*size/2,0]
        images=[]
        for group in groups:
            im=Image.new('RGB',tuple(size),'white')
            project(im,group,projection)
            images.append(np.asarray(im))
        a,b=images
        mask=np.any(a!=255,axis=2); other=np.any(b!=255,axis=2)
        changed=np.abs(a.astype(int)-b.astype(int)).max(axis=2)>10
        overlay=.38*b+.62*255
        overlay[changed]=[218,104,57]
        overlay[mask^other]=[148,42,117]
        metrics=dict(view=name,pose_deg=pose,mm_per_pixel=1/scale,
                     outline_xor_pct=100*float((mask^other).sum())/mask.sum(),
                     visible_change_pct=100*float(changed.sum())/mask.sum())
        measured.append(metrics)
        axes[0,col].imshow(a);axes[0,col].set_title(name,fontsize=10)
        axes[1,col].imshow(overlay.astype(np.uint8))
        axes[1,col].set_title(f"Visible {metrics['visible_change_pct']:.3f}%   ·   Outline {metrics['outline_xor_pct']:.3f}%",fontsize=9)
        for ax in axes[:,col]:ax.axis('off')
    fig.suptitle('Original above   /   Revised below: orange = changed shading, purple = changed outline',fontsize=11)
    fig.savefig(output,dpi=140)
    return measured



def compare_stop_forms(source, feedback, designs, output):
    """Matched oblique views of a single contacted bar, without the occluding housing."""
    pair=feedback['nominal']['contact']['pairs'][-1]
    j=pair['fixed']
    center=source.fb[j].mean(axis=0)
    eye=np.array(pair['point_mm'])-center
    eye[0]=0.
    eye/=np.linalg.norm(eye)
    eye[0]=.62
    eye/=np.linalg.norm(eye)
    right=np.array([1.,0.,0.])-eye[0]*eye
    right/=np.linalg.norm(right)
    down=np.cross(right,eye)
    if down[2]>0:down*=-1
    frame=np.array([right,down,eye])
    scenes=[('Original',source),*designs]
    groups=[]
    for _,scene in scenes:
        vertices,faces=scene.fixed[j].copy(mesh=False).tessellate(.005,.045)
        mesh=trimesh.Trimesh([v.toTuple() for v in vertices],faces,process=False)
        groups.append(mesh)
    points=np.vstack([m.vertices for m in groups])@frame.T
    midpoint=(points.min(0)+points.max(0))/2
    size=np.array([525,245])
    scale=.85*min(size/np.maximum(np.ptp(points[:,:2],axis=0),.01))
    def projection(points):
        return (points@frame.T-midpoint)*scale+[*size/2,0]
    fig,axes=figure(1,len(scenes),(3.6*len(scenes),2.25))
    for ax,(label,scene),mesh in zip(axes[0],scenes,groups):
        im=Image.new('RGB',tuple(size),'white')
        project(im,[(mesh,(93,151,157))],projection)
        ax.imshow(im)
        ax.set_title(label,fontsize=12)
        ax.axis('off')
    fig.suptitle('Right-hand stop   /   same camera and scale, housing hidden',fontsize=10)
    fig.savefig(output,dpi=155)
