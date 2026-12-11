"""Search a swept edge for peak tracking error and bracket a first violation.

The distance to the ideal pose set is 1-Lipschitz in maximum material-point
displacement. These are numerical envelopes on one edge, never global proofs.
"""
import heapq

import numpy as np
from scipy.spatial.transform import Rotation

from .objective import metric
from .paths import edge, transform


def scale(step, t):
    return {k: edge(t*np.asarray(s["rotvec_rad"]), t*np.asarray(s["shift_mm"]))
            for k, s in step.items()}


def serial(state):
    return {k: np.asarray(t).tolist() for k,t in state.items()}


def shortcut(start, end, p):
    """A proposal only. Recheck the whole path before accepting it."""
    result = {}
    for k,a in start.items():
        b = end[k]
        w = Rotation.from_matrix(b[:3,:3] @ a[:3,:3].T).as_rotvec()
        v = b[:3,:3] @ p+b[:3,3]-(a[:3,:3] @ p+a[:3,3])
        if np.linalg.norm(w)+np.linalg.norm(v)>1e-12:
            result[k] = edge(w,v)
    return result


class Segment:
    def __init__(self,c,start,step):
        self.c, self.start, self.step = c,start,step.get("child")
        self.p = np.asarray(c["origin_mm"])
        self.values = {}
        self.speed = 0.
        if self.step is not None:
            w,v = (np.asarray(self.step[k]) for k in ("rotvec_rad","shift_mm"))
            offsets = (np.asarray(c["landmarks_mm"])-self.p) @ start[:3,:3].T
            self.speed = float(np.linalg.norm(v)+np.linalg.norm(np.cross(w,offsets),axis=1).max())

    def at(self,t):
        if t not in self.values:
            pose = self.start if self.step is None else transform(self.start,self.p,self.step,t)
            self.values[t] = metric(self.c,pose)
        return self.values[t]

    def upper(self,a,b):
        # Intersection of the two endpoint Lipschitz cones.
        return (self.at(a)["upper_mm"]+self.at(b)["upper_mm"]+self.speed*(b-a))/2

    def peak(self,cap=12,resolution=.015):
        """Best-first refinement, explicitly reporting any remaining gap."""
        self.at(0.)
        self.at(1.)
        self.at(.5)
        todo = [(-self.upper(a,b),a,b) for a,b in [(0.,.5),(.5,1.)]]
        heapq.heapify(todo)
        best = max(v["lower_mm"] for v in self.values.values())
        while len(self.values)<cap and -todo[0][0]>best+resolution:
            _,a,b = heapq.heappop(todo)
            t=(a+b)/2
            best=max(best,self.at(t)["lower_mm"])
            for i,j in [(a,t),(t,b)]:
                heapq.heappush(todo,(-self.upper(i,j),i,j))
        t = max(self.values,key=lambda x:(self.values[x]["lower_mm"],x))
        return dict(t=t,error=self.at(t),edge_upper_mm=max(best,-todo[0][0]),
                    evaluations=len(self.values))


def first_crossing(c,scene,path,cap=384):
    """Return a conservative bracket, even if earlier intervals remain unresolved."""
    tol=c["tolerance_mm"]
    state=scene.rest()
    safe=0.
    seen=None
    used=0
    for i,step in enumerate(path):
        seg=Segment(c,state["child"],step)
        seg.at(0.)
        seg.at(1.)
        todo=[(0.,1.,0)]
        while todo:
            a,b,depth=todo.pop()
            if seen and i+a>=seen["time"]:
                continue
            if seg.upper(a,b)<=tol:
                if safe==i+a:
                    safe=i+b
                continue
            for t in (a,b):
                err=seg.at(t)
                if err["lower_mm"]>tol and (not seen or i+t<seen["time"]):
                    seen=dict(time=i+t,segment=i,fraction=t,error=err,
                              pose=serial(scene.move(state,step,t)))
            if depth<17 and used+len(seg.values)<cap:
                mid=(a+b)/2
                seg.at(mid)
                todo.extend([(mid,b,depth+1),(a,mid,depth+1)])
        used+=len(seg.values)
        if seen:
            return dict(safe_until=safe,first_observed=seen,evaluations=used,
                        bracket_width=seen["time"]-safe,
                        time_unit="zero-based segment index + local fraction")
        state=scene.move(state,step)
    return None
