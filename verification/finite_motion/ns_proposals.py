"""Proposal heuristics. A projected twist is never used as collision evidence."""
from collections import Counter

import numpy as np

from .paths import edge
from .ns_edges import scale

ZERO=np.zeros(3)


def direction(v):
    return v/max(1e-12,np.linalg.norm(v))


def project(state,step,contacts,p,lever):
    """Clip a proposed twist against simultaneous linearized contact halfspaces.

    For gap normal n pointing from B to A, enforce
        n . (v_A + w_A x r_A - v_B - w_B x r_B) >= -0.8 gap.
    Keep a small reserve for curvature. Alternating projections are a heuristic.
    Rotations are normalized by the lever arm to balance translation and tilt.
    """
    keys=list(step)
    if not keys:
        return step,0
    u=np.concatenate([np.r_[step[k]["shift_mm"],lever*np.asarray(step[k]["rotvec_rad"])]
                      for k in keys])
    rows=[]
    for near in contacts:
        if not all(key in near for key in ("normal","moving_mm","fixed_mm","groups")):
            continue
        n=np.asarray(near["normal"])
        row=np.zeros_like(u)
        for k,point,sign in zip(near["groups"],("moving_mm","fixed_mm"),(1,-1)):
            if k not in keys:
                continue
            T=state[k]
            arm=np.asarray(near[point])-(T[:3,:3]@p+T[:3,3])
            i=keys.index(k)*6
            row[i:i+6]+=sign*np.r_[n,np.cross(arm,n)/lever]
        norm2=float(row@row)
        if norm2>1e-14:
            rows.append((row,-.8*max(0.,near["gap_mm"]),norm2))
    for _ in range(12):
        worst=0.
        for row,limit,norm2 in rows:
            correction=limit-float(row@u)
            if correction>0:
                u+=row*(correction/norm2)
                worst=max(worst,correction)
        if worst<1e-6:
            break
    return {k:edge(u[i+3:i+6]/lever,u[i:i+3])
            for i,k in zip(range(0,len(u),6),keys)},len(rows)


class Policy:
    """Balance high error, under-visited operating poses and mobile hardware."""
    def __init__(self,c,connector,rng):
        self.rng=rng
        self.p=np.asarray(c["origin_mm"])
        self.z=z=direction(np.asarray(c["axis"]))
        x=direction(np.cross(z,np.eye(3)[np.argmin(abs(z))]))
        self.axes=(x,np.cross(z,x),z)
        # This length controls proposals and binning only. Older frozen inputs
        # used their tolerance as a step size and retain that sampling schedule.
        self.scale_mm=c.get("search_scale_mm", c.get("tolerance_mm") or 1.0)
        self.lever=max(1.,float(np.linalg.norm(np.asarray(c["landmarks_mm"])-self.p,axis=1).max()))
        self.angle=min(.2,1.4*self.scale_mm/self.lever)
        self.slider=c["type"]=="prismatic"
        self.connector=connector
        self.visits=Counter()
        self.counts=Counter()
        self.tried=Counter()
        self.pending=None

    def bin(self,node):
        """Coarse projection of operating position, drift, and hardware displacement."""
        q=node["q"]
        cell=round(q/max(1e-6,self.scale_mm if self.slider else .18))
        extra=0
        if self.connector:
            T=node["state"]["connector"]
            v=T[:3,:3]@self.p+T[:3,3]-self.p
            extra=int(np.clip(np.round(v@self.z/self.scale_mm),-5,5))
        return cell,min(6,int(3*node["score"]/self.scale_mm)),extra

    def choose(self,nodes,roots,i):
        rng=self.rng
        if self.pending is not None:
            return self.pending[0]
        if i<min(6,len(roots)):
            return roots[i]
        u=rng.random()
        if u<.32:
            return max(nodes,key=lambda n:n["score"]/(1+.025*n["tries"]))
        if u<.47:
            return roots[int(rng.integers(len(roots)))]
        if self.connector and u<.64:
            # Prefer already displaced hardware before trying a coupled move.
            def offset(n):
                T=n["state"]["connector"]
                return np.linalg.norm(T[:3,:3]@self.p+T[:3,3]-self.p)/(1+.1*n["tries"])
            return max(nodes,key=offset)
        return min(nodes,key=lambda n:self.visits[n["bin"]]+.5*n["tries"]+rng.random())

    def propose(self,node,i,contacts):
        rng=self.rng
        self.visits[node["bin"]]+=1
        node["tries"]+=1
        self.tried[node["anchor"]]+=1
        basis=self.axes
        t=self.scale_mm
        mag=float(rng.choice([.18,.4,.8,1.,1.45]))
        if self.pending is not None:
            _,step=self.pending
            self.pending=None
            return scale(step,.37),"backtrack"
        if self.connector and i%6 in (0,1):
            # Moving hardware deliberately only establishes geometric possibility.
            sign=1 if (i//6+i)%2 else -1
            step={"connector":edge(ZERO,self.z*sign*t*rng.choice([.2,.7,1.5]))}
            kind="hardware"
        elif i<12:
            axis=basis[(i//2)%3]*(1 if i%2 else -1)
            if i<6 and (self.slider or i<4):
                step={"child":edge(axis*self.angle,ZERO)}
            else:
                step={"child":edge(ZERO,axis*t*1.25)}
            kind="probe"
        elif node["last"] and rng.random()<.24:
            step=scale(node["last"],mag)
            kind="continue"
        else:
            w=direction(rng.normal(size=3))*self.angle*mag
            v=direction(rng.normal(size=3))*t*mag*rng.choice([0.,.1,.4,1.])
            if rng.random()<.15:
                w=ZERO
            if node["score"]>.01 and rng.random()<.45:
                # Ascend the current worst material residual locally.
                err=node["error"]
                point=np.asarray(err["actual_mm"])
                n=direction(point-np.asarray(err["ideal_mm"]))
                T=node["state"]["child"]
                r=point-(T[:3,:3]@self.p+T[:3,3])
                w=.55*w+.8*direction(np.cross(r,n))*self.angle*mag
                v=.35*v+.18*n*t*mag
            step={"child":edge(w,v)}
            kind="explore"
        if self.connector and "child" in step and (i%4==2 or rng.random()<.26):
            s=step["child"]
            step["connector"]=edge(np.asarray(s["rotvec_rad"])*rng.uniform(0.,1.),
                                   np.asarray(s["shift_mm"])*rng.uniform(0.,1.)+
                                   self.z*rng.normal()*.15*t)
            kind="coupled"
        if contacts and (i<6 or rng.random()<.8):
            projected,n=project(node["state"],step,contacts,self.p,self.lever)
            if n:
                self.counts["projected"]+=1
                self.counts["max_simultaneous_planes"]=max(n,self.counts["max_simultaneous_planes"])
                step=projected
        return step,kind
