"""Independent finite motion search with held-out seeds, free hardware and replay.

The fixed-group and one-independent-connector trees share a search budget.
Each accepted result is replayed from rest. A voluntarily moved connector is
a geometric sensitivity experiment, never evidence of passive release.
"""
from collections import Counter
import math

import numpy as np

from .multi_paths import MultiScene
from .ns_edges import Segment, first_crossing, scale, serial, shortcut
from .ns_proposals import Policy, ZERO
from .objective import metric
from .paths import Exhausted, edge


def node(policy,state,path,error,anchor,last=None):
    n=dict(state=state,path=path,error=error,anchor=anchor,last=last,tries=0,
           q=error["shared_parameter"],score=error["lower_mm"])
    n["bin"]=policy.bin(n)
    return n


def anchors(c,scene,policy,stats):
    """Reuse host-checked full sweeps or build incremental prefixes both ways.

    Nominal prefixes are only exploration hints. Even a spurious nominal_clear
    cannot produce a reported violation without fresh replay from rest.
    """
    rest=scene.rest()
    roots=[node(policy,rest,[],metric(c,rest["child"]),0.)]
    lo,hi=c["required"]
    full=c.get("nominal_clear") is True and lo<=0<=hi
    follow=scene.connector in c["moving"]
    budget=scene.budget
    for end in (lo,hi):
        if not end:
            continue
        previous=roots[0]
        limit=min(budget,scene.calls+budget//9)
        for q in np.linspace(0.,end,6)[1:]:
            delta=float(q) if full else float(q)-previous["anchor"]
            s=edge(ZERO,delta*policy.z) if policy.slider else edge(delta*policy.z,ZERO)
            step={"child":s}
            if follow:
                step["connector"]=s
            parent=roots[0] if full else previous
            if not full:
                scene.budget=limit
                try:
                    if scene.check(parent["state"],step)["status"]!="clear":
                        break
                except Exhausted:
                    break
                finally:
                    scene.budget=budget
            state=scene.move(parent["state"],step)
            previous=node(policy,state,parent["path"]+[step],metric(c,state["child"]),float(q))
            roots.append(previous)
    stats["prefix_source"]="host_sweep_then_replay" if full else "incremental_sweep"
    stats["anchors"]=sorted(set(n["anchor"] for n in roots))
    return roots


def simplify(scene,path,max_trials=7):
    """Greedy verified shortcuts. Keep the identical terminal pose within roundoff."""
    states=[scene.rest()]
    for s in path:
        states.append(scene.move(states[-1],s))
    trials=0
    i=0
    while i+1<len(path) and trials<max_trials:
        for j in range(len(path),i+1,-1):
            s=shortcut(states[i],states[j],scene.p)
            if not s:
                continue
            trials+=1
            try:
                ok=scene.check(states[i],s)["status"]=="clear"
            except Exhausted:
                return path,trials
            if ok:
                path=path[:i]+[s]+path[j:]
                states=states[:i+1]+states[j:]
                break
            if trials>=max_trials:
                break
        i+=1
    return path,trials


def replay(c,scene,path):
    checked=scene.recheck(path)
    if checked["status"]=="clear":
        checked["error"]=metric(c,np.asarray(checked["pose"]["child"]))
    return checked


def exceeds_limit(c, deviation):
    limit = c["tolerance_mm"]
    return limit is not None and deviation > limit


def verify_best(c,scene,ranked,stats):
    """Only use independently replayable lower bounds, including after shortening."""
    original_calls=scene.calls
    scene.budget=original_calls+600
    failures=[]
    stats["replay_failures"]=failures
    for n in sorted(ranked,key=lambda n:-n["score"])[:6]:
        path=n["path"]
        short,trials=simplify(scene,path)
        for candidate in ([short,path] if len(short)<len(path) else [path]):
            check=replay(c,scene,candidate)
            if check["status"]!="clear":
                failures.append(check)
                continue
            error=check["error"]
            if (abs(error["lower_mm"]-n["score"])>2e-6 or
                    exceeds_limit(c,error["lower_mm"]) != exceeds_limit(c,n["score"])):
                failures.append(dict(status="unknown",reason="endpoint_mismatch"))
                continue
            crossing=None
            if exceeds_limit(c,error["lower_mm"]):
                crossing=first_crossing(c,scene,candidate)
            if crossing:
                hit=crossing["first_observed"]
                scene.budget=scene.calls+256
                try:
                    hit["contacts"]=scene.contacts({k:np.asarray(v) for k,v in hit["pose"].items()})[:8]
                except Exhausted:
                    hit["contacts"]=[]
            stats["postprocess_queries_excluding_replay"]=scene.calls-original_calls
            return dict(path=candidate,connector=scene.connector,pose=check["pose"],error=error,
                        replay=check,crossing=crossing,anchor=n["anchor"],
                        original_path=path,shortcut_trials=trials,
                        hardware_motion=any("connector" in s for s in candidate))
    stats["postprocess_queries_excluding_replay"]=scene.calls-original_calls
    return None


def empty(connector,reason):
    return dict(connector=connector,status="unknown",reason=reason,witness=None,
                lower_bound_mm=None,replay=dict(status="not_run"),
                stats=dict(attempts=0,distance_queries=0,anchors=[]))


def run_tree(meshes,c,connector,seed,budget,attempts):
    if not budget or not attempts:
        return empty(connector,"no_budget")
    scene=MultiScene(meshes,c["moving"],c["origin_mm"],budget,connector)
    if scene.issues:
        return dict(empty(connector,"invalid_rest"),rest_issues=scene.issues)
    policy=Policy(c,connector,np.random.default_rng(seed))
    stats=dict(attempts=0,first_observed_exceedance=None,
               metric_evaluations=0,max_unresolved_edge_gap_mm=0.)
    roots=anchors(c,scene,policy,stats)
    nodes=list(roots)
    ranked=[]
    counts=Counter()
    for i in range(attempts):
        parent=policy.choose(nodes,roots,i)
        try:
            contacts=scene.contacts(parent["state"])
        except Exhausted:
            break
        step,kind=policy.propose(parent,i,contacts)
        counts[kind]+=1
        stats["attempts"]+=1
        if all(np.linalg.norm(s["rotvec_rad"])+np.linalg.norm(s["shift_mm"])<1e-10
               for s in step.values()):
            continue
        scene.budget=min(budget,scene.calls+max(40,budget//12))
        try:
            ok=scene.check(parent["state"],step)["status"]=="clear"
        except Exhausted:
            counts["edge_cap"]+=1
            ok=False
        finally:
            scene.budget=budget
        if not ok:
            counts["unresolved"]+=1
            if kind!="backtrack" and policy.rng.random()<.55:
                policy.pending=(parent,step)
            continue
        counts["clear"]+=1
        seg=Segment(c,parent["state"]["child"],step)
        peak=seg.peak()
        stats["metric_evaluations"]+=peak["evaluations"]
        score=peak["error"]["lower_mm"]
        stats["max_unresolved_edge_gap_mm"]=max(stats["max_unresolved_edge_gap_mm"],
                                               peak["edge_upper_mm"]-score)
        if exceeds_limit(c,score) and stats["first_observed_exceedance"] is None:
            stats["first_observed_exceedance"]=dict(attempt=i+1,queries=scene.calls,
                                                      pending_replay=True)
        for t in sorted({1.,peak["t"]}-{0.}):
            state=scene.move(parent["state"],step,t)
            last=scale(step,t)
            n=node(policy,state,parent["path"]+[last],seg.at(t),parent["anchor"],last)
            nodes.append(n)
            ranked.append(n)
    stats.update(distance_queries=scene.calls,box_pair_checks=scene.box_pairs,
                 nodes=len(nodes),occupied_bins=len({n["bin"] for n in nodes}),
                 expansions_per_anchor={str(k):v for k,v in policy.tried.items()},
                 counts=dict(counts+policy.counts))
    witness=verify_best(c,scene,ranked,stats)
    if not witness:
        return dict(empty(connector,"no_replayed_extension"),stats=stats)
    lower=witness["error"]["lower_mm"]
    if c["tolerance_mm"] is None:
        status,reason="measured","replayed_deviation"
    elif exceeds_limit(c,lower):
        status,reason="fail","replayed_exceedance"
    else:
        status,reason="unknown","no_global_bound"
    return dict(connector=connector,status=status,reason=reason,
                witness=witness,lower_bound_mm=lower,replay=witness["replay"],stats=stats)


def allocation(total,n):
    if not n:
        return [total]
    reserve=total*2//5
    return [total-reserve]+[reserve//n+int(i<reserve%n) for i in range(n)]


def search(meshes,c,*,seed=0,budget=8000,attempts=180):
    """Numerical lower bounds. Search exhaustion cannot certify bounded motion."""
    if any(type(x)!=int or x<1 for x in (budget,attempts)) or type(seed)!=int or seed<0:
        raise ValueError("Invalid search limits")
    if c["tolerance_mm"] is not None and not 0<c["tolerance_mm"]<math.inf:
        raise ValueError("Invalid tolerance")
    if not 0<c.get("search_scale_mm",1.)<math.inf:
        raise ValueError("Invalid search scale")
    connectors=sorted(set(c.get("connectors",[])))
    n=len(connectors)
    scopes=[]
    split=max(n, int(bool(c.get("paired_budget"))))
    for i,(name,b,a) in enumerate(zip([None]+connectors,allocation(budget,split),allocation(attempts,split))):
        scope=run_tree(meshes,c,name,seed+i*104729,b,a)
        scope["allocation"]=dict(seed=seed+i*104729,budget=b,attempts=a)
        scopes.append(scope)
    best=max(scopes,key=lambda s:-1 if s["lower_bound_mm"] is None else s["lower_bound_mm"])
    fixed=scopes[0]
    stats=dict(distance_queries=sum(s["stats"]["distance_queries"] for s in scopes),
               attempts=sum(s["stats"]["attempts"] for s in scopes),
               budget_scope="Tree distance queries only. Nominal sweep, simplification, replay and contact annotation separate.")
    return dict(stage="independent_search",joint=c["joint"],seed=seed,budget=budget,
                status=best["status"],reason=best["reason"],lower_bound_mm=best["lower_bound_mm"],
                global_upper_mm=None,witness=best["witness"],replay=best["replay"],
                coverage=dict(status="not_run",anchor_parameters=fixed["stats"]["anchors"],
                              scope="Exploration prefixes only. Use separate prescribed sweep evidence."),
                stats=stats,fixed_group=fixed,scopes=scopes,
                scope="Geometric reachability only. Independent hardware may move deliberately. No operating cause inferred.")
