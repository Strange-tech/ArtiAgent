"""Adaptive diagnostics. Local resets never count as end-to-end cycles."""
import json
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from modeling.export import save

from .critical import schedule
from .free import describe, run_worker
from .local_geometry import check_start
from .local_readout import measure


def _read(source, group, spec, result):
    window, = spec["local_trials"]
    trial, = result["trials"]
    metrics = measure(source, group, spec, window, trial)
    return dict(metrics, id=window["id"], joint=window["joint"],
                events=window["events"], engine=result.get("engine"),
                free_dofs=result.get("free_dofs"), evidence=window["id"]+"/trials.json",
                termination=trial.get("termination"), peak_load=trial.get("peak_load"),
                load_unit=trial.get("load_unit"), wall_s=trial["integration"]["wall_s"],
                elapsed_s=trial["trace"][-1]["t"] if trial.get("trace") else None)


def replay(directory):
    """Recompute observations from the saved frames without launching MuJoCo."""
    directory = Path(directory)
    read = lambda name: json.loads((directory / name).read_text())
    spec = read("inputs.json")
    protocol = json.loads((directory.parent / "protocol.json").read_text())
    window, = spec["local_trials"]
    group = next((g for g in protocol["groups"] if g["driver"] == window["joint"]), None)
    return _read(protocol["source"], group, spec, read("trials.json"))


def adaptive_screen(meshes, plan, source, out, *, mechanisms=(), fine=False, plan_only=False):
    spec, samples = describe(meshes, plan, source, fine)
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    save(out / "protocol.json", dict(source=source, groups=mechanisms))
    selection = schedule(meshes, plan, source, spec, mechanisms)
    save(out / "selection.json", selection)
    result = dict(status="planned", protocol="adaptive", full_stroke="unverified",
                  cycles_completed=0, selection=selection, observations=[],
                  reason="Independent starts do not demonstrate a continuous traversal",
                  scope="Independent local starts. No continuous path, full cycle or stop certificate.")
    if plan_only:
        if not selection["windows"] or selection["unresolved"]:
            result.update(status="unknown", reason="Incomplete selection. See unresolved axes or proximity data.")
        return result
    timeout = int(os.getenv("ARTIAGENT_DRIVE_TIMEOUT_S", "900"))
    if timeout < 1:
        raise ValueError("ARTIAGENT_DRIVE_TIMEOUT_S must be positive")
    groups = {m["driver"]: m for m in mechanisms}
    entries = selection["windows"]
    spec.update(drive_targets=[r["joint"] for r in selection["drivers"]],
                drive_limits={n:g["drive_limits"] for n,g in groups.items() if g.get("drive_limits")},
                cycles=1, bidirectional=False, drive_past_s=0.)
    # Allocate a common total compute budget by nominal travel plus settling,
    # including every selected case. A slow window cannot consume a sibling's budget.
    cost = sum(.24+w["nominal_drive_s"] for w in entries)
    result["compute_budget_s"] = timeout

    def probe(w):
        start = check_start(meshes, plan, source, w["coordinates"])
        frame = start.pop("poses")
        base = dict(id=w["id"], joint=w["joint"], events=w["events"], initial_geometry=start)
        if start["status"] != "clear" or not start["min_gap_mm"]:
            return dict(base, status="unknown", reason="Local initial fit unresolved or blocked")
        budget = timeout*(.24+w["nominal_drive_s"])/cost
        local = dict(w, poses=frame, min_initial_gap_mm=start["min_gap_mm"], timeout_s=.90*budget)
        inputs = dict(spec, local_trials=[local])
        if start["min_gap_mm"] < .05 and spec["min_initial_gap_mm"] >= .05:
            inputs["dt_s"] *= .5
        folder = out / w["id"]
        try:
            raw = run_worker(folder, inputs, samples, budget)
            obs = _read(source, groups.get(w["joint"]), inputs, raw)
            save(folder / "measurement.json", obs)
            return {**base, **obs}
        except (ValueError, RuntimeError, OSError, TypeError, KeyError, IndexError) as exc:
            return dict(base, status="unknown", reason=str(exc), timeout_s=budget)

    # Distinct processes and output directories isolate free-body initial states.
    with ThreadPoolExecutor(max_workers=2) as pool:
        for row in pool.map(probe, entries):
            result["observations"].append(row)
            save(out / "observations.json", result["observations"])
    rows = result["observations"]
    result["status"] = ("sampled" if rows and not selection["unresolved"]
                        and all(r["status"] == "sampled" for r in rows)
                        else "partial" if any(r.get("legs") for r in rows) else "unknown")
    save(out / "report.json", result)
    return result


def gravity_control(directory, out):
    """Repeat a driven window without input at the same dt and observation times."""
    import numpy as np
    from ..mechanism_trace import _poses, _coordinate

    directory, out = Path(directory), Path(out)
    spec = json.loads((directory / "inputs.json").read_text())
    driven, = json.loads((directory / "trials.json").read_text())["trials"]
    window, = spec["local_trials"]
    audited = replay(directory)
    if not audited.get("legs") or not driven["drive_started"]:
        raise ValueError("Matching requires a measured drive with auditable legs")
    times = [driven["drive_start_s"], *[leg["time_s"] for leg in audited["legs"]]]
    spec["dt_s"] = driven["integration"]["dt_s"]
    window["control_times_s"] = times
    with np.load(directory / "mesh_samples.npz", allow_pickle=False) as arrays:
        result = run_worker(out, spec, dict(arrays), window["timeout_s"] / .9)
    control, = result["trials"]
    data = dict(status="unknown", source=str(directory.resolve()), times_s=times,
                effort=control["peak_load"], dt_s=spec["dt_s"],
                scope="Matched time samples only. No assumption of linear superposition.")
    if control["outcome"] != "control" or control["peak_load"] or control["drive_started"]:
        data["reason"] = control.get("reason") or "Invalid passive control"
    else:
        positions = {f["t"]:i for i,f in enumerate(control["trace"])}
        index = [positions[t] for t in times]
        pose0 = control["trace"][index[0]]["poses"]
        pose1 = driven["trace"][audited["baseline_frame"]]["poses"]
        if any(not np.allclose(pose0[n], pose1[n], rtol=0., atol=1.e-7) for n in pose1):
            raise ValueError("Passive and driven trials differed before effort began")
        data.update(status="measured", joints={})
        for j in spec["targets"]:
            name = j["name"]
            if name not in audited["joints"]:
                continue
            series = _coordinate(j, _poses(control["trace"], j["parent"]),
                                 _poses(control["trace"], j["child"]))
            delta = np.diff(series[index])
            data["joints"][name] = dict(unit=audited["joints"][name]["unit"],
                control_changes=delta.tolist(),
                driven_changes=[leg["joints"][name]["observed_change"] for leg in audited["legs"]])
    save(out / "comparison.json", data)
    return data
