"""Repack already rendered geometry into a fresh preview without invoking the model."""

import argparse
import json
import tempfile
from pathlib import Path

from .solids import load_volume
from .compiler import export_plates
from .manufacturing.route import print_units
from .manufacturing.plates import layout, orientations
from modeling.export import save


def repack(run, *, bed=None, automatic=False, provisional=False, output=None):
    run = Path(run).resolve()
    report = json.loads((run / "report.json").read_text())
    plan = json.loads((run / "plan.json").read_text())
    names = [row["part"] for row in report["renders"]]
    if not names or any(Path(n).name != n or n not in plan["parts"] for n in names):
        raise ValueError("Expected successfully rendered parts from this build")
    meshes = {n: load_volume(run / (n + ".stl"))[0] for n in names}
    if bed is not None:
        plan.update(bed_mm=list(bed), bed_provisional=provisional)
    elif provisional:
        plan["bed_provisional"] = True
    if automatic:
        plan["print_rotation_deg"] = {}
    original_plan = plan.copy()
    members = meshes
    meshes, plan = print_units(members, plan)
    names = list(meshes)
    plan["print_rotation_deg"] = orientations(meshes, plan, members=members)
    parent = Path(output).resolve() if output else run
    parent.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="layout-", dir=parent))
    plates, checks = export_plates(out, meshes, plan)
    placed = layout(
        plates, {n: load_volume(plates / (n + ".stl"))[0] for n in names}, plan
    )
    summary = {
        "source_run": str(run),
        "source_status": report["status"],
        "print_ready": False,
        "print_directory": str(plates),
        "checks": checks + [placed],
    }
    save(out / "report.json", summary)
    original_plan["print_rotation_deg"] = {
        member: angle for n, angle in plan["print_rotation_deg"].items()
        for member in plan.get("unit_members", {}).get(n, [n])
    }
    save(out / "plan.json", original_plan)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Existing runs/build-... directory")
    parser.add_argument("--bed", nargs=3, type=float, metavar=("X", "Y", "Z"))
    parser.add_argument(
        "--auto",
        action="store_true",
        help="Reconsider even explicitly specified orientations",
    )
    parser.add_argument(
        "--provisional",
        action="store_true",
        help="Treat the bed dimensions as assumptions",
    )
    parser.add_argument(
        "--output", type=Path, help="Parent directory for the new layout"
    )
    args = parser.parse_args()
    result = repack(
        args.run,
        bed=args.bed,
        automatic=args.auto,
        provisional=args.provisional,
        output=args.output,
    )
    print(result["print_directory"])
    print(json.dumps(result["checks"][-1], indent=2))
    return {"pass": 0, "unknown": 2, "fail": 1}[result["checks"][-1]["status"]]


if __name__ == "__main__":
    raise SystemExit(main())
