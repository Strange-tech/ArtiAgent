"""Paired restricted sessions, one immutable SDK snapshot per study version."""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

ROOT = Path(__file__).resolve().parents[2]
OLD = ROOT / "outputs/ten-native-Dq74oGD0"
PROMPT = """Convert every virtual joint into actual, locally integrated all-plastic FDM parts in native Blender. Use asset(name) and keep the original bodies, proportions, features and silhouette. Work only inside the allowed boxes. No purchased hardware or hidden constraints. Prioritize valid connected geometry and full collision-free travel. Provide physical stops for both finite limits, as close as practicable without shortening travel. Also screen at 3 degrees or 0.5 mm extra per end. Continuous rotation needs no stops. Provide real capture and an honest installation sequence. Preserve good travel, assembly and appearance in revisions. Do not enlarge the model just to reduce wobble. No print-ready claims.

Submit a complete initial candidate promptly and call compile. Inspect both limits, appearance and assembly. Use the feedback to attempt a targeted revision if needed, compile and compare. You have at most FOUR draft builds and ONE final verify. Use history and select to restore a better earlier recipe when appropriate. Finish by calling verify on the selected recipe. Do not change the recipe after verify. Report briefly what changed, remaining failures and unknowns. Avoid lengthy exploration. No external calls or other tasks.
Object brief: """


def read(p):
    return json.loads(p.read_text())


def save(p, v):
    p.write_text(json.dumps(v, indent=2, ensure_ascii=False) + "\n")


def snapshot(folder):
    folder.mkdir(parents=True)
    for d in [
        "modeling",
        "synthesis",
        "verification",
        "generation",
        "skills",
    ]:
        shutil.copytree(
            ROOT / d, folder / d, ignore=shutil.ignore_patterns("__pycache__", "*.pyc")
        )
    shutil.copy2(ROOT / "main.py", folder / "main.py")
    vendor = ROOT / ".local-bin/mcp"
    if vendor.is_dir():
        local = folder / ".local-bin/mcp"
        if sys.platform == "win32":
            # A normal Windows account may not have the symlink privilege.
            shutil.copytree(vendor, local, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        else:
            local.parent.mkdir()
            local.symlink_to(vendor, target_is_directory=True)


def setup(study, case, arm):
    src = (OLD if int(case) <= 10 else study / "sources") / case
    brief = read(src / "brief.json")
    contract = read(OLD / (case if int(case) <= 10 else "03") / "contract.json")
    contract["edit_region"]["boxes_mm"] = brief["boxes_mm"]
    rules = {}
    for j in read(src / "spec.json")["joints"]:
        if j["type"] in ("revolute", "prismatic"):
            limits = (
                {"tolerance_deg": [3, 3]}
                if j["type"] == "revolute"
                else {"tolerance_mm": [0.5, 0.5]}
            )
            rules[j["name"]] = {"range": dict(mode="bounded", **limits)}
    contract.update(
        guidance=arm,
        compile_limit=4,
        independent_c2=dict(seeds=[19], budget=3500, attempts=90, overrides=rules),
    )
    return src / "virtual/prepared", contract, PROMPT + brief["task"]


def run(args, case):
    study = Path(args.study).resolve()
    sdk = study / "sdk" / args.version
    root = study / "runs" / args.version / case / args.arm
    source, contract, prompt = setup(study, case, args.arm)
    cmd = [sys.executable, "main.py"]
    if args.from_frozen:
        frozen = read(root / "frozen.json")
        if (
            read(root / "contract.json") != contract
            or (root / "prompt.txt").read_text() != prompt
        ):
            raise ValueError("Task changed since freeze")
        if (root / "session/audit.jsonl").exists() or (root / "result.json").exists():
            raise ValueError("Never repeat a generation session")
    else:
        root.mkdir(parents=True)
        save(root / "contract.json", contract)
        (root / "prompt.txt").write_text(prompt)
        frozen = json.loads(
            subprocess.check_output(
                cmd
                + [
                    "freeze",
                    root / "session",
                    "--source",
                    source,
                    "--contract",
                    root / "contract.json",
                ],
                cwd=sdk,
            )
        )
        save(root / "frozen.json", frozen)
    print(case, args.arm, "frozen", frozen["anchor"], flush=True)
    if args.freeze_only:
        return
    t = time.monotonic()
    with (
        (root / "result.json").open("x") as out,
        (root / "client.err").open("x") as err,
    ):
        proc = subprocess.run(
            cmd + ["generate", root / "session", frozen["anchor"], prompt],
            cwd=sdk,
            stdout=out,
            stderr=err,
            stdin=subprocess.DEVNULL,
        )
    result = read(root / "result.json") if (root / "result.json").stat().st_size else {}
    save(
        root / "done.json",
        dict(
            seconds=time.monotonic() - t,
            returncode=proc.returncode,
            exit_code=result.get("exit_code"),
            audited=bool(result.get("evidence")),
        ),
    )
    print(case, args.arm, read(root / "done.json"), flush=True)
    if not result.get("evidence"):
        raise RuntimeError(
            f"No audited client output for {case}. Inspect logs before continuing."
        )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("study")
    p.add_argument("version")
    p.add_argument("arm", choices=["guided", "c2_only", "snapshot"])
    p.add_argument("cases", nargs="*")
    p.add_argument("--workers", type=int, choices=[1, 2, 3], default=1)
    p.add_argument("--freeze-only", action="store_true")
    p.add_argument("--from-frozen", action="store_true")
    args = p.parse_args()
    if args.arm == "snapshot":
        snapshot(Path(args.study).resolve() / "sdk" / args.version)
    else:
        if not args.cases or not set(args.cases) <= set("03 05 06 11 12 13 14".split()):
            p.error("Choose the registered cases")
        for i in range(0, len(args.cases), args.workers):
            with ThreadPoolExecutor(args.workers) as pool:
                list(pool.map(lambda k: run(args, k), args.cases[i : i + args.workers]))
