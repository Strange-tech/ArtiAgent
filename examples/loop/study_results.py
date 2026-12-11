"""Audit finished pairs and keep all outcomes, including missing and failed trials."""

import argparse, csv, json, math
from pathlib import Path
from examples.loop.evaluate import assess, attempts, archived
from examples.loop.check_pairs import compare
from examples.loop.run import read
from generation.session import audit
from verification.independent import combine

ARMS = ("c2_only", "guided")
NAMES = {
    "03": "Fan",
    "05": "Stand",
    "06": "Drawer",
    "11": "Gauge",
    "12": "Card case",
    "13": "Slider",
    "14": "Spool",
}
CN = dict(
    zip(
        NAMES,
        [
            "俯仰风扇",
            "折叠支架",
            "抽屉",
            "刻度指针",
            "薄盖卡盒",
            "滑动标尺",
            "自由转轮",
        ],
    )
)


def save(path, rows):
    with path.open("w") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def events(d):
    p = d / "session/audit.jsonl"
    return [json.loads(x) for x in p.read_text().splitlines()] if p.exists() else []


def choices(d):
    e = events(d)
    r = read(d / "result.json") if (d / "result.json").stat().st_size else {}
    return {
        name: archived(d / "session", entry) if entry else None
        for name, entry, _ in attempts(e, r.get("evidence") or {}, audit(d / "session"))
    }


def stage(r, k):
    states = [x["status"] for x in r.get("checks", []) if x["stage"] == k]
    return combine(states) if states else "not_run"


def detail(base, k, arm):
    d = base / k / arm
    rows = assess((k, arm, d / "session", base / "held-out"))
    reports = choices(d)
    target = read(d / "session/seed/c2_contract.json")["targets"][0]
    assert len(rows) == 2
    mode = target["range"]["mode"]
    scale = 180 / math.pi if target["parameter_unit"] == "rad" else 1
    for row in rows:
        label = row["selection"]
        r = reports[label] or {}
        ran = row["availability"] == "assessed"
        motion = (
            read(base / "held-out" / k / arm / label / "summary.json")["joints"][0][
                "motion_range"
            ]
            if ran
            else {}
        )
        row.update(
            mode=mode,
            unit="deg" if scale != 1 else "mm",
            wall=stage(r, "wall_samples"),
            steps_passed=sum(
                x["stage"] == "assembly" and x["status"] == "pass"
                for x in r.get("checks", [])
            ),
            steps=sum(x["stage"] == "assembly" for x in r.get("checks", [])),
            complete_parts=len(r.get("appearance", {}).get("views", []))
            and len(read(Path(r["directory"]) / "plan.json")["parts"])
            or "",
            full_turn=motion.get("full_turn", ""),
        )
        for side in ("lower", "upper"):
            s = motion.get(side) or {}
            row[side + "_status"] = s.get("status", "")
            for key in ("clear_extra", "blocked_extra", "stop_extra"):
                val = s.get(key)
                row[side + "_" + key] = (
                    val * scale if val is not None and not s.get("unrestricted") else ""
                )
            esc = (motion.get("escape") or {}).get(side) or {}
            row[side + "_bypass"] = (
                esc["extra"] * scale if esc.get("extra") is not None else ""
            )
        row["basic"] = all(
            row[x] == "pass"
            for x in ("geometry", "coverage", "interfaces", "preservation")
        )
        row["axial_with_assembly"] = (
            row["basic"]
            and row["assembly"] == "pass"
            and (mode == "continuous" or row["nominal"] == "pass")
        )
    return rows


def log(d):
    e = events(d)
    done = read(d / "done.json")
    ops = [x["op"] for x in e]
    client = list((d / "session").glob("codex-*.run.json"))
    assert len(client) == 1
    stream = [
        json.loads(x)
        for x in next((d / "session").glob("codex-*.jsonl")).read_text().splitlines()
    ]
    usage = next(
        (
            x.get("usage", {})
            for x in reversed(stream)
            if x.get("type") == "turn.completed"
        ),
        {},
    )
    return dict(
        case=d.parent.name,
        arm=d.name,
        client=read(client[0])["client"],
        seconds=round(done["seconds"], 1),
        exit_code=done.get("exit_code"),
        audited=done["audited"],
        tool_calls=len(ops),
        rejected=sum("error" in x for x in e),
        builds=ops.count("compile"),
        verifies=ops.count("verify"),
        joint_analysis=ops.count("joint_analysis"),
        guided_responses=sum("refinement" in x.get("result", {}) for x in e),
        replay_advice=sum(
            len(x.get("result", {}).get("refinement", {}).get("prior_paths", []))
            for x in e
        ),
        input_tokens=usage.get("input_tokens"),
        cached_tokens=usage.get("cached_input_tokens"),
        output_tokens=usage.get("output_tokens"),
        operations=" ".join(x["op"] + ("!" if "error" in x else "") for x in e),
    )


def run(root, partial):
    base = root.resolve() / "runs/study1"
    out = base / "held-out"
    out.mkdir(exist_ok=True)
    compare(base)
    rows = []
    logs = []
    for k in NAMES:
        for arm in ARMS:
            d = base / k / arm
            if not (d / "done.json").exists():
                if partial:
                    continue
                raise ValueError("Unfinished " + str(d))
            logs.append(log(d))
            pair = detail(base, k, arm)
            save(out / (k + "-" + arm + ".csv"), pair)
            rows.extend(pair)
    if rows:
        save(out / "comparison.csv", rows)
        save(out / "sessions.csv", logs)
    print(len(logs), "sessions checked", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("--partial", action="store_true")
    a = p.parse_args()
    run(a.root, a.partial)
