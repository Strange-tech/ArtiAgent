"""Summarize paired designs without dropping rejected attempts or crediting unknowns."""

from collections import Counter
import csv, statistics, sys
from pathlib import Path
from examples.loop.study_results import NAMES, ARMS, save


def tests(row):
    ok = row["availability"] == "assessed"
    current = lambda name: ok and row[name] == "pass"
    full = current("coverage")
    bounded = row["mode"] == "bounded"
    body = all(current(x) for x in ("geometry", "interfaces", "preservation")) and full
    axial = full and (not bounded or current("nominal"))
    return dict(
        available=ok,
        geometry=current("geometry"),
        travel=full,
        basic=body,
        finite_stops=(axial if bounded else None),
        assembly=current("assembly"),
        basic_stops_assembly=body and axial and current("assembly"),
        range_pass=current("range"),
        range_fail=ok and row["range"] == "fail",
        wall=current("wall"),
    )


def summarize(rows, ids):
    data = {(x["case"], x["arm"], x["selection"]): x for x in rows}
    assert len(data) == len(rows)
    out = []
    for arm in ARMS:
        for stage in ("first", "selected"):
            sample = [data[k, arm, stage] for k in ids]
            checks = [tests(r) for r in sample]
            result = dict(
                group=" ".join(ids),
                arm=arm,
                selection=stage,
                n=len(sample),
                bounded=sum(x["mode"] == "bounded" for x in sample),
            )
            for name in checks[0]:
                result[name] = sum(x[name] is True for x in checks)
            paired = [
                k
                for k in ids
                if all(
                    data[k, a, stage]["geometry"] == "pass"
                    and data[k, a, stage]["silhouette_pct"]
                    for a in ARMS
                )
            ]
            result["appearance_pairs"] = " ".join(paired)
            for m in ["silhouette_pct", "worst_view_pct", "solid_xor_pct"]:
                result["paired_median_" + m] = (
                    statistics.median(float(data[k, arm, stage][m]) for k in paired)
                    if paired
                    else ""
                )
            out.append(result)
    return out


def run(root):
    folder = root / "runs/study1/held-out"
    with (folder / "comparison.csv").open() as f:
        rows = list(csv.DictReader(f))
    ids = list(NAMES)
    assert len(rows) == 28
    summary = [x for subset in (ids, ids[:3], ids[3:]) for x in summarize(rows, subset)]
    save(folder / "counts.csv", summary)
    for x in summary[:4]:
        print(x)
    lookup = {(r["case"], r["arm"], r["selection"]): r for r in rows}
    for k in ids:
        for a in ARMS:
            x, y = [tests(lookup[k, a, s]) for s in ["first", "selected"]]
            print(
                k,
                a,
                "gained",
                ",".join(n for n in x if y[n] and not x[n]),
                "lost",
                ",".join(n for n in x if x[n] and not y[n]),
            )
    for a in ARMS:
        print(
            a,
            Counter(
                r["range"] or "missing"
                for r in rows
                if r["selection"] == "selected" and r["arm"] == a
            ),
        )


if __name__ == "__main__":
    run(Path(sys.argv[1]))
