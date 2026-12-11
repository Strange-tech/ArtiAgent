"""Apply the same rest-view appearance measure to archived final designs."""

import csv, json, sys
from pathlib import Path
import numpy as np
from optimization.shape_preservation import global_change
from verification.solids import load_volume
from verification.independent import build_hashes


def read(path):
    return json.loads(path.read_text())


def collect(project, folder):
    old = project / "outputs/c2-range-20261211/strict"
    rows = []
    for item in read(old / "manifest.json"):
        b = Path(item["build"])
        method = ["Native", "Query", "Guided"][int(item["directory"][-1])]
        row = dict(
            case=item["case"],
            method=method,
            status="unknown",
            silhouette_pct=None,
            worst_view_pct=None,
            solid_xor_pct=None,
            reason="",
        )
        rows.append(row)
        if not b.is_dir():
            row["reason"] = "missing build"
            continue
        if build_hashes(b) != item["files"]:
            raise ValueError("Archived build changed")
        source = read(b / "source.json")
        checks = read(old / item["directory"] / "range.json")
        if checks["geometry"] != "pass" or checks["missing"] or checks["missing_links"]:
            row["reason"] = "incomplete or invalid geometry"
            continue
        m = {
            n: load_volume(b / (n + ".stl"))[0] for n in read(b / "plan.json")["parts"]
        }
        seed = project / "outputs/ten-native-Dq74oGD0" / item["case"] / "session/seed"
        if read(seed / "source.json")["joints"] != source["joints"]:
            raise ValueError("Different source")
        try:
            a = global_change(seed, m, source)
            for k in set(a) & set(row):
                row[k] = a[k]
        except (ValueError, RuntimeError) as ex:
            row["reason"] = str(ex)
        print(row, flush=True)
    with (folder / "archive-appearance.csv").open("w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    matched = [
        k
        for k in set(r["case"] for r in rows)
        if sum(r["case"] == k and r["status"] == "measured" for r in rows) == 3
    ]
    print("matched", sorted(matched))
    for m in ["Native", "Query", "Guided"]:
        print(
            m,
            np.median(
                [
                    [
                        r[k]
                        for k in ("silhouette_pct", "worst_view_pct", "solid_xor_pct")
                    ]
                    for r in rows
                    if r["method"] == m and r["case"] in matched
                ],
                axis=0,
            ),
        )


if __name__ == "__main__":
    collect(Path.cwd(), Path(sys.argv[1]))
