"""Host-side field measurements for isolated axial snap coupons.

Generate unfilled data sheets from a frozen reference, then compare force readings
with the unmodified design model. No observation changes a fabrication decision.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import mean, stdev

from ..physics.snap_beam import solve_beam

SLOTS = ("A1", "A2", "A3")
STEPS = (0.4, 0.8, 1.2, 1.6, 1.2, 0.8, 0.4)
OPS = {"05": ("insert",), "18": ("insert", "pull"),
       "25": ("insert", "squeeze", "tail_pull")}
BATCH = ("lot", "gauge", "test_date", "operator", "temperature_c",
         "speed_mm_min", "dwell_s", "matched_print_settings", "notes")


def template(reference, output):
    """Create a new directory. Never overwrite a previous test."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)

    def sheet(file, header, rows):
        with (output / file).open("x", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(header)
            for row in rows:
                w.writerow([*row, *([""] * (len(header) - len(row)))])

    (output / "reference.json").write_bytes(Path(reference).read_bytes())
    sheet("batch.csv", BATCH, [()])
    sheet("specimens.csv", ("slot", "specimen_id", "first_press", "thickness_mm", "width_mm",
                            "initial_mm", "immediate_mm", "after_60s_mm", "damage", "notes"),
          [(s,) for s in SLOTS])
    sheet("press.csv", ("slot", "phase", "target_mm", "actual_mm", "force_n"),
          [(s, "load" if i < 4 else "unload", d) for s in SLOTS for i, d in enumerate(STEPS)])
    sheet("pairs.csv", ("case", "operation", "pair_id", "completed", "peak_n", "notes"),
          [("P" + k, op) for k in OPS for op in OPS[k]])


def number(text, *, zero=False):
    x = float(text)
    if not math.isfinite(x) or x < 0 or (not zero and x == 0):
        raise ValueError("Expected finite values in mm, N, seconds or mm/min")
    return x


def reaction(beam, closure_mm):
    # One inline gauge sees the force on ONE tab. The closure spans BOTH tabs.
    sol = solve_beam(beam["length_mm"], beam["thickness_mm"], beam["width_mm"],
                     beam["young_mpa"], [(beam["press_station_mm"], closure_mm / 2)],
                     elements=beam["elements"])
    if sol["status"] != "solved":
        raise ValueError(sol["reason"])
    return sol["reaction_n"]


def fit(beam, specimen, data):
    """Use the first three loading points. Keep the peak and unloading independent."""
    if len(data) != len(STEPS):
        raise ValueError("Keep all seven rows per specimen, even if readings are blank")
    for i, row in enumerate(data):
        if row["phase"] != ("load" if i < 4 else "unload") or float(row["target_mm"]) != STEPS[i]:
            raise ValueError("Unexpected stroke sequence")
    result = {"slot": specimen["slot"], "specimen_id": specimen["specimen_id"]}
    if specimen["damage"] == "yes" or specimen["first_press"] == "no":
        return dict(result, status="excluded_damage_or_reuse")
    if not specimen["specimen_id"] or specimen["damage"] != "no" or specimen["first_press"] != "yes":
        return dict(result, status="pending_specimen")
    if not all(specimen[k] for k in ("width_mm", "thickness_mm", "initial_mm", "immediate_mm", "after_60s_mm")):
        return dict(result, status="pending_dimensions")
    initial = number(specimen["initial_mm"])
    result.update(residual_now_mm=initial-number(specimen["immediate_mm"]),
                  residual_60s_mm=initial-number(specimen["after_60s_mm"]))
    if not all(v["actual_mm"] and v["force_n"] for v in data):
        return dict(result, status="pending_force_curve")
    d = [number(v["actual_mm"]) for v in data]
    f = [number(v["force_n"], zero=True) for v in data]
    if not (d[0] < d[1] < d[2] < d[3] < initial and d[3] > d[4] > d[5] > d[6]):
        raise ValueError("Check the order and total closures")
    if not 0 < f[0] < f[1] < f[2] < f[3]:
        return dict(result, status="review_loading_curve")
    b = dict(beam, thickness_mm=number(specimen["thickness_mm"]), width_mm=number(specimen["width_mm"]))
    pred = [reaction(b, x) for x in d[:4]]
    # At prescribed displacement the reversible beam response is linear in E.
    scale = sum(x*y for x, y in zip(pred[:3], f[:3])) / sum(x*x for x in pred[:3])
    k = (f[2] - f[0]) / (d[2] - d[0])
    return dict(result, status="fit", secant_n_per_mm=k, apparent_E_mpa=b["young_mpa"] * scale,
                fit_span_mm=[d[0], d[2]], fit_rms_n=math.sqrt(mean(
                    (x * scale - y)**2 for x, y in zip(pred[:3], f[:3]))),
                held_out=dict(closure_mm=d[3], measured_n=f[3], reference_n=pred[3],
                              fitted_n=pred[3]*scale, error_n=pred[3]*scale-f[3]),
                unload=[dict(closure_mm=x, measured_n=y,
                             reversible_prediction_n=scale*reaction(b, x))
                        for x, y in zip(d[4:], f[4:])])


def analyze(folder):
    folder = Path(folder)
    hashes = {}

    def read(file):
        content = (folder / file).read_bytes()
        hashes[file] = hashlib.sha256(content).hexdigest()
        return content.decode("utf-8-sig")

    def rows(file):
        data = csv.DictReader(read(file).splitlines())
        return [{k: v.strip() for k, v in row.items()} for row in data]

    ref = json.loads(read("reference.json"))
    beam = ref["beam"]
    batch, = rows("batch.csv")
    specimens, press = rows("specimens.csv"), rows("press.csv")
    ids = [s["specimen_id"].casefold() for s in specimens if s["specimen_id"]]
    if (sorted(s["slot"] for s in specimens) != list(SLOTS) or len(ids) != len(set(ids))
            or any(row["slot"] not in SLOTS for row in press)):
        raise ValueError("Use three independent specimen slots with unique specimen IDs")
    fits = [fit(beam, s, [v for v in press if v["slot"] == s["slot"]]) for s in specimens]
    valid = [r for r in fits if r["status"] == "fit"]
    state = "pending"
    if batch["matched_print_settings"] == "no":
        state = "different_process"
    elif batch["matched_print_settings"] == "yes" and all(batch[k] for k in BATCH[:-1]):
        number(batch["speed_mm_min"])
        number(batch["dwell_s"], zero=True)
        if not math.isfinite(float(batch["temperature_c"])):
            raise ValueError("Invalid temperature")
        if len(valid) == len(SLOTS):
            state = "local_fit_only"
    summary = {}
    if state == "local_fit_only":
        for key in ("secant_n_per_mm", "apparent_E_mpa"):
            values = [v[key] for v in valid]
            summary[key] = {"mean": mean(values), "sample_sd": stdev(values)}
    paired = []
    raw_pairs = rows("pairs.csv")
    expected = [("P"+case, op) for case in OPS for op in OPS[case]]
    if [(r["case"], r["operation"]) for r in raw_pairs] != expected:
        raise ValueError("Keep the pair rows in template order")
    for row in raw_pairs:
        reference_n = ref["estimated_peaks_n"][row["case"][1:]][row["operation"]]
        if row["completed"] or row["peak_n"]:
            if not row["pair_id"] or row["completed"] not in ("yes", "no"):
                raise ValueError("A paired measurement needs a pair ID and completion record")
        out = dict(row, reference_n=reference_n)
        if row["peak_n"]:
            out["peak_n"] = number(row["peak_n"], zero=True)
            if row["completed"] == "yes":
                out["measured_minus_reference_n"] = out["peak_n"] - reference_n
        paired.append(out)
    return dict(status=state, batch=batch, source_sha256=hashes, samples=fits, fitted_count=len(valid),
                summary=summary, paired=paired,
                nominal_single_gauge_n=[reaction(beam, x) for x in STEPS[:4]],
                scope="Local paired-tab response only. No transfer to axial snap forces, other designs, "
                      "material strength, service load, wear, fatigue or print readiness.")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="command", required=True)
    create = sub.add_parser("template")
    create.add_argument("reference", type=Path)
    create.add_argument("output", type=Path)
    sub.add_parser("analyze").add_argument("folder", type=Path)
    args = p.parse_args()
    if args.command == "template":
        template(args.reference, args.output)
    else:
        print(json.dumps(analyze(args.folder), indent=2, allow_nan=False, ensure_ascii=False))


if __name__ == "__main__":
    main()

