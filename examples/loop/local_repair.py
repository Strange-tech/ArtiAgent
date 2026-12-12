"""Offline development test. Reuse an archived C1 recipe, never label this fresh generation."""

import sys
from pathlib import Path
from generation.session import init, call, EDITABLE, work, read, review
from modeling.export import save
from examples.loop.run import setup, ROOT
from verification.refinement.priority import decision, travel
from verification.refinement.guidance import history


def run(study, version, case):
    src, contract, _ = setup(study, case, "guided")
    root = study / "offline" / version / case
    prev = ROOT / "outputs/c1-rerun-ihFp3NaC" / case / "session"
    w = work(prev)
    frozen = init(root, src, contract)
    save(root / "frozen.json", frozen)

    def do(op, **args):
        result = call(root, frozen["anchor"], op, args)["result"]
        print(case, op, str(result.get("travel", result))[:360], flush=True)
        return result

    do("inputs")
    do(
        "submit",
        design=(w / "design.py").read_text(),
        plan={k: v for k, v in read(w / "plan.json").items() if k in EDITABLE},
    )
    do("compile")
    chosen, base = list(history(root))[-1]
    trials = []
    for name, row in travel(base).items():
        j = next(x for x in read(src / "source.json")["joints"] if x["name"] == name)
        target = j["parent"]
        for side in ("lower", "upper"):
            if (row.get(side) or {}).get("status") != "fail":
                continue
            args = dict(joint=name, side=side, target=target)
            proposals = do("stop_candidates", **args)
            paired = False
            if proposals["proposals"]:
                do("apply_stop", **args)
            elif j["type"] == "revolute":
                args = dict(joint=name, parent=j["parent"], child=j["child"])
                if not do("sector_candidates", **args)["proposals"]:
                    continue
                do("apply_sector", **args)
                paired = True
            else:
                continue
            do("compile")
            token, new = list(history(root))[-1]
            choice = decision(base, new)
            trials.append(dict(side=side, choice=choice, snapshot=token))
            if choice["choice"] == "advance":
                chosen, base = token, new
            else:
                do("select", snapshot=chosen)
                # Restored recipes need compilation before any further geometry query.
                if (
                    not paired
                    and side == "lower"
                    and (row.get("upper") or {}).get("status") == "fail"
                ):
                    do("compile")
            if paired:
                break
    save(root / "selection.json", dict(selected=chosen, trials=trials))
    do("verify")
    save(root / "review.json", review(root, frozen["anchor"]))


if __name__ == "__main__":
    for k in sys.argv[3:]:
        run(Path(sys.argv[1]).resolve(), sys.argv[2], k)
