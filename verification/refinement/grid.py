"""Bounded parameter sweep and provisional compile score."""

import itertools
import math
import re
from pathlib import Path
from .priority import score as score


def optimize(root, plan, template, grid, candidate, build):
    # Replace explicit numeric tokens in a design template, never inject code.
    if not grid or any(
        not re.fullmatch("[A-Za-z_][A-Za-z_0-9]*", k) or ("@" + k + "@") not in template
        for k in grid
    ):
        raise ValueError("Use @name@ placeholders")
    if not 1 <= math.prod(map(len, grid.values())) <= 32:
        raise ValueError("Supply 1 to 32 parameter combinations")
    trials = []
    for values in itertools.product(*grid.values()):
        s = template
        for k, v in zip(grid, values):
            if type(v) not in (int, float) or not math.isfinite(v):
                raise ValueError("Expected finite numeric parameter")
            s = s.replace("@" + k + "@", str(v))
        trial = candidate(root, s, plan)
        if root is not None:
            from modeling.export import save

            charges = root / "repair-charges"
            charges.mkdir(exist_ok=True)
            save(charges / (trial.name + ".json"), dict(grid=dict(zip(grid, values))))
        r = build(root, trial, False)
        trials.append(dict(parameters=dict(zip(grid, values)), **r))
    best = min(trials, key=lambda r: r["score"])
    if root is not None and all("report" in t for t in trials):
        from verification.analysis import read
        from .priority import decision

        best = trials[0]
        incumbent = read(Path(best["report"]))
        for trial in trials[1:]:
            candidate_report = read(Path(trial["report"]))
            trial["comparison"] = decision(incumbent, candidate_report)
            if trial["comparison"]["choice"] == "advance":
                best, incumbent = trial, candidate_report
    return dict(
        best=best,
        trials=trials,
        scope="Heuristic ranking only. Inspect failures and verify independently.",
    )
