"""Audit both conditions locally before any external generation."""

from pathlib import Path
import json, sys, hashlib


def read(path):
    return json.loads(path.read_text())


def compare(folder):
    result = []
    for k in "03 05 06 11 12 13 14".split():
        roots = [folder / k / arm for arm in ["c2_only", "guided"]]
        seeds = [p / "session/seed" for p in roots]
        if len({read(p / "frozen.json")["sdk"] for p in roots}) != 1:
            raise ValueError(k + " SDK mismatch")
        if len({(p / "prompt.txt").read_text() for p in roots}) != 1:
            raise ValueError(k + " task mismatch")
        contracts = [read(p / "constraints.json") for p in seeds]
        if [c.pop("guidance") for c in contracts] != ["c2_only", "guided"] or contracts[
            0
        ] != contracts[1]:
            raise ValueError(k + " contract mismatch")

        def inputs(p):
            return {
                str(q.relative_to(p)): hashlib.sha256(q.read_bytes()).hexdigest()
                for q in p.rglob("*")
                if q.is_file() and q.name not in ("constraints.json", "synthesis.json")
            }

        if inputs(seeds[0]) != inputs(seeds[1]):
            raise ValueError(
                k + " different solids, edit regions or verification settings"
            )
        if (seeds[0] / "synthesis.json").exists() or not (
            seeds[1] / "synthesis.json"
        ).exists():
            raise ValueError(k + " guidance leakage")
        contract = read(seeds[0] / "c2_contract.json")
        if "unavailable" in contract:
            raise ValueError(k + " " + contract["unavailable"])
        result.append(
            dict(
                case=k,
                targets=len(contract["targets"]),
                contract_sha256=contract["sha256"],
                sdk=read(roots[0] / "frozen.json")["sdk"],
            )
        )
    return result


if __name__ == "__main__":
    print(json.dumps(compare(Path(sys.argv[1])), indent=2))
