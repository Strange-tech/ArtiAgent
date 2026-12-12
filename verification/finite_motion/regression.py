"""Repeat saved-build controls without regenerating any geometry."""

import argparse
from pathlib import Path

from modeling.export import save

from .benchmark import benchmark_build, read, travel


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--figure-build", type=Path, required=True)
    parser.add_argument("--sessions", type=Path, nargs="+", required=True)
    parser.add_argument("--work", type=Path, required=True)
    args = parser.parse_args()
    print(
        benchmark_build(
            args.figure_build,
            args.work / "figure1.json",
            dict(
                joint="tilt",
                moving=["reflector", "globe"],
                tolerance_mm=None,
                budget=32000,
            ),
            baseline=True,
        ),
        flush=True,
    )
    rows = []
    for session in args.sessions:
        current = session / (session / "current").read_text().strip()
        build = Path(read(current / "report.json")["directory"])
        rows.extend(travel(build, "tilt", ["head"], [-0.55, 0.55]))
    save(args.work / "travel.json", rows)
    print(len(rows), "travel controls")


if __name__ == "__main__":
    main()
