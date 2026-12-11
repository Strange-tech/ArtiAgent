"""Small offline fixture used by smoke and regression tests."""

import json
from pathlib import Path


def fixture(name):
    here = Path(__file__).parent

    def read(n):
        return json.loads((here / (n + ".json")).read_text())

    if name == "virtual":
        return dict(design=(here / "model.py").read_text(), spec=read("spec"))
    if name == "design":
        return dict(design=(here / "design.py").read_text(), plan=read("plan"))
    return read(name)
