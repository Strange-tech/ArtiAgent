"""Verify downloaded files and relative mesh references using only the standard library."""

import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree


ROOT = Path(__file__).resolve().parent


def check():
    files = json.loads((ROOT / "sha256.json").read_text(encoding="utf-8"))
    for name, digest in files.items():
        path = ROOT / name
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f"Missing or changed file: {name}")
    cases = json.loads((ROOT / "index.json").read_text(encoding="utf-8"))
    for item in cases:
        model = ROOT / item["urdf"]
        tree = ElementTree.parse(model)
        refs = [e.attrib["filename"] for e in tree.iter("mesh")]
        motion = tree.getroot().get("artiagent_motion_spec")
        if motion:
            refs.append(motion)
        for ref in refs:
            if (model.parent / ref).resolve().relative_to(ROOT).as_posix() not in files:
                raise ValueError(f"Missing dependency: {item['id']} / {ref}")
    print(f"Verified {len(files)} files and {len(cases)} virtual inputs.")


if __name__ == "__main__":
    check()
