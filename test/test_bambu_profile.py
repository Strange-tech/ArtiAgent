import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from verification.manufacturing.bambu_profile import (
    FILAMENT,
    MACHINE,
    PROCESS,
    resolve_a1,
    validate_a1,
)


class A1Presets(unittest.TestCase):
    def test_verify_effective_settings(self):
        correct = dict(
            printer_model="Bambu Lab A1",
            nozzle_diameter=["0.4"],
            print_settings_id=PROCESS,
            filament_settings_id=[FILAMENT],
            layer_height="0.20",
            curr_bed_type="Textured PEI Plate",
        )
        validate_a1(correct)
        for name, value in (
            ("printer_model", "Bambu Lab A1 mini"),
            ("nozzle_diameter", ["0.6"]),
            ("nozzle_diameter", []),
            ("print_settings_id", "0.20mm Standard @BBL A1M"),
            ("filament_settings_id", ["Generic PLA @BBL A1"]),
            ("filament_settings_id", [FILAMENT, FILAMENT]),
            ("layer_height", None),
            ("curr_bed_type", "Cool Plate"),
        ):
            with (
                self.subTest(key=name, value=value),
                self.assertRaisesRegex(ValueError, name),
            ):
                validate_a1({**correct, name: value})

    def test_inheritance_templates_and_reproducibility(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp).resolve() / "Bambu Studio"
            root = folder / "resources/profiles"
            root.mkdir(parents=True)
            (root / "BBL.json").write_text(json.dumps(dict(version="02.09.00.89")))

            def preset(kind, name, **fields):
                folder = root / "BBL" / kind
                folder.mkdir(parents=True, exist_ok=True)
                (folder / (name + ".json")).write_text(
                    json.dumps(
                        dict(name=name, type=kind, instantiation="true", **fields)
                    )
                )

            preset(
                "machine", "base", printer_model="Bambu Lab A1", nozzle_diameter=["0.6"]
            )
            preset("machine", "start", machine_start_gcode="; start")
            preset("machine", "end", machine_end_gcode="; end")
            preset(
                "machine",
                MACHINE,
                inherits="base",
                include=["start", "end"],
                nozzle_diameter=["0.4"],
            )
            preset("process", "common", layer_height="0.20")
            preset("process", "single", inherits="common")
            preset("process", PROCESS, inherits="single", compatible_printers=[MACHINE])
            preset("filament", FILAMENT, compatible_printers=[MACHINE])

            def resolve():
                return resolve_a1(root / "out", profiles=root)

            files = resolve()
            with patch.dict(os.environ, {"BAMBU_STUDIO_BIN": str(folder / "bambu-studio.exe")}):
                windows = resolve_a1(Path(tmp) / "resolved")
                self.assertEqual([p.read_bytes() for p in files], [p.read_bytes() for p in windows])
            machine, process, filament = [json.loads(p.read_text()) for p in files]
            self.assertEqual(machine["name"], MACHINE)
            self.assertEqual(machine["machine_start_gcode"], "; start")
            self.assertEqual(machine["machine_end_gcode"], "; end")
            self.assertEqual(machine["nozzle_diameter"], ["0.4"])
            self.assertEqual(process["layer_height"], "0.20")
            self.assertEqual(process["curr_bed_type"], "Textured PEI Plate")
            self.assertEqual(filament["filament_settings_id"], [FILAMENT])
            self.assertNotIn("include", machine)
            self.assertNotIn("inherits", process)
            self.assertEqual(
                [p.read_bytes() for p in files], [p.read_bytes() for p in resolve()]
            )

            preset("filament", FILAMENT, compatible_printers=["Other"])
            with self.assertRaisesRegex(ValueError, "Incompatible"):
                resolve()
            preset("process", "common", inherits="single")
            with self.assertRaisesRegex(ValueError, "cyclic"):
                resolve()
