"""Expose room-level geometric feedback to an asset editing session."""

import json
import subprocess
import sys
from pathlib import Path

from agent.compiler import compile_urdf_report_maybe_timeout
from basic_tools import WORK_DIR


class CheckSceneConstraintsTool:
    def __init__(self, request_path):
        self.request_path = Path(request_path).resolve()
        self.last_compiled = None
        self.last_verified = None
        self.layout_candidate = None

    def restore_export_candidate(self):
        """Retain a verified source or fall back to an exportable candidate for outer verification."""
        model = Path(WORK_DIR) / "model.py"
        if self.last_verified is None or model.read_bytes() != self.last_verified:
            self.execute({})
        selected = self.last_verified or self.layout_candidate or self.last_compiled
        if selected is not None and model.read_bytes() != selected:
            model.write_bytes(selected)
            print("[scene constraints] restored the last export candidate", file=sys.stderr)
        return selected is not None

    def definition(self):
        return {
            "name": "check_scene_constraints",
            "description": (
                "Evaluate the current model.py in the fixed room context. Returns retained geometry, "
                "mounting, viewing direction, visibility and certified-motion results or a specific witness. "
                "Use after compile_model and repeat after revising the asset."
            ),
            "parameters": {"type": "object", "properties": {}},
        }

    def execute(self, args):
        verifier = Path(__file__).resolve().parents[2] / "BaseAgent" / "scene_constraints.py"
        work = Path(WORK_DIR)
        directory = work / ".scene_check"
        directory.mkdir(exist_ok=True)
        try:
            model = work / "model.py"
            source = model.read_bytes()
            compiled = compile_urdf_report_maybe_timeout(
                model, asset_root=directory, run_checks=False, rewrite_visual_glb=False,
            )
            if source != model.read_bytes():
                raise ValueError("The asset changed while it was being checked.")
            self.last_compiled = source
            candidate = directory / "model.urdf"
            candidate.write_text(compiled.urdf_xml, encoding="utf-8")
            result = subprocess.run([sys.executable, str(verifier), str(self.request_path), str(candidate)],
                                    capture_output=True, text=True, timeout=120)
            if result.returncode:
                return json.dumps({"status": "unverified", "reason": result.stderr[-1800:]})
            report = json.loads(result.stdout)
            if report.get("status") == "rejected" and report.get("repair") == "layout":
                self.layout_candidate = source
            if report.get("status") == "verified":
                self.last_verified = source
                report.pop("path", None)
                report.pop("joint_path", None)
            return json.dumps(report, ensure_ascii=False)
        except (ValueError, OSError, RuntimeError, subprocess.TimeoutExpired) as error:
            return json.dumps({"status": "unverified", "reason": str(error)})
