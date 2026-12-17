"""Start a separate Codex generation run without changing user-wide settings."""

import json
import os
import subprocess
import sys
import tempfile
from contextlib import nullcontext
from pathlib import Path

from .progress import follow
from .session import ROOT, review, audit, key, read, code, tree, digest
from .typed_tools import MCP_TOOLS


def server_environment():
    """Preserve interpreter isolation and the Windows profile needed for LPAC."""
    keys = ["BLENDER_BIN", "ARTIAGENT_MUJOCO_PYTHON"]
    if sys.platform == "win32":
        keys.extend(("SystemRoot", "ProgramFiles", "USERPROFILE", "LOCALAPPDATA",
                     "APPDATA", "TEMP", "TMP"))
    env = {k: os.environ[k] for k in keys if k in os.environ}
    if sys.flags.no_user_site:
        env["PYTHONNOUSERSITE"] = "1"
    return env


def command(root, anchor, directory, prompt, image=None, *, stage_log=None):
    env = server_environment() | {
        k: os.environ[k]
        for k in (
            "BAMBU_STUDIO_BIN",
            "ARTIAGENT_BAMBU_PRESET",
            "ARTIAGENT_FREE_DYNAMICS",
            "ARTIAGENT_DYNAMICS_CYCLES",
            "ARTIAGENT_DRIVE_TIMEOUT_S",
            "ARTIAGENT_ROBUSTNESS",
            "ARTIAGENT_LOADED_HOLD",
            "BAMBU_MACHINE_JSON",
            "BAMBU_PROCESS_JSON",
            "BAMBU_FILAMENT_JSON",
            "ARTIAGENT_PRINT_TRIALS_JSON",
            "ARTIAGENT_SKIP_SLICING",
        )
        if k in os.environ
    }
    drive_timeout = int(env.get("ARTIAGENT_DRIVE_TIMEOUT_S", "900"))
    if drive_timeout < 1:
        raise ValueError("ARTIAGENT_DRIVE_TIMEOUT_S must be positive")
    if stage_log:
        env["ARTIAGENT_STAGE_LOG"] = stage_log.name
    server = dict(
        command=sys.executable,
        args=["-m", "main", "serve", str(root.resolve()), anchor],
        cwd=str(ROOT),
        required=True,
        tools={name: {"approval_mode": "approve"} for name in MCP_TOOLS},
        # A verify call also includes geometry, slicing, and independent C2.
        tool_timeout_sec=max(3600, drive_timeout + 1800),
        env=env,
    )

    def toml(v):
        if isinstance(v, dict):
            return "{" + ",".join(k + "=" + toml(x) for k, x in v.items()) + "}"
        return json.dumps(v)

    cmd = [
        "codex",
        "exec",
        "--ignore-user-config",
        "-c",
        'approval_policy="never"',
        "-c",
        "skills.bundled.enabled=false",
        "-c",
        "skills.include_instructions=false",
        "--ephemeral",
        "--json",
        "--skip-git-repo-check",
        "--sandbox",
        "read-only",
        "--disable",
        "shell_tool",
        "--disable",
        "unified_exec",
        "--disable",
        "multi_agent",
        "--disable",
        "multi_agent_v2",
        "--disable",
        "view_image",
        "--disable",
        "goals",
        "-c",
        'web_search="disabled"',
        "-C",
        str(directory),
        "-c",
        "mcp_servers.artiagent=" + toml(server),
    ]
    if image:
        cmd.extend(["--image", str(image.resolve()), "--"])
    from .control import enabled

    if enabled(root):
        return cmd + [
            "Use only the ArtiAgent MCP tools. Read manual and inputs first. This is the C2-only condition. Use basic geometry queries and compile feedback, then revise independently. Never use shell, patches, external resources or earlier experiments. "
            + prompt
        ]
    return cmd + [
        "Use only the ArtiAgent MCP tools. Read manual first. For fabrication read generation(action='inputs', arguments={}) and use joint_analysis for details. Prefer named typed tools for measurements. Never use shell, patches, other tools, earlier experiments or external code. Report missing capabilities. "
        + prompt
    ]


def has_new_actions(root, before):
    """Count only generation calls in the audited suffix for this launch."""
    if audit(root) == before:
        return False
    started = before is None
    with (root / "audit.jsonl").open() as stream:
        for line in stream:
            event = json.loads(line)
            if started and event["op"] != "manual":
                return True
            if event["hash"] == before:
                started = True
    if not started:
        raise ValueError("Prior audit head missing from the session")
    return False


def launch(root, anchor, prompt, image=None, *, acceptance=None, progress=False):
    m = read(root / "manifest.json")
    if key(m) != anchor or tree(root / "seed") != m["seed"] or code() != m["sdk"]:
        raise ValueError("Frozen inputs or SDK changed")
    before = audit(root)
    if progress:
        prompt += (
            "\nGive short public progress updates in Chinese before modeling, when "
            "choosing a revision, and before final verification. State the current "
            "objective, observable findings and next action. Do not include private reasoning."
        )
    if acceptance is None:
        acceptance = "joint-function" if m["mode"] == "fabrication" else "fabrication"
    if m["mode"] == "fabrication":
        from .control import enabled
        if not enabled(root):
            prompt += (
                "\nFor FDM compare feasible build groupings using synthesis.fabrication and the measured stock. "
                "Explain the selected grouping, installation access and support removal in plan.design. "
                "Inspect print_review on every compile. When a fabrication conflict persists across poses, "
                "evaluate an alternative grouping or local design, then recheck installation, retention and travel. "
                "Preserve the frozen process and report unresolved tradeoffs. "
                "\nWhen compile returns a visual_pair, inspect the matched images and call assess_preference "
                "before changing the design. Use visual_pair for other compiled finalists as needed. "
                "Give a location, reason and suggestion even for a tie. Keep physical checks primary. "
                "Use select only to change snapshots, then independently verify the chosen design."
            )
    if acceptance == "joint-function":
        if m["mode"] != "fabrication":
            raise ValueError("Joint-function acceptance requires a fabrication session")
        prompt += ("\nJudge the stated use under the Joint function assessment rubric in the fabrication manual. "
                   "Use functional_measurements and range_extent as needed during refinement. After final verify "
                   "call assess_function with its report_sha256, decision, rationale, and uncertainties. "
                   "Optimize geometric validity and physical feasibility under stated operating assumptions. "
                   "Inspect function_targets and counterexamples. Stop with pass when both goals have "
                   "support and the use is satisfied. Cite assumptions and evidence. Missing physical "
                   "tests alone never require a revision or an inconclusive verdict. Report strict C2, "
                   "manufacturing risks and real-world validation separately. Never claim print readiness. "
                   "Keep a feasible design when only specimen_pending or an uncalibrated process gap remains. "
                   "Treat missing_configuration as a host request. Change the design for a specific functional "
                   "or manufacturing conflict, never solely to remove an unknown or reduce the number of warnings.")
    with tempfile.TemporaryDirectory(prefix="artiagent-client-") as folder:
        fd, name = tempfile.mkstemp(prefix="codex-", suffix=".jsonl", dir=root)
        os.close(fd)
        log = Path(name)
        args = command(root, anchor, folder, prompt, image,
                       stage_log=log.with_suffix(".stages.log") if progress else None)
        metadata = dict(
            anchor=anchor,
            prior_audit_head=before,
            acceptance=acceptance,
            command=args,
            image_sha256=digest(image.read_bytes()) if image else None,
            client=subprocess.check_output(["codex", "--version"], text=True).strip(),
        )
        log.with_suffix(".run.json").write_text(
            json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8", newline="\n"
        )
        monitor = follow(log) if progress else nullcontext()
        with log.open("wb") as stream, monitor as diagnostics:
            result = subprocess.run(
                args,
                stdout=stream,
                stderr=diagnostics,
                stdin=subprocess.DEVNULL,
            )
        if result.returncode:
            return dict(exit_code=result.returncode, events=str(log))
        if not has_new_actions(root, before):
            return dict(
                exit_code=2, events=str(log), reason="No generation actions recorded"
            )
        if progress:
            print("[审计] 正在核对冻结输入、操作记录和当前候选版本", file=sys.stderr, flush=True)
        evidence = review(root, anchor)
        status = 0
        if m["mode"] == "fabrication":
            from verification.independent import after_generation

            if progress:
                print("[C2] 正在核对独立验证结果", file=sys.stderr, flush=True)
            try:
                evidence["independent_c2"] = after_generation(root, evidence)
            except (
                ValueError,
                OSError,
                KeyError,
                TypeError,
                RuntimeError,
                IndexError,
            ) as exc:
                evidence["independent_c2"] = dict(status="unknown", reason=str(exc))
            status = 0 if evidence.get("automatic_checks") == "validated" else 2
            if acceptance == "joint-function":
                events = [json.loads(s) for s in (root/"audit.jsonl").read_text().splitlines()]
                start = next((i+1 for i,e in enumerate(events) if e["hash"] == before), 0)
                fresh = any(e["op"] == "assess_function" and "result" in e for e in events[start:])
                verdict = evidence.get("functional_assessment", {}).get("decision") if fresh else None
                targets = evidence.get("function_targets", {})
                status = 0 if verdict == "pass" and targets.get("eligible_for_pass") else 2
        evidence["acceptance"] = acceptance
        return dict(exit_code=status, events=str(log), evidence=evidence)
