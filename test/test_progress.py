"""Exercise live rendering offline without calling a model or changing evidence."""

import io
import json
import os
import subprocess
import tempfile
import time
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from generation import cli, launch, session
from generation.progress import Progress, follow, record_stages
from verification.compiler import stage_observer


def call(action, result=None, **fields):
    return dict(type="item.completed", item=dict(
        type="mcp_tool_call", id="m", server="artiagent", tool="generation",
        arguments=dict(action=action, arguments=fields), status="completed",
        result=dict(content=[dict(type="text", text=json.dumps({"result": result})),
                             dict(type="image", data="private-image")]),
    ))


class LiveProgress(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.lines = []
        self.view = Progress(self.lines.append)

    def test_only_public_messages_and_safe_tool_metadata(self):
        self.view.event(dict(type="item.completed", item=dict(type="reasoning", text="private-data")))
        self.view.event(dict(type="item.updated", item=dict(
            type="todo_list", items=[dict(text="检查装配", completed=False)])))
        self.view.event(dict(type="item.completed", item=dict(
            type="agent_message", text="测量完成\x1b[2J\n试验 \x1b]0;title\x07")))
        self.view.event(call("submit", {"candidate": "candidate-123"}, design="private-design"))
        self.assertIn("检查装配", str(self.lines))
        self.assertIn("测量完成", str(self.lines))
        self.assertIn("candidate-123", str(self.lines))
        self.assertNotIn("private-", str(self.lines))
        self.assertNotIn("\x1b", "".join(self.lines))

    def test_reconnect_recovery_and_batch_ray_calls(self):
        for _ in range(4):
            self.view.event(dict(type="error", message="Reconnecting... 403 Forbidden <html>"))
        self.view.event(dict(type="item.completed", item=dict(
            type="error", message="Falling back from WebSockets to HTTPS transport. 403 Forbidden")))
        event = call("query", op="ray")
        for _ in range(59):
            self.view.event(dict(event, type="item.started"))
            self.view.event(event)
        self.assertEqual(self.view.rays, 59)
        self.assertEqual(str(self.lines).count("403"), 1)
        self.assertIn("HTTPS", str(self.lines))
        self.assertIn("重新收到", str(self.lines))
        self.assertLess(len(self.lines), 15)
        event["item"]["status"] = "failed"
        self.view.event(event)
        self.assertIn("工具异常", self.lines[-1])
        self.view.event(dict(type="turn.failed", error=dict(message="Connection failed")))
        self.assertIn("本轮失败", self.lines[-1])

    def test_build_progress_and_blocked_verification_are_distinct(self):
        self.view.stage(dict(build="build-1", stage="render/arm", elapsed_s=0))
        self.view.stage(dict(build="build-1", stage="assembly/1-of-2/arm", elapsed_s=1))
        self.view.event(call("verify", dict(
            status="failure", automatic_checks="blocked", independent_c2=dict(status="unknown"),
            blockers=[dict(stage="assembly", part="pin", reason="obstructed")],
            source_replay=dict(joints=[dict(surviving=["+tz"], unknown=["-rx"])]),
        )))
        text = "\n".join(self.lines)
        self.assertEqual(text.count("render/arm"), 1)
        for token in ("assembly/1-of-2/arm", "blocked", "unknown", "obstructed", "偏离仍可达 1", "未判定 1"):
            self.assertIn(token, text)

    def test_stage_channel_is_per_call_and_outside_the_build(self):
        log = self.root / "codex-example.jsonl"
        log.touch()
        path = log.with_suffix(".stages.log")
        terminal = io.StringIO()
        with (redirect_stderr(terminal), follow(log),
              patch.dict(os.environ, ARTIAGENT_STAGE_LOG=path.name)):
            with record_stages(self.root):
                stage_observer.get()("build-test", dict(stage="render/arm", elapsed_s=1))
            self.assertIsNone(stage_observer.get())
        self.assertIn("render/arm", terminal.getvalue())
        self.assertEqual(json.loads(path.read_bytes())["build"], "build-test")
        with patch.dict(os.environ, ARTIAGENT_STAGE_LOG="../codex-example.stages.log"):
            with record_stages(self.root):
                self.assertIsNone(stage_observer.get())

    def test_follow_reports_before_exit_and_drains_partial_utf8_on_close(self):
        log = self.root / "example.jsonl"
        msg = json.dumps(dict(type="item.completed", item=dict(type="agent_message", text="正在建模")),
                         ensure_ascii=False).encode()
        cut = msg.index("建".encode()) + 1
        terminal = io.StringIO()
        with log.open("wb", buffering=0) as out, redirect_stderr(terminal), follow(log) as err:
            out.write(b'{"type":"turn.started"}\n' + msg[:cut])
            deadline = time.monotonic() + 5
            while "已启动" not in terminal.getvalue() and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertIn("已启动", terminal.getvalue())
            self.assertNotIn("正在建模", terminal.getvalue())
            err.write(b"warning from client\n")
            err.flush()
            out.write(msg[cut:])
        self.assertIn("正在建模", terminal.getvalue())
        self.assertIn("warning from client", terminal.getvalue())
        self.assertEqual(log.read_bytes(), b'{"type":"turn.started"}\n' + msg)

    def test_cli_keeps_stdout_json_and_failure_code(self):
        root = self.root / "session"
        anchor = session.init(root)["anchor"]

        def client(cmd, *, stdin, stdout, stderr):
            self.assertEqual(stdin, subprocess.DEVNULL)
            self.assertIn('approval_policy="never"', cmd)
            self.assertIn("skills.bundled.enabled=false", cmd)
            self.assertIn("read-only", cmd)
            stdout.write(b'{"type":"turn.failed","error":{"message":"disconnected"}}\n')
            stdout.flush()
            return SimpleNamespace(returncode=1)

        out, err = io.StringIO(), io.StringIO()
        with (patch.object(launch.subprocess, "check_output", return_value="test"),
              patch.object(launch.subprocess, "run", side_effect=client),
              redirect_stdout(out), redirect_stderr(err)):
            code = cli.main(["generate", str(root), anchor, "--progress", "local test"])
        self.assertEqual(code, 1)
        self.assertEqual(json.loads(out.getvalue())["exit_code"], 1)
        self.assertIn("disconnected", err.getvalue())
        self.assertFalse((root / "audit.jsonl").exists())

    def test_idle_heartbeat_keeps_active_tool_visible(self):
        self.view.event(dict(call("verify"), type="item.started"))
        self.view.last -= 16
        self.view.heartbeat()
        self.assertIn("运行中", self.lines[-1])
        self.assertIn("verify", self.lines[-1])
