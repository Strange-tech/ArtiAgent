"""Read-only progress for a restricted launch. Only the audit and reports are evidence."""

import json
import os
import re
import sys
import threading
import time
from contextlib import contextmanager


def _line(value, limit=260):
    # A public message can still contain terminal control characters.
    text = " ".join(str(value).split())
    text = re.sub(r"\x1b\[[0-?]*[ -/]*[@-~]", "", text)
    text = "".join(char for char in text if char.isprintable())
    text = re.sub(r"(?i)(?:bearer\s+|sk-)[\w.-]{8,}", "[redacted]", text)
    return text if len(text) <= limit else text[:limit] + "…"


@contextmanager
def record_stages(root):
    """Append host telemetry outside the verified tree. Never open progress.json
    for reading while the compiler is replacing it on Windows.
    """
    name = os.getenv("ARTIAGENT_STAGE_LOG", "")
    if not re.fullmatch(r"codex-[a-z0-9_]+\.stages\.log", name):
        yield
        return
    from verification.compiler import stage_observer

    path = root / name

    def record(build, transition):
        try:
            with path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(dict(build=build, **transition)) + "\n")
        except OSError as exc:
            # A progress sink is never a reason to fail a geometry check.
            print(f"Cannot write stage log: {exc}", file=sys.stderr, flush=True)

    token = stage_observer.set(record)
    try:
        yield
    finally:
        stage_observer.reset(token)


def _result(item):
    """Extract only the generation tool's JSON response, never images or design text."""
    for part in (item.get("result") or {}).get("content", []):
        if part.get("type") == "text":
            try:
                return json.loads(part["text"]).get("result") or {}
            except (ValueError, AttributeError):
                return {}
    return {}


class Progress:
    def __init__(self, write):
        self.write = write
        self.started = self.last = time.monotonic()
        self.active = {}
        self.rays = 0
        self.reconnecting = False
        self.reported = set()

    def say(self, label, message):
        self.last = time.monotonic()
        self.write(f"[{time.strftime('%H:%M:%S')}] [{_line(label, 64)}] {_line(message, 500)}")

    def heartbeat(self):
        now = time.monotonic()
        if now - self.last >= 15:
            pending = ", ".join(self.active.values()) or "等待 Agent 返回下一条事件"
            self.say("运行中", f"已用时 {int(now - self.started)} 秒 · {pending}")

    def stage(self, row):
        stage = row["stage"]
        label = {
            "render": "Blender 建模", "motion": "C2 行程", "coupled": "C2 联动",
            "assembly": "C2 装配", "free_dynamics": "C2 接触驱动",
            "pose_trials": "C2 多姿态试切", "support_feasibility": "C2 支撑检查",
            "robustness": "C2 鲁棒性", "finished": "编译结束",
        }.get(stage.split("/")[0], "C2")
        self.say(label, f"{row['build']} · {stage} · 累计 {row['elapsed_s']:g} 秒")

    def once(self, key, label, message):
        if key not in self.reported:
            self.reported.add(key)
            self.say(label, message)

    def diagnostic(self, message):
        if "failed to connect to Responses WebSocket" in message:
            self.once("ws", "连接", "WebSocket 连接失败，等待 Codex 的重试结果")
        elif "failed to install system skills" in message or "failed to scan skill path" in message:
            self.once("skills", "警告", "Codex 内置技能加载异常，项目 MCP 是否可用请看后续调用")
        elif message.strip() and message.strip() != "Reading additional input from stdin...":
            self.say("Codex", _line(message))

    def event(self, event):
        kind = event.get("type")
        item = event.get("item") or {}
        item_type = item.get("type")
        if kind == "error" or (kind == "item.completed" and item_type == "error"):
            message = str(event.get("message") or item.get("message") or "")
            if "Reconnecting" in message or "Falling back" in message:
                self.reconnecting = True
                if "Falling back from WebSockets to HTTPS" in message:
                    self.once("https", "网络", "Codex 已切换到 HTTPS，等待服务响应")
                elif "403" in message:
                    self.once("403", "网络", "服务器返回 403，Codex 正在尝试恢复连接")
                else:
                    self.once("retry", "网络", "Codex 正在重连或切换传输方式")
            else:
                self.say("客户端错误", _line(message.split("<html")[0]))
        elif kind == "turn.started":
            self.say("Agent", "已启动，等待任务进度")
        elif kind == "turn.failed":
            self.say("本轮失败", str((event.get("error") or {}).get("message", "请检查日志")).split("<html")[0])
        elif kind == "turn.completed":
            self.say("Agent", "本轮响应结束，验收结论以宿主报告为准")
        elif item_type in ("agent_message", "mcp_tool_call", "todo_list"):
            if self.reconnecting:
                self.say("连接", "已重新收到 Agent 事件")
                self.reconnecting = False
            if item_type == "mcp_tool_call" and item.get("server") == "artiagent":
                self.tool(kind, item)
            elif item_type == "agent_message" and kind == "item.completed":
                self.say("Agent", item.get("text", ""))
            elif item_type == "todo_list":
                tasks = item.get("items", [])
                left = [t for t in tasks if not t.get("completed")]
                self.say("计划", f"{len(tasks)-len(left)}/{len(tasks)} · " +
                         (left[0].get("text", "") if left else "已完成"))

    def tool(self, kind, item):
        args = item.get("arguments") or {}
        name = item["tool"]
        if name == "generation":
            name = args.get("action", name)
            args = args.get("arguments") or {}
        if name == "query":
            name = args.get("op", name)
        label = {
            "submit": "提交设计", "revise": "修订设计", "edit_native": "修改模型",
            "author": "虚拟建模", "compile": "草稿编译", "verify": "C2 独立复验",
            "assess_function": "功能评估", "replay": "反例回放", "joint_analysis": "C1",
        }.get(name, "工具")
        desc = f"{name} {args.get('joint', '')}".strip()
        if kind == "item.started":
            self.active[item["id"]] = desc
            if name != "ray" or not self.rays:
                self.say(label, desc + " 开始")
            return
        if kind != "item.completed":
            return
        self.active.pop(item["id"], None)
        reply = item.get("result") or {}
        if item.get("error") or item.get("status") != "completed" or reply.get("isError") or reply.get("is_error"):
            self.say("工具异常", f"{desc} · {item.get('status', 'unknown')} · 详见事件日志")
            return
        if name == "ray":
            self.rays += 1
            if self.rays == 1 or self.rays % 10 == 0:
                self.say("测量", f"ray 已完成 {self.rays} 次")
            return
        if name in ("compile", "verify", "submit", "revise", "edit_native", "assess_function"):
            result = _result(item)
            if name in ("compile", "verify"):
                self.summary(name, result)
                return
            desc += " " + str(result.get("candidate") or result.get("decision") or "")
        self.say(label, desc.strip() + " 调用完成")

    def summary(self, name, result):
        self.say(name, f"构建 {result.get('status', 'unknown')} · 自动检查 {result.get('automatic_checks', 'unknown')}")
        for key, title in (("independent_c2", "独立验证"), ("physical_simulation", "接触仿真"),
                           ("fabrication_route", "制造路线")):
            if result.get(key):
                self.say("C2", f"{title} · {result[key].get('status', 'unknown')}")
        review = result.get("print_review", {})
        comparison = review.get("poses", {})
        if comparison.get("trials"):
            self.say("C2 多姿态试切", f"比较 {len(comparison['trials'])} 组 · "
                     f"选用 {comparison.get('selected') or '初始几何方案'} · 最终切片单独检查")
        for row in review.get("findings", [])[:6]:
            self.say("C2 打印", f"{row.get('plate') or ''} {row['stage']} · {row['status']} · "
                     + row.get("reason", ""))
        for issue in result.get("blockers", [])[:4]:
            if any(row["stage"] == issue.get("stage") for row in review.get("findings", [])[:6]):
                continue
            self.say("受阻", f"{issue.get('stage', '')} {issue.get('joint', '')} {issue.get('part', '')} "
                     + _line(issue.get("reason") or issue.get("error", ""), 140))
        rows = (result.get("source_replay") or {}).get("joints", [])
        if rows:
            self.say("C2 反例回放", " · ".join(
                f"{title} {sum(len(row.get(key, [])) for row in rows)}"
                for key, title in (("surviving", "偏离仍可达"), ("overtravel", "越程仍可达"),
                                   ("blocked", "已阻断"), ("unknown", "未判定"))
            ))
        if result.get("report"):
            self.say("报告", result["report"])


def _drain(stream, callback, final):
    while True:
        start = stream.tell()
        line = stream.readline()
        if not line:
            return
        if not line.endswith(b"\n") and not final:
            stream.seek(start)
            return
        callback(line.decode("utf-8", "replace").strip())


@contextmanager
def follow(log):
    """Tail the existing JSONL instead of putting a pipe between Codex and its log."""
    stop = threading.Event()
    with (log.with_suffix(".stages.log").open("x+b") as stages,
          log.with_suffix(".stderr.log").open("wb") as errors,
          log.open("rb") as events, log.with_suffix(".stderr.log").open("rb") as stderr,
          log.with_suffix(".progress.log").open("w", encoding="utf-8") as human):
        def write(line):
            print(line, file=human, flush=True)
            print(line, file=sys.stderr, flush=True)

        view = Progress(write)
        view.say("日志", human.name)

        def stage(line):
            try:
                view.stage(json.loads(line))
            except (ValueError, KeyError, TypeError, AttributeError):
                view.once("build", "日志", "暂时无法读取编译进度，请以最终报告为准")

        def receive(line):
            try:
                event = json.loads(line)
                if event.get("type") == "item.completed":
                    _drain(stages, stage, False)
                view.event(event)
            except (ValueError, KeyError, TypeError, AttributeError, RecursionError):
                view.once("format", "日志", "部分事件格式无法识别，原始记录已保留")

        def read():
            while True:
                final = stop.wait(0.4)
                _drain(stderr, view.diagnostic, final)
                _drain(events, receive, final)
                _drain(stages, stage, final)
                view.heartbeat()
                if final:
                    if view.rays:
                        view.say("测量", f"本轮累计完成 {view.rays} 次 ray 调用")
                    return

        thread = threading.Thread(target=read, name="artiagent-progress", daemon=True)
        thread.start()
        try:
            yield errors
        finally:
            stop.set()
            thread.join()
