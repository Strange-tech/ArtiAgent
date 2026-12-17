"""Inspect the first outgoing tool schema against a loopback stub. No inference."""

import http.server
import json
import os
from pathlib import Path
import subprocess
import tempfile
import threading
from .launch import command
from .typed_tools import MCP_TOOLS


class Capture(http.server.BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_POST(self):
        payload = self.rfile.read(int(self.headers["Content-Length"]))
        if self.headers.get("Content-Encoding") == "zstd":
            import zstandard

            payload = zstandard.ZstdDecompressor().decompress(
                payload, max_output_size=16 * 1024**2
            )
        self.server.tools = json.loads(payload)["tools"]
        self.send_error(400, "End of local inspection")


def inspect():
    with (
        tempfile.TemporaryDirectory() as temp,
        http.server.HTTPServer(("127.0.0.1", 0), Capture) as server,
    ):
        server.tools = None
        cmd = command(Path(temp), "offline", temp, "Offline tool inspection")
        provider = (
            'model_providers.localtest={name="Local",base_url="http://127.0.0.1:%d/v1",wire_api="responses",requires_openai_auth=false,supports_websockets=false}'
            % server.server_port
        )
        cmd[-1:-1] = [
            "-c",
            'model_provider="localtest"',
            "-c",
            provider,
            "-m",
            "gpt-5.4",
        ]
        env = dict(
            PATH=os.environ["PATH"],
            HOME=temp,
            CODEX_HOME=temp,
            TMPDIR=temp,
            NO_PROXY="127.0.0.1",
            HTTPS_PROXY="http://127.0.0.1:1",
            HTTP_PROXY="http://127.0.0.1:1",
        )
        if os.name == "nt":
            # Windows needs its system directory for Winsock. Keep all client
            # state, including roaming and local profiles, in this test only.
            env.update({key: os.environ[key] for key in
                        ("SystemRoot", "WINDIR", "SystemDrive", "PATHEXT", "COMSPEC")
                        if key in os.environ})
            env.update(USERPROFILE=temp, LOCALAPPDATA=temp, APPDATA=temp, TEMP=temp, TMP=temp)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            result = subprocess.run(
                cmd,
                cwd=temp,
                env=env,
                stdin=subprocess.DEVNULL,
                capture_output=True,
                encoding="utf-8",
                errors="replace",
                timeout=60,
            )
        finally:
            server.shutdown()
        if server.tools is None:
            raise RuntimeError("No local schema received. " + result.stderr[-400:])
        names = []
        for tool in server.tools:
            name = tool.get("name", tool["type"])
            if tool["type"] == "namespace":
                names.extend(name + "." + x["name"] for x in tool["tools"])
            else:
                names.append(name)
        # Codex CLI 0.177.1 qualifies the built-in question tool. Match
        # only that exact alias, retaining the raw names for auditing.
        names_for_check = {
            "request_user_input" if n == "message_user.request_user_input" else n
            for n in names
        }
        required = {"mcp__artiagent." + name for name in MCP_TOOLS}
        allowed = required | {
            "list_mcp_resources",
            "list_mcp_resource_templates",
            "read_mcp_resource",
            "request_user_input",
        }
        return dict(
            tools=names,
            passed=required <= names_for_check <= allowed,
            scope="First request only, local fallback model metadata, no inference",
        )


if __name__ == "__main__":
    result = inspect()
    print(json.dumps(result, indent=2))
    raise SystemExit(int(not result["passed"]))
