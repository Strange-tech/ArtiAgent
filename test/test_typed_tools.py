"""Exercise the actual stdio transport without model calls, Blender or prior runs."""

import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import trimesh

from generation.launch import command, server_environment
from generation.session import ROOT, audit, init
from generation.typed_tools import MCP_TOOLS
from synthesis.geometry_query import resolve_parts
from synthesis.source import prepare


class ToolBoundary(unittest.TestCase):
    def test_windows_mcp_inherits_profile_and_interpreter_isolation_only(self):
        import os
        from types import SimpleNamespace

        with (
            patch.object(sys, "platform", "win32"),
            patch.object(sys, "flags", SimpleNamespace(no_user_site=1)),
            patch.dict(os.environ, {"LOCALAPPDATA": "profile", "TMP": "temporary",
                                    "HOST_SECRET": "private"}, clear=True),
        ):
            self.assertEqual(server_environment(), {
                "LOCALAPPDATA": "profile", "TMP": "temporary", "PYTHONNOUSERSITE": "1"
            })

    def test_module_resolution_never_guesses_or_shadows_an_asset(self):
        links = {"base": ["a", "b"], "handle": ["c"], "b": ["c"]}
        self.assertEqual(resolve_parts(["handle", "b"], links), ["c", "b"])
        with self.assertRaisesRegex(ValueError, "explicit module"):
            resolve_parts(["base"], links)
        with self.assertRaisesRegex(ValueError, "Unknown source part"):
            resolve_parts(["../unexpected"], links)

    def test_launch_approves_only_the_registered_tools(self):
        import tomllib

        args = command(ROOT, "test", ROOT, "test")
        cfg = next(a for a in args if a.startswith("mcp_servers.artiagent="))
        tools = tomllib.loads(cfg)["mcp_servers"]["artiagent"]["tools"]
        self.assertEqual(tools, {key: {"approval_mode": "approve"} for key in MCP_TOOLS})

    def test_drive_timeout_is_forwarded_with_time_for_other_verification_stages(self):
        import os
        import tomllib

        def server():
            args = command(ROOT, "test", ROOT, "test")
            cfg = next(a for a in args if a.startswith("mcp_servers.artiagent="))
            return tomllib.loads(cfg)["mcp_servers"]["artiagent"]

        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual(server()["tool_timeout_sec"], 3600)
            os.environ["ARTIAGENT_DRIVE_TIMEOUT_S"] = "3600"
            extended = server()
            self.assertEqual(extended["env"]["ARTIAGENT_DRIVE_TIMEOUT_S"], "3600")
            self.assertEqual(extended["tool_timeout_sec"], 5400)
            os.environ["ARTIAGENT_DRIVE_TIMEOUT_S"] = "0"
            with self.assertRaises(ValueError):
                server()


class TypedTransport(unittest.IsolatedAsyncioTestCase):
    async def test_schema_dispatch_validation_and_audit(self):
        local = ROOT / ".local-bin/mcp"
        with patch.object(sys, "path", [str(local), *sys.path]):
            if importlib.util.find_spec("mcp") is None:
                self.skipTest("Install requirements-generation.txt for MCP transport")
            from mcp import ClientSession, StdioServerParameters
            from mcp.client.stdio import stdio_client

            root, server = self.session(StdioServerParameters)
            async with (
                stdio_client(server) as streams,
                ClientSession(*streams) as client,
            ):
                await client.initialize()
                schemas = {t.name: t.inputSchema for t in (await client.list_tools()).tools}
                self.assertEqual(set(schemas), set(MCP_TOOLS))
                self.assertEqual(set(schemas["visual_pair"]["required"]), {"before", "after", "joint"})
                vote = schemas["assess_preference"]
                self.assertEqual(vote["properties"]["choice"]["enum"], ["A", "B", "tie"])
                self.assertEqual(set(vote["required"]), {
                    "pair_id", "choice", "view", "location", "reason", "suggestion",
                })
                self.assertFalse(vote["additionalProperties"])
                probe = schemas["assembly_probe"]
                self.assertFalse(probe["additionalProperties"])
                self.assertEqual(set(probe["required"]), {"part", "obstacle"})
                section = schemas["section"]
                self.assertFalse(section["additionalProperties"])
                self.assertEqual(set(section["required"]), {"parts", "origin_mm", "direction"})
                vector = section["properties"]["origin_mm"]
                self.assertEqual((vector["minItems"], vector["maxItems"]), (3, 3))
                self.assertEqual(vector["items"]["type"], "number")
                self.assertEqual(section["properties"]["domain"]["enum"], ["source", "build"])

                async def run(name, **args):
                    reply = await client.call_tool(name, args)
                    self.assertFalse(reply.isError, reply.content)
                    record = json.loads(reply.content[0].text)
                    self.assertEqual(record["audit_head"], audit(root))
                    return record["result"]

                pivot = {"joint": "pivot"}
                initial = await run("generation", action="inputs", arguments={})
                self.assertEqual(initial["synthesis"]["joints"][0]["joint"], "pivot")
                details = await run("joint_analysis", **pivot)
                self.assertEqual(details["joint"], "pivot")
                self.assertFalse(details["verified"])
                params = {
                    "parts": ["base"],
                    "origin_mm": [0, 0, 0],
                    "direction": [1, 0, 0],
                }
                result = await run("section", **params)
                self.assertEqual(result["parts"], ["body_0_0"])
                self.assertGreater(result["result"]["body_0_0"]["count"], 0)
                legacy = await run(
                    "generation",
                    action="query",
                    arguments=dict(params, op="section", domain="source", parts=["body_0_0"]),
                )
                self.assertEqual(result, legacy)
                hits = await run("ray", parts=["base"], origin_mm=[-4, 0, 0], end_mm=[4, 0, 0])
                self.assertEqual(hits["result"]["body_0_0"]["count"], 2)
                await run("pair", parts=["base", "arm"])
                await run("components", parts=["arm"])
                await run("topology", parts=["base"])
                await run("local_geometry", **pivot)
                await run("available_space", **pivot, start_mm=2, radial=[0, 1, 0])
                await run("existing_constraints", **pivot)
                fit = await run(
                    "fit",
                    shaft_mm=3,
                    gap_mm=[0.2, 0.4],
                    shaft_error_mm=[0, 0],
                    bore_error_mm=[0, 0],
                )
                self.assertTrue(fit["feasible"])
                await run(
                    "bearing",
                    spans_mm=[10, 20],
                    radial_gaps_mm=[0.25],
                    error_mm=0,
                    min_gap_mm=0.2,
                    landmark_mm=10,
                    tolerance_mm=1,
                )
                before = audit(root)
                for name, args in (
                    ("assembly_probe", dict(part="key", obstacle="shell", normal=[1, 0])),
                    ("assembly_probe", dict(part="key", obstacle="shell", gap_mm=0)),
                    ("assembly_probe", dict(part="key", obstacle="shell", apply=True)),
                    ("section", dict(params, direction=[1, 0])),
                    ("section", dict(params, domain="other")),
                    ("section", dict(params, parts=[])),
                    ("available_space", dict(pivot, start_mm=[0, 0, 0])),
                    ("available_space", dict(pivot, probe_radius=2)),
                ):
                    reply = await client.call_tool(name, args)
                    self.assertTrue(reply.isError, (name, args))
                self.assertEqual(audit(root), before)
                # Session-level failures still enter the canonical audit.
                (root / "seed/source.json").write_text("{}")
                reply = await client.call_tool("section", params)
                self.assertTrue(reply.isError)
                self.assertIn("Frozen", reply.content[0].text)
                self.assertNotEqual(audit(root), before)

    def session(self, StdioServerParameters):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        folder = tmp.name
        path = Path(folder).resolve()
        root = path / "session"
        trimesh.creation.box(extents=[0.004] * 3).export(path / "box.stl")
        urdf = path / "pair.urdf"
        visual = '<visual><geometry><mesh filename="box.stl"/></geometry></visual>'
        urdf.write_text(
            f'<robot><link name="base">{visual}</link><link name="arm">{visual}</link>'
            '<joint name="pivot" type="continuous"><parent link="base"/>'
            '<child link="arm"/><origin xyz="0.006 0 0"/></joint></robot>'
        )
        prepared = path / "prepared"
        prepare(urdf, prepared)
        contract = {
            "edit_region": {
                "boxes_mm": [[[-10] * 3, [10] * 3]],
                "volume_tolerance_mm3": 0.01,
            },
            "fixed_plan": {"min_wall_mm": 1.0},
            "gap_mm": [0.15, 0.8],
        }
        anchor = init(root, prepared, contract)["anchor"]
        server = StdioServerParameters(
            command=sys.executable,
            args=["-m", "main", "serve", str(root), anchor],
            cwd=str(ROOT),
            env=server_environment(),
        )
        return root, server
