"""Exercise actual MCP transport, both stages and a known failing fixture, offline."""

import argparse
import asyncio
import json
import sys
from contextlib import asynccontextmanager
from pathlib import Path

from .session import REFERENCES, ROOT, audit, init
from .launch import server_environment
from .typed_tools import MCP_TOOLS


@asynccontextmanager
async def client(root, anchor):
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client

    server = StdioServerParameters(
        command=sys.executable,
        args=["-m", "main", "serve", str(root), anchor],
        cwd=str(ROOT),
        env=server_environment(),
    )
    async with stdio_client(server) as streams, ClientSession(*streams) as session:
        await session.initialize()
        names = {t.name for t in (await session.list_tools()).tools}
        manual = await session.call_tool("manual", {})
        if names != set(MCP_TOOLS) or manual.isError:
            raise RuntimeError("Unexpected tool surface")
        docs = json.loads(manual.content[0].text)
        if (root / "seed/source.json").is_file():
            if "joint_selection" not in docs or docs.get("references") != REFERENCES:
                raise RuntimeError("Missing fabrication guide or reference index")
            for name in docs["references"]:
                item = await session.call_tool("manual", {"reference": name})
                if item.isError:
                    raise RuntimeError(item.content[0].text)
                guide = json.loads(item.content[0].text)
                expected = (ROOT / "skills/references" / f"{name}.md").read_text(encoding="utf-8")
                if (
                    guide != dict(reference=name, content=expected)
                    or not expected.strip()
                ):
                    raise RuntimeError(f"Wrong or empty reference {name}")
        elif "joint_selection" in docs or "references" in docs:
            raise RuntimeError("Fabrication guides exposed in virtual stage")

        async def run(action, args=None):
            out = await session.call_tool(
                "generation", dict(action=action, arguments=args or {})
            )
            if out.isError:
                raise RuntimeError(out.content[0].text)
            if (
                action == "author"
                or (action == "query" and args["op"].startswith("render_"))
            ) and not any(x.type == "image" for x in out.content):
                raise RuntimeError("Expected native image feedback")
            return json.loads(out.content[0].text)["result"]

        yield run


async def smoke(directory):
    from examples.generation import fixture

    v = directory / "virtual"
    f = directory / "fabrication"
    async with client(v, init(v)["anchor"]) as run:
        asset = await run("author", fixture("virtual"))
        if asset["backend"] != "bpy" or not Path(asset["blend"]).is_file():
            raise RuntimeError("Missing native Blender export")
    a = init(f, Path(asset["prepared"]), fixture("contract"))["anchor"]
    async with client(f, a) as run:
        await run("inputs")
        for op in ("local_geometry", "available_space", "existing_constraints"):
            await run("query", dict(domain="source", op=op, joint="pivot"))
        design = fixture("design")
        await run("submit", design)
        await run("compile")
        await run("query", dict(domain="build", op="render_section", joint="pivot"))
        await run("revise", design)
        cached = await run("compile")
        if len(cached["cache"]["render_hits"]) != 2:
            raise RuntimeError("Expected both cached parts")
        result = await run("verify")
        rows = {x["stage"]: x for x in result["diagnostics"]}
        if (
            rows["coupled"]["status"] != "pass"
            or rows["play"]["status"] != "fail"
            or result["automatic_checks"] != "blocked"
        ):
            raise RuntimeError("Expected sweep success and a detected escape")
        view = await run("preview")
        print(
            json.dumps(
                dict(
                    anchor=a,
                    audit_head=audit(f),
                    report=result["report"],
                    view=view,
                    escape=rows["play"],
                ),
                indent=2,
            )
        )


if __name__ == "__main__":
    sys.path.insert(0, str(ROOT / ".local-bin/mcp"))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    asyncio.run(smoke(args.directory.resolve()))
