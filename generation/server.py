"""One trusted stdio server per experiment. Session and anchor are host arguments."""

import json
import sys
from pathlib import Path

from .session import call
from .progress import record_stages
from .typed_tools import TYPED_TOOLS, register


def compact_traces(value):
    """Keep first crossings and scalar evidence in the tool context. Preserve full reports."""
    if isinstance(value, list):
        return [compact_traces(x) for x in value]
    if isinstance(value, dict):
        if "contact_steps" in value and isinstance(value.get("trace"), list):
            return {
                **{k: v for k, v in value.items() if k != "trace"},
                "omitted_trace_samples": len(value["trace"]),
            }
        return {k: compact_traces(v) for k, v in value.items()}
    return value


def serve(root, anchor):
    local = Path(__file__).resolve().parents[1] / ".local-bin/mcp"
    if local.is_dir():
        sys.path.insert(0, str(local))
    from mcp.server.fastmcp import FastMCP, Image

    class StrictTools(FastMCP):
        # FastMCP silently drops unknown keyword arguments. Reject typos such as
        # probe_radius instead of silently measuring with the default radius.
        async def list_tools(self):
            tools = await super().list_tools()
            for tool in tools:
                if tool.name in TYPED_TOOLS:
                    tool.inputSchema["additionalProperties"] = False
            return tools

        async def call_tool(self, name, arguments):
            if name in TYPED_TOOLS:
                tools = await self.list_tools()
                schema = next(t.inputSchema for t in tools if t.name == name)
                extra = set(arguments or {}) - schema["properties"].keys()
                if extra:
                    raise ValueError(
                        f"Unknown {name} fields {sorted(extra)}. "
                        f"Use {sorted(schema['properties'])}"
                    )
            return await super().call_tool(name, arguments)

    app = StrictTools("ArtiAgent")

    @app.tool()
    def generation(action: str, arguments: dict):
        """Read manual first. Virtual author(design, spec) uses isolated native bpy.
        Fabrication inputs, query, submit or revise(design, plan),
        edit_native(replace, optional plan), design, compile, verify, report.
        range_extent(witness_id) continues a reachable range path toward its first collision.
        assess_function(report_sha256, decision, rationale, uncertainties) records a client
        decision (pass/fail/inconclusive) against the current independent verification.
        Analysis includes order, contacts, gravity, play, search, replay, locality,
        coverage, bound, disassembly, retention_path, physical, coupled, preview.
        Refinement includes sector_candidates, apply_sector, stop_candidates, apply_stop, propose, repair, region_probe, expand_region, compare_design,
        optimize. Both stages support history, select(snapshot), fit, mobility, bearing,
        simulate. Prefer the named typed tools for C1 queries. Use query with domain
        source or build and op help for other queries. Pass {} when empty.
        Only verify rebuilds from frozen inputs."""
        with record_stages(root):
            response = call(root, anchor, action, arguments)
        result = response["result"]
        images = []
        if action in ("query", "author", "visual_pair") and result.get("image"):
            images = [result["image"]]
        elif action in ("compile", "verify"):
            images = [s for s in result.get("views", []) if s][:3]
            if result.get("visual_pair"):
                images.append(result["visual_pair"]["image"])
        content = [json.dumps(compact_traces(response), ensure_ascii=False)]
        for name in images:
            p = Path(name).resolve()
            if p.is_relative_to(root) and p.suffix == ".png" and p.is_file():
                content.append(Image(path=str(p)))
        return content

    @app.tool()
    def manual(reference: str = ""):
        """Read the contract and stage guides. Fabrication includes a references index.
        Pass one exact index key as reference to read that guide on demand."""
        return call(root, anchor, "manual", {"reference": reference})["result"]

    register(app, generation)
    app.run(transport="stdio")


if __name__ == "__main__":
    serve(Path(sys.argv[1]).resolve(), sys.argv[2])
