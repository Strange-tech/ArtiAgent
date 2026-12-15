"""Monolithic realization of fixed URDF edges. Never infer attachment from contact."""

from .preflight import link_body
from .material import material_components
from .solids import solid, overlap


def groups(source, plan):
    parts = plan["parts"]
    fused = plan.get("fused", {})
    if not isinstance(fused, dict):
        raise ValueError("fused maps fixed child links to physical part names")
    parents = {
        j["child"]: j["parent"]
        for j in source.get("joints", [])
        if j["type"] == "fixed"
    }
    if (
        set(fused) - parents.keys()
        or set(fused) & set(parts.values())
        or set(fused.values()) - parts.keys()
    ):
        raise ValueError(
            "Only a fixed child may be represented by its parent's physical part"
        )
    if set(parts.values()) | set(fused) != set(source["links"]):
        raise ValueError("Cover all source links, including fixed ones")
    result = {k: [k] for k in set(parts.values())}
    for k, part in fused.items():
        parent = parents[k]
        if (parent in fused and fused[parent] != part) or (
            parent not in fused and parts[part] != parent
        ):
            raise ValueError(
                "Fused output must belong to the fixed parent or its monolithic ancestor"
            )
        result[parts[part]].append(k)
    return result


def check_fixed(work, source, plan, meshes):
    rows = []
    for j in source.get("joints", []):
        if j["type"] != "fixed":
            continue
        a, b = j["parent"], j["child"]
        part = plan.get("fused", {}).get(b)
        row = dict(
            stage="fixed_joint",
            joint=j["name"],
            links=[a, b],
            part=part,
            status="unknown",
        )
        if part is None:
            row.update(
                reason="Separate parts need a verified fastener or bond. A fixed URDF label or touching faces do not establish attachment."
            )
        elif part not in meshes:
            row.update(reason="Missing fused output")
        else:
            try:
                body = solid(meshes[part])
                counts = len(material_components(body))
                volumes = {
                    k: overlap(body, link_body(work, source["links"][k]))
                    for k in (a, b)
                }
                row.update(
                    status="pass"
                    if counts == 1 and min(volumes.values()) > 1e-7
                    else "fail",
                    material_components=counts,
                    retained_material_mm3=volumes,
                    scope="One printable solid with material from both links. Check preservation separately. Strength and durability unverified.",
                )
            except (ValueError, RuntimeError) as exc:
                row.update(status="fail", reason=str(exc))
        rows.append(row)
    return rows


def verify_attachments(report, meshes, plan, source):
    """Resolve separate fixed joints from installation, geometric and passive evidence.

    A positive result is a finite, unloaded retention screen, never a stiffness or
    load rating. Do not weld parts or count the task's "fixed" label as evidence.
    """
    from .attachment import inspect_attachment

    fixed = {j["name"]: j for j in source["joints"] if j["type"] == "fixed"}
    for row in report["checks"]:
        if row["stage"] != "fixed_joint" or row.get("part") is not None:
            continue
        joint = fixed[row["joint"]]
        try:
            result = inspect_attachment(report, meshes, plan, source, joint)
        except (KeyError, ValueError, TypeError, IndexError, ArithmeticError, RuntimeError) as exc:
            result = dict(status="unknown", reason=f"Attachment probe unavailable: {exc}")
        row.update(result)
