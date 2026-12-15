"""Typed front ends to the same audited actions available through generation()."""

from typing import Annotated, Literal

TYPED_TOOLS = (
    "joint_analysis",
    "joint_template",
    "snap_analysis",
    "local_geometry",
    "available_space",
    "existing_constraints",
    "section",
    "ray",
    "pair",
    "topology",
    "components",
    "fit",
    "bearing",
    "assembly_probe",
    "visual_pair",
    "assess_preference",
)
MCP_TOOLS = ("manual", "generation", *TYPED_TOOLS)


def register(app, run):
    # MCP and its Pydantic dependency are optional for non-server commands.
    from pydantic import Field

    Name = Annotated[str, Field(min_length=1)]
    Number = Annotated[float, Field(strict=True, allow_inf_nan=False)]
    Positive = Annotated[Number, Field(gt=0)]
    Nonnegative = Annotated[Number, Field(ge=0)]
    Offset = Annotated[int, Field(strict=True, ge=0)]
    Vector = Annotated[list[Number], Field(min_length=3, max_length=3)]
    Interval = Annotated[list[Number], Field(min_length=2, max_length=2)]
    Box = Annotated[list[Vector], Field(min_length=2, max_length=2)]
    Domain = Literal["source", "build"]
    Parts = Annotated[
        list[Name],
        Field(
            min_length=1,
            max_length=8,
            description="Distinct source module IDs or single-visual link names. For build use compiled part IDs.",
        ),
    ]
    Radial = Annotated[
        Vector | None,
        Field(
            description="Optional world vector defining local +X after projection perpendicular to the joint axis."
        ),
    ]

    def query(op, domain="source", **kwargs):
        args = {k: v for k, v in kwargs.items() if v is not None}
        return run("query", dict(op=op, domain=domain, **args))

    @app.tool()
    def visual_pair(before: Name, after: Name, joint: Name):
        """Guided C2 only. Compare two distinct compiled history snapshots in matched views of one joint. A/B order is randomized."""
        return run("visual_pair", dict(before=before, after=after, joint=joint))

    @app.tool()
    def assess_preference(
        pair_id: Name, choice: Literal["A", "B", "tie"],
        view: Literal["assembly", "joint", "side", "endpoint"],
        location: Name, reason: Name, suggestion: Name,
    ):
        """Judge the shown pair. Give a visible location, reason and a minimal change or keep suggestion. Advisory only."""
        return run("assess_preference", dict(
            pair_id=pair_id, choice=choice, view=view, location=location,
            reason=reason, suggestion=suggestion,
        ))

    @app.tool()
    def joint_template(family: Name | None = None, options: dict | None = None):
        """List C1 templates, or inspect a family's roles, dimensions in mm and C2 evidence needs."""
        data = {k:v for k,v in dict(family=family, options=options).items() if v is not None}
        return run("joint_template", data)

    @app.tool()
    def snap_analysis(joint: Name):
        """Inspect the latest compiled snap geometry, retained obstruction, strain, release and force evidence."""
        return run("snap_analysis", {"joint": joint})

    @app.tool()
    def joint_analysis(joint: Name):
        """Read the C1 evidence and candidate dimensions for a named source joint in a fabrication session. Screen proposals with C2."""
        return run("joint_analysis", {"joint": joint})

    @app.tool()
    def assembly_probe(
        part: Name,
        obstacle: Name,
        insert: Vector | None = None,
        close_insert: Vector | None = None,
        point_mm: Vector | None = None,
        normal: Vector | None = None,
        gap_mm: Positive | None = None,
    ):
        """Read-only C2 refinement probe. Compare access with and without an earlier loose print.
        Optionally supply point_mm, normal toward the cover and gap_mm together
        for a planar split. Test closing after seating the part. Vectors insert
        and close_insert point inward in world XYZ. No edits or approval."""
        args = dict(part=part, obstacle=obstacle, insert=insert, close_insert=close_insert,
                    point_mm=point_mm, normal=normal, gap_mm=gap_mm)
        return run("assembly_probe", {k: v for k, v in args.items() if v is not None})

    @app.tool()
    def local_geometry(joint: Name, radius_mm: Positive = 10, radial: Radial = None):
        """Measure source stock and editable volumes in a cube of half-width radius_mm around a joint. Local +Z follows the joint axis."""
        return query("local_geometry", joint=joint, radius_mm=radius_mm, radial=radial)

    @app.tool()
    def available_space(
        joint: Name,
        radius_mm: Positive = 10,
        probe_radius_mm: Positive = 1,
        start_mm: Nonnegative = 0,
        radial: Radial = None,
    ):
        """Probe six local directions at rest with a cylinder of radius probe_radius_mm. The scalar distances must satisfy 0 <= start_mm < radius_mm (end distance)."""
        return query(
            "available_space",
            joint=joint,
            radius_mm=radius_mm,
            probe_radius_mm=probe_radius_mm,
            start_mm=start_mm,
            radial=radial,
        )

    @app.tool()
    def existing_constraints(
        joint: Name,
        translation_mm: Positive = 1,
        rotation_deg: Annotated[Positive, Field(le=180)] = 3,
        radial: Radial = None,
    ):
        """Probe 12 signed rigid paths from rest. A blocked path says nothing about other paths or coupled escape."""
        return query(
            "existing_constraints",
            joint=joint,
            translation_mm=translation_mm,
            rotation_deg=rotation_deg,
            radial=radial,
        )

    @app.tool()
    def section(
        parts: Parts,
        origin_mm: Vector,
        direction: Vector,
        domain: Domain = "source",
        box_mm: Box | None = None,
        offset: Offset = 0,
    ):
        """Intersect meshes with a plane at world XYZ origin_mm with nonzero normal direction. Optional clipping box is [minXYZ,maxXYZ] in world mm. Offset pages segments."""
        return query(
            "section",
            domain,
            parts=parts,
            origin_mm=origin_mm,
            direction=direction,
            box_mm=box_mm,
            offset=offset,
        )

    @app.tool()
    def ray(
        parts: Parts,
        origin_mm: Vector,
        end_mm: Vector,
        domain: Domain = "source",
        offset: Offset = 0,
    ):
        """Intersect solids with a finite segment from origin_mm to end_mm in assembled world XYZ mm. Offset pages hits."""
        return query(
            "ray",
            domain,
            parts=parts,
            origin_mm=origin_mm,
            end_mm=end_mm,
            offset=offset,
        )

    @app.tool()
    def pair(
        parts: Annotated[list[Name], Field(min_length=2, max_length=2)],
        domain: Domain = "source",
    ):
        """Global overlap or gap for two distinct source modules (or single-visual links) or compiled build parts."""
        return query("pair", domain, parts=parts)

    @app.tool()
    def topology(parts: Parts, domain: Domain = "source", offset: Offset = 0):
        """Inspect watertightness and offending edges, including rejected build meshes."""
        return query("topology", domain, parts=parts, offset=offset)

    @app.tool()
    def components(parts: Parts, domain: Domain = "source", offset: Offset = 0):
        """Locate disconnected solid components. Offset pages components."""
        return query("components", domain, parts=parts, offset=offset)

    @app.tool()
    def fit(
        shaft_mm: Positive,
        gap_mm: Interval,
        shaft_error_mm: Interval,
        bore_error_mm: Interval,
        max_bore_mm: Positive | None = None,
    ):
        """Size concentric cylinders. Supply nominal shaft diameter, desired radial gap [low,high], signed actual-minus-nominal diameter error ranges and optional actual bore diameter cap. All in mm."""
        return run(
            "fit",
            {
                "shaft_mm": shaft_mm,
                "gap_mm": gap_mm,
                "shaft_error_mm": shaft_error_mm,
                "bore_error_mm": bore_error_mm,
                "max_bore_mm": max_bore_mm,
            },
        )

    @app.tool()
    def bearing(
        spans_mm: Annotated[list[Positive], Field(min_length=1)],
        radial_gaps_mm: Annotated[list[Nonnegative], Field(min_length=1)],
        error_mm: Nonnegative,
        min_gap_mm: Nonnegative,
        landmark_mm: Nonnegative,
        tolerance_mm: Nonnegative,
    ):
        """Compare spans and gaps of two ideal engaged guides. Use radial gap uncertainty error_mm, required min_gap_mm, axial landmark distance from midpoint and allowable transverse drift tolerance_mm."""
        return run(
            "bearing",
            {
                "spans_mm": spans_mm,
                "radial_gaps_mm": radial_gaps_mm,
                "error_mm": error_mm,
                "min_gap_mm": min_gap_mm,
                "landmark_mm": landmark_mm,
                "tolerance_mm": tolerance_mm,
            },
        )
