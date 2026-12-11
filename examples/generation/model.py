"""Two-link teaching example. The arm can slide off its post."""

import bpy


def cylinder(radius, height, z):
    bpy.ops.mesh.primitive_cylinder_add(
        vertices=48, radius=radius, depth=height, location=(0, 0, z)
    )
    return bpy.context.object


def combine(body, tool, operation):
    mod = body.modifiers.new("joint", "BOOLEAN")
    mod.operation, mod.solver, mod.object = operation, "EXACT", tool
    bpy.context.view_layer.objects.active = body
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(tool, do_unlink=True)
    return body


def build(part):
    if part == "base":
        return combine(cylinder(15, 3, 1.5), cylinder(4, 13, 8.5), "UNION")
    if part == "arm":
        bpy.ops.mesh.primitive_cube_add(size=1, location=(16, 0, 8))
        arm = bpy.context.object
        arm.dimensions = (46, 18, 8)
        bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
        return combine(arm, cylinder(4.5, 12, 8), "DIFFERENCE")
    raise ValueError(part)
