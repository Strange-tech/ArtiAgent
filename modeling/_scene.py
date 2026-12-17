"""Trusted Blender process. Rebuild the scene from sanitized STL files only."""

import sys
from pathlib import Path

import bpy
from mathutils import Vector


def frame_assembly(scene, parts):
    """Frame the whole rest pose for both the saved viewport and a camera render."""
    points = [obj.matrix_world @ Vector(corner) for obj in parts for corner in obj.bound_box]
    lo, hi = (Vector(map(fn, zip(*points))) for fn in (min, max))
    center, span = (lo + hi) / 2, (hi - lo).length
    direction = Vector((.82, -1., .60)).normalized()
    angle = (-direction).to_track_quat("-Z", "Y")
    camera = bpy.data.cameras.new("Assembly")
    camera.type = "ORTHO"
    camera.ortho_scale = 1.12 * span
    camera.clip_end = 10 * span
    scene.camera = bpy.data.objects.new("Assembly camera", camera)
    scene.collection.objects.link(scene.camera)
    scene.camera.location = center + direction * (2 * span)
    scene.camera.rotation_euler = angle.to_euler()
    scene.render.resolution_x = scene.render.resolution_y = 1600
    for name, offset, power in (("Key", (.7, -1, 1.4), 48), ("Fill", (-1, -.3, .6), 20),
                                ("Rim", (.3, 1, 1), 36)):
        light = bpy.data.lights.new(name, "AREA")
        light.energy, light.size = power * span ** 2, span
        obj = bpy.data.objects.new(name, light)
        scene.collection.objects.link(obj)
        obj.location = center + Vector(offset) * span
        obj.rotation_euler = (center - obj.location).to_track_quat("-Z", "Y").to_euler()
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type != "VIEW_3D":
                continue
            space = area.spaces.active
            space.clip_end = max(space.clip_end, 10 * span)
            space.overlay.show_extras = False
            space.overlay.show_floor = False
            space.shading.color_type = "MATERIAL"
            view = space.region_3d
            view.view_perspective = "ORTHO"
            view.view_location = center
            view.view_rotation = angle
            view.view_distance = 1.12 * span
    bpy.ops.object.select_all(action="DESELECT")


root = Path.cwd()
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"
scene.unit_settings.scale_length = 0.001
scene.unit_settings.length_unit = "MILLIMETERS"
args = sys.argv[sys.argv.index("--") + 1 :]
colors = []
if args[:1] == ["--colors"]:
    colors, args = args[1].split(","), args[2:]
parts = []
for index, name in enumerate(args):
    result = bpy.ops.wm.stl_import(
        filepath=str(root / (name + ".stl")),
        forward_axis="Y",
        up_axis="Z",
        use_scene_unit=False,
    )
    if "FINISHED" not in result:
        raise RuntimeError("Cannot load " + name)
    bpy.context.object.name = name
    parts.append(bpy.context.object)
    if colors:
        rgb = bytes.fromhex(colors[index % len(colors)].lstrip("#"))
        mat = bpy.data.materials.new(name)
        mat.diffuse_color = (*((c / 255) ** 2.2 for c in rgb), 1.)
        bpy.context.object.data.materials.append(mat)
if colors:
    bpy.context.view_layer.update()
    frame_assembly(scene, parts)
if "FINISHED" not in bpy.ops.wm.save_as_mainfile(filepath=str(root / "model.blend")):
    raise RuntimeError("Cannot save editable scene")
(root / "blender-version.txt").write_text(bpy.app.version_string)
