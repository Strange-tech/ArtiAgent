"""Trusted Blender process. Rebuild the scene from sanitized STL files only."""

import sys
from pathlib import Path

import bpy

root = Path.cwd()
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"
scene.unit_settings.scale_length = 0.001
scene.unit_settings.length_unit = "MILLIMETERS"
for name in sys.argv[sys.argv.index("--") + 1 :]:
    result = bpy.ops.wm.stl_import(
        filepath=str(root / (name + ".stl")),
        forward_axis="Y",
        up_axis="Z",
        use_scene_unit=False,
    )
    if "FINISHED" not in result:
        raise RuntimeError("Cannot load " + name)
    bpy.context.object.name = name
if "FINISHED" not in bpy.ops.wm.save_as_mainfile(filepath=str(root / "model.blend")):
    raise RuntimeError("Cannot save editable scene")
(root / "blender-version.txt").write_text(bpy.app.version_string)
