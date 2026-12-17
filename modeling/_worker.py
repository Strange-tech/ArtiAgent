"""Runs inside a private Blender sandbox, once per requested part."""

import sys
from pathlib import Path

import bpy

if sys.platform != "win32":
    import resource

    resource.setrlimit(resource.RLIMIT_FSIZE, (32 << 20, 32 << 20))
    resource.setrlimit(resource.RLIMIT_CPU, (150, 155))
root = Path.cwd()
sys.dont_write_bytecode = True
bpy.ops.wm.read_factory_settings(use_empty=True)
sys.path.insert(0, str(root))
from _boolean_probe import Probe

probe = Probe(draft=(root / "draft").exists())
probe.install()


def asset(name):
    if not isinstance(name, str) or not name.isidentifier():
        raise ValueError("Expected frozen mesh identifier")
    path = root / "inputs" / (name + ".stl")
    if not path.is_file():
        raise ValueError("Unknown source asset: " + name)
    result = bpy.ops.wm.stl_import(filepath=str(path), forward_axis="Y", up_axis="Z")
    if "FINISHED" not in result:
        raise ValueError("Could not import " + name)
    probe.asset(bpy.context.object, name)
    print("AA_ASSET", name)
    return bpy.context.object


scope = dict(asset=asset, __name__="model")
exec(compile((root / "candidate.py").read_text(encoding="utf-8"), "candidate.py", "exec"), scope)
obj = scope["build"]((root / "part.txt").read_text())
if not isinstance(obj, bpy.types.Object) or obj.type != "MESH":
    raise ValueError("build(part) must return one linked Blender mesh object")
bpy.ops.object.select_all(action="DESELECT")
obj.hide_set(False)
obj.hide_select = False
obj.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.context.view_layer.update()
if list(bpy.context.selected_objects) != [obj]:
    raise ValueError("Cannot isolate returned object")
probe.pending(obj)
result = bpy.ops.wm.stl_export(
    filepath=str(root / "result.stl"),
    export_selected_objects=True,
    apply_modifiers=True,
    ascii_format=False,
    use_scene_unit=False,
    forward_axis="Y",
    up_axis="Z",
)
if "FINISHED" not in result:
    raise RuntimeError("Failed to export part")
