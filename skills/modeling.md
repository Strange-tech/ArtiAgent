# Native Blender modeling

Use the assigned ArtiAgent MCP tools `manual` and `generation`. Read the current guides with `manual()`. Pass an action and an arguments object to `generation`. Write only modeling source, joint specifications and editable plan data through those tools. Keep the source, permissions and checks frozen. No shell, downloads, external helpers, private paths, replacement validators or file I/O in a design. Report missing capabilities.

Both stages use assembled rest coordinates, millimetres, Z up. Write a Python source string defining `build(part)`. Each invocation starts a new isolated Blender process and must return one linked mesh object. Apply booleans and modifiers. Update the view layer before reading world transforms. Do not export files. Imports are limited to bpy, bmesh, math, mathutils, itertools, functools and collections. Keep source below 500 KB. Preserve the reference silhouette, symmetry and functional features. Use shared dimensions for mating surfaces and overlap solids before union.

## Virtual objects

Call `author` with `design` (the model.py source string) and `spec`. The optional backend value is bpy. Use one closed connected mesh per link. Give every joint a parent, child, unique name, type, rest origin in mm and nonzero axis. Angular limits use radians and prismatic limits use mm. Example spec:

```json
{"links":["base","arm"],"joints":[{"name":"pivot","type":"revolute","parent":"base","child":"arm","origin_mm":[0,0,4],"axis":[0,0,1],"limits":[-1,1]}]}
```

Inspect the returned geometry and motion checks. Use query on the prepared source, gravity with an explicit density, and history or select(snapshot) to recover an earlier candidate. A successful virtual joint only defines intended motion. The host freezes the chosen prepared source separately for fabrication.

## Physical parts

Read inputs first. The host provides `asset("body_0_0")` etc as fresh mesh objects already in world coordinates. Use the names in inputs.assets. Preserve every required visual. Combine source stock and local edits in `design.py`. Each printed part has its own build selector. Keep the print rotation separate from the assembled pose. Use only the plan fields and tests described in the fabrication guide.
