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

Preserve the designed silhouette. Let the slicer generate removable supports for ordinary overhangs. Keep circular housings round and avoid trimming, flattening or beveling a part solely to save support material unless the task explicitly requires support-free printing. If support would obstruct a moving interface, try a different print orientation or support placement first.

Read inputs first. The host provides `asset("body_0_0")` etc as fresh mesh objects already in world coordinates. Use the names in inputs.assets. Preserve every required visual. Combine source stock and local edits in `design.py`. Each printed part has its own build selector. Keep the print rotation separate from the assembled pose. Use only the plan fields and tests described in the fabrication guide.

Apply each critical Boolean with `bpy.ops.object.modifier_apply` so C1 can record its inputs and output. Read `c1_booleans[part].focus` after compilation. Follow the caller lines to the first damaging operation. For a union that loses the main body, inspect operand order, coplanar faces and actual overlap before adding later features. A draft stops that part if a union collapses source stock to an empty mesh or a coordinate plane. Review other observations in context. Later cleanup can resolve transient topology issues.

For per-step measurements call `generation(action="query", arguments={"domain":"build","op":"booleans","parts":["body"],"offset":0})`. Each page holds up to eight records. Check `current` before editing. Retention estimates overlap with each frozen asset in assembled coordinates. `@operand` refers only to the initial operand. A null fraction means that the estimate is unavailable. Pending modifiers receive one combined observation. Direct mesh edits have no individual Boolean trace.

After cutting, read local_cut_quality. The host compares the finished stock with the frozen input. Inspect patch bounds, measured chord and possible Boolean caller lines. A tapered edge and a parallel-sided remnant need different treatment. A source overlap on new hardware does not establish who removed material. Preserve necessary stock by following the motion envelope or redesigning the transition. Trim a nonfunctional remnant completely if appropriate. Keep the intended stop and appearance. The measurement is a lead for inspection, never a global wall rule.
