# Assembly strategies · 找到可执行的装配顺序

Start at the seated assembly. Identify a removable last part, temporarily omit it and repeat. Reverse the order to propose installation. Check each step against the parts already installed. A removable part in isolation can become trapped by an earlier step. Also allow space for fingers, fixtures and tools, which ordinary mesh sweeps do not include.

## Choose a route

| Strategy | When useful | Design questions |
| --- | --- | --- |
| Straight insertion 轴向穿入 | Pin, sleeve, keyed slide | Can the entire loose part approach from either end? Include its head, entry lead-in, seating depth and later withdrawal if needed. |
| Translate and turn 绕障装入 | Obstructed approach or keyed capture | Which pose clears the lip? Can the part rotate after entering? Could normal travel return it to the release pose? |
| Threaded insertion 螺旋旋入 | Accessible removable closure or clamp | Can the thread start at the right phase, turn through all neighbours and seat before bottoming? Is the receiver already supported? |
| Split housing 分体包覆 | Both axial paths obstructed | Seat the journal laterally, then close the second half. Check the bridge and its fastener last. Keep seams clear of running surfaces. |
| Snap assembly 弹性卡入 | A compliant arm has room to open and recover | Size lead-in, contact slope, arm travel, recovery pocket and retained overlap. Identify the bending member and its layer orientation. |
| Print in place 原位打印 | Captive geometry with no practical insertion route | Verify separable shells, gap through every layer, overhangs and trapped supports. Check that the host permits a shared print pose and this fabrication sequence. |

For snaps, keep rigid path failures visible. State the required deformation and validation needed. If the task requires a verified rigid route, compare a split closure. For print in place, separate plating and rigid insertion checks may be incompatible. Never fabricate a passing assembly order, merge moving links, or silently drop a required check.

## Encode the order in the current tool

Each `plan.assembly` item names one printed part. The first item establishes the starting piece. Later `insert` vectors point **inward** in assembled world coordinates. They are independent of bed rotations. Use `order` for supported candidate sequences and submit the selected order for rechecking. A bounded search can miss feasible sequences.

Example for a laterally seated hub followed by a pin from the negative X side, with an end closure entering from above. Adapt all names and directions to actual geometry.

```json
[
  {"part":"frame"},
  {"part":"hub","insert":[0,0,-1]},
  {"part":"axle","insert":[1,0,0]},
  {"part":"keeper","insert":[0,0,-1]}
]
```

For a detour, `route` uses the **withdrawal** convention. Starting seated, the example below lifts the part 4 mm, then checks an unobstructed exit along +X. Reverse that path to install. The stated `insert` represents the final approach. A segment can also specify world `axis`, `pivot_mm` and `angle_deg`. Use actual dimensions and recheck the entire sweep.

```json
{"part":"keeper","insert":[0,0,-1],"route":{"segments":[{"shift_mm":[0,0,4]}],"exit":[1,0,0]}}
```

For screws use `thread` as in the fabrication guide. Install the receiver first. The seated screw follows its receiver for the prescribed sweep. Specify the actual axis, origin, handedness, turns and lead per revolution. Lead equals pitch times the number of starts. Model mating helices, entry relief and sufficient end clearance. The checker reverses the helix from the seated pose and checks the remaining approach from the released pose. Tool access, torque and passive loosening still need separate evidence.

## Repair the obstructed step

Identify the first known obstruction and its neighbours. Try swapping order, reversing approach, moving a detachable stop later or changing the accessible side. If geometry must change, compare a recessed closure with a split seat before requesting more space. Recheck all installation paths, retention and operating travel. For compliant or captive alternatives, consult `manual(reference="fdm_design_priors")` and report the unsupported steps.
