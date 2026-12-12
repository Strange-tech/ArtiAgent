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

Each `plan.assembly` item installs one build unit, either a loose print or a group declared with `print_with`. The first item establishes the starting piece. Later `insert` vectors point **inward** in assembled world coordinates. They are independent of bed rotations. Use `order` for loose prints and submit the selected order for rechecking. Replay co-printed units intact. A bounded search can miss feasible sequences.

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

Identify the obstructed part and the earlier print in its way. Compare the
likely cause and tradeoffs. A cover installed too early may only need another
order. A captive shoulder may call for a rear opening, a removable bezel,
a different connector or an allowed co-print. Preserve the intended guide,
stop and retention features. For compliant or captive alternatives, consult
`manual(reference="fdm_design_priors")` and report unsupported steps.

### Example • internal push button

On a current compiled build, inspect a section through the button and the
housing. Use actual print names and measured world coordinates. These example
values describe one trial plane, with no implied process clearance.

```python
assembly_probe(part="key", obstacle="case", close_insert=[0, 0, -1])
assembly_probe(part="key", obstacle="case", point_mm=[0, 0, 0],
               normal=[0, 0, 1], gap_mm=0.2)
```

- Compare `intact` with `without_obstacle`. The latter holds all other earlier
  prints in place. If another rail still blocks access, investigate that rail.
  The probe uses the explicit route or a straight approach. Optional `insert`
  tests a different straight approach. It runs no automatic detour search.
- Without a plane, `closure` moves the entire blocker back in after seating
  the key. Specify `close_insert` if the blocker was the original base.
- With a plane, the normal points toward the proposed cover. A centred trial
  gap separates the two sides. `with_base` retests the key. `closure` returns
  the cover along the negative normal or a supplied inward `close_insert`.
  It is conditional on seating the key. Inspect both component counts and
  `seam.outside_edit_region_mm3`. Check any out-of-scope material against
  the host policy. The proposed seam grants no edit permission.
- Only select individual loose, non-threaded prints. The probe omits tools,
  deformation, fasteners and steps outside the tested pair. Use the complete
  C2 replay to evaluate actual build units and threads.

If choosing a split, derive both prints from the original housing. A possible
mapping is `{"base":"housing","cover":"housing","key":"button"}`. Keep the
button's original axis and stroke. Hide the seam on an existing edge where
possible. Include real locating and fastening features, their access and all
assembly steps. One shared owner supplies nominal motion only. Verify the
closure stays attached and the button still moves after fastening. Report any
missing evidence, including ambiguities in the hardware inventory.
