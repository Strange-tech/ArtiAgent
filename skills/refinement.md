# C2 · Counterexample-guided refinement

## Closed-loop tracking

Read the declared driver and outputs. Separate motion during gravity settling from response to applied effort. Compare actual and expected increments at the measured driver position. Inspect `mechanism_tracking` IDs with `locate_witness` and `replay`. A timeout or a measurement alone does not justify a geometric repair. When a verified response contradicts the task, inspect the physical transmission chain and clearances before adding stops. After an edit, run a fresh verification. Replaying a saved frame only reproduces the earlier measurement.

## Pairwise visual preference

When a guided compile returns `visual_pair`, inspect the attached sheet before editing. The two rows show complete assemblies under matched cameras, neutral material and lighting. A is on top and B below. Their order is randomized. The endpoint is a prescribed pose. Look at the whole product, then the joint from the side and oblique views. Check contour continuity, how the joint meets the body, proportion, consistency of edge treatment, and unnecessary visual complexity. Judge only visible differences. Ignore rendering artifacts and diagnostic colors.

Call `assess_preference(pair_id, choice, view, location, reason, suggestion)` with exactly `A`, `B` or `tie`. Use a view listed on that sheet, a specific part and edge or region, visible evidence, and the smallest change worth testing. A tie is useful. State what you compared and what to leave alone. Do not invent a defect to justify a vote. For an unavailable image request a fresh pair or report the gap. Never derive a choice from a numerical appearance score.

Use `visual_pair(before, after, joint)` with two distinct compiled snapshot IDs from history to compare other finalists or another joint. Put the incumbent in before. Inspect the returned recommendation after voting. Visual preference can break a physical tie even when a silhouette metric increases. Preserve functional faces, travel, stops, assembly and manufacturing evidence. Use the existing edit and compile tools for a justified local trial. Do not create redundant variants just to get a vote. A vote never changes the active geometry. To return to an earlier draft use `select` with its snapshot. Independently verify the final choice.

## Assembly and neighbouring parts

For `review_print_strategy`, compare the final plate findings with the alternate trial layouts. If a conflict persists, compare a feasible change of unit boundaries or local geometry within the design permissions. A grouping change requires an explicit assembly order and renewed verification of fit, access, retention and motion. Use `revise` and `compile` to compare alternatives, then `verify` the selected candidate independently. Keep the evidence for rejected layouts. Do not trade manufacturing failures against a better appearance or fewer warnings.

You choose which design to try and whether to keep it. The refinement tools supply measurements,
experiments and optional editing tools. No fixed order of repair strategies is
required. Preserve intended travel, the assembled appearance and the other
functions. A joint failure may be better solved at a neighbouring part.

For an obstructed installation, read `manual(reference="assembly_strategies")`,
the assembly diagnostics and `refinement.installation`. Compare plausible changes
to access, sequence, surrounding stock, closure or mechanism. Consider existing
seams and removable covers. For loose parts, `assembly_probe` can test a proposed
split without editing the design. An internal button may fit from behind with
the back cover off. Test closing the cover with the button seated too.

Use `inputs.active_edit_region` for the affected link. Probe results never
authorize extra edits. Explain the evidence, choice and tradeoff in `plan.design`.
Use `revise` or `edit_native` to implement your choice, then compile and inspect
the complete sequence, fastening, all required travel and matching exterior
views. Verify the selected candidate independently. For the off-axis `repair`
tool, retrying straight insertions is opt-in via `replan=true`.

## Motion

Match the counterexample to the operating state. If a loose fastener migrates during adjustment, check that the guide and stops remain engaged until the user secures it. If the clamp bottoms before faces meet, change the bearing stack or blind depth. For inadequate predicted holding torque, inspect the usable friction radius and load path before changing the mechanism. Repeat under the same load assumptions. Missing preload calibration alone cannot distinguish alternative designs. Keep cold-start and repeated-use evidence separate.

Check `physical_simulation.cross_joint` after full verification. A completed drive can coexist with release elsewhere. Inspect the passive joint extrema, their cycle and frame, and the cycle-end movement of each connector in its own receiver frame. Review incomplete trials separately. Compare repeated starts at the same phase. If hardware migrates, consult `manual(reference="retention_strategies")` and check whether the mating stops still overlap. Use the same driving schedule after revision.

Start with the C2 witness, the target motion and the current geometry. Read `manual(reference="local_repair")` for stop repairs. Compare ways of changing the existing contact feature. Inspect the nominal pose, the escape pose, and the same outer views before and after each promising edit. Preserve the original opening and the part attachment. Hand the exported geometry back to C2 for independent verification.

For an observed axial overshoot after a complete sweep, try generation(action="stop_candidates", arguments={"joint":"…","side":"lower","target":"…"}). Target is a grounded parent print. The host screens small attached pads for nominal clearance and interception. Inspect appearance and insertion before using one. To try it, call apply_stop with the same joint, side, target and a zero-based index, then compile. This edits the current recipe. Use history and select for rollback. If no pad fits, do not force one. These actions are unavailable in the C2-only control.

For a bounded rotary joint with facing stock, especially one that turns freely, sector_candidates(joint,parent,child) searches for a moving tab and matching recessed angular track. Supply print names. Inspect the attached stock, slot depth, remaining wall and insertion direction. A blind groove can trap the tab during assembly. Use apply_sector with the same names and a zero-based index only for a promising proposal. Recompile, inspect both stops and test detours. Alternative geometry is welcome. These actions are unavailable in the C2-only control.

A compiled motion path can carry a witness_id in the witnesses array. Entries with measurement_only=true are observations for replay. Report their deviations numerically. Do not initiate a repair on that basis alone. Prioritize intended travel, assembly and appearance.

Use generation(action="locate_witness", arguments={"witness_id":"..."}) for the joint, source pose, path and original build. On the originating revision, propose or repair accepts the same single argument and chooses a parent-side edit target. Inspect any proposal and preserve intended travel. When no automatic edit fits, revise local geometry using the evidence. After compiling a changed candidate, call replay with the original witness_id. Record clear, blocked or unknown and finish with one fresh verify on the selected recipe.
On the originating geometry edit_native accepts witness_id alongside replace and an optional plan. This records which counterexample motivated a native Blender edit.

Independent search can return two scopes. A fixed_group witness moves the child subtree with its assigned hardware. A free_hardware witness also moves one named connector independently. Keep the latter as a diagnostic unless you can establish an operating cause. Both paths can be replayed by ID. A finite search with no violation supplies no upper bound.

Keep the original mechanism when the only request is `measure_coupons_keep_design`.
Respect the evidence class of each diagnostic. If the host must supply a
matching profile or specimen measurements, identify the missing data. Preserve
the digital result and any independent geometry issues in the same report.
Revisit assembly strategy or geometry for specific geometric, process or
operating conflicts. A new mechanism must retain target travel, appearance and
a supported assembly route.
