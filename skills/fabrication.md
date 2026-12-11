# C2 · Physical validation

Read inputs and preflight. Preserve every source link, scale, intended axis and non-target function. Respect per-link edit windows and fixed process settings. If an immutable collision blocks the task report the affected pair and pose. No implicit material deformation.

Submit `{"design":"<complete design.py text>","plan":{...}}` with the following editable fields. Revise accepts the same shape. Use edit_native with replace (pairs of unique old and new strings) and optional plan for small changes.

- `parts` maps each print selector to the source link it follows during a prescribed sweep. This mapping grants no physical restraint. Model all fasteners explicitly.
- `interfaces` covers moving mating pairs. Use the frozen gap interval in each entry, e.g. `{"parts":["arm","axle"],"gap_mm":[0.15,0.8]}` only if the contract specifies that interval. Whole-pair minimum distance may occur away from the bore.
- `assembly` lists each print once. Start with `{"part":"base"}`. Following steps specify an inward insertion direction. For a threaded step use e.g. `{"part":"screw","insert":[1,0,0],"thread":{"receiver":"bracket","origin_mm":[0,20,10],"lead_mm":2.5,"turns":6,"hand":"right"}}`. Use actual lead, handedness and sufficient withdrawal travel. Check reverse clearance. Use order to investigate alternate routes, then submit and recheck the chosen sequence.
- `fused` maps a fixed child link to its monolithic output. Combine its actual visuals with the parent. If provided, include the local bridge asset from region_policy as extra stock and check connectivity. Omit redundant separate prints. Inspect the returned policy for the exact asset.
- Optional `pins` lists plain pin part and axis for direct probes. Optional `print_rotation_deg` maps selectors to extrinsic XYZ bed rotations. `design` records rationale and uncertainty as text.

Compile incrementally. Inspect report, failed parts and collisions among successful parts. Use `query` with domain build for pair, components, topology, ray, section and renderings. Check the revision before relying on results. Preserve earlier useful snapshots.

Check required travel, coupled trajectories and unintended play separately. Search finds lower bounds. A bound needs explicit assumptions and a successful enclosure. Keep inconclusive results unknown. Intentional removal (disassembly) and passive loss in service (retention_path or physical) have different inputs. Forced unscrewing is insufficient evidence of accidental release.

Run verify for the selected final recipe within the host budget. This rebuilds from frozen input. Report the candidate, audit head, failed and unknown checks, source preservation and any untested loads, fit, wear, bed adhesion, support removal or slicing. Never claim print readiness from only these checks.

### Joint function assessment

Judge whether the joint serves the user's stated purpose. First check that the parts can be assembled and that the required travel is reachable. Respect explicit hard limits such as keeping a lid out of a neighboring part. For approximate target angles, judge the effect of play or overtravel on normal use, end position and appearance. A small overshoot of an ordinary support can be acceptable. A nominal 90-degree lid that swings to 180 degrees and loses its stop is a functional failure. The same angle difference can matter differently for a precision indexer.

Use C2's measured angles and distances. Distinguish a first threshold crossing from the end of reachable motion. If severity matters, call range_extent with the witness_id and report the last reachable angle, any collision bracket, and its path scope. Inspect every required joint and plausible alternative paths. When missing evidence could change the decision, choose inconclusive. State what would resolve it. Assess nominal function separately from print variability, loaded behavior, and the strict C2 checks. Record the decision and its evidence with assess_function after verify.
