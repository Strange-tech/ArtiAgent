# C2 · Physical validation

Read inputs and preflight. Preserve every source link, scale, intended axis and non-target function. Respect per-link edit windows and fixed process settings. If an immutable collision blocks the task report the affected pair and pose. No implicit material deformation.

Submit `{"design":"<complete design.py text>","plan":{...}}` with the following editable fields. Revise accepts the same shape. Use edit_native with replace (pairs of unique old and new strings) and optional plan for small changes.

- `parts` maps each print selector to the source link it follows during a prescribed sweep. This mapping grants no physical restraint. Model all fasteners explicitly.
- `interfaces` covers moving mating pairs. Use the frozen gap interval in each entry, e.g. `{"parts":["arm","axle"],"gap_mm":[0.15,0.8]}` only if the contract specifies that interval. Whole-pair minimum distance may occur away from the bore.
- `assembly` lists each print once. Start with `{"part":"base"}`. Following steps specify an inward insertion direction. For a threaded step use e.g. `{"part":"screw","insert":[1,0,0],"thread":{"receiver":"bracket","origin_mm":[0,20,10],"lead_mm":2.5,"turns":6,"hand":"right"}}`. Use actual lead, handedness and sufficient withdrawal travel. Check reverse clearance. Use order to investigate alternate routes, then submit and recheck the chosen sequence.
- `fused` maps a fixed child link to its monolithic output. Combine its actual visuals with the parent. If provided, include the local bridge asset from region_policy as extra stock and check connectivity. Omit redundant separate prints. Inspect the returned policy for the exact asset.
- Optional `pins` lists plain pin part and axis for direct probes. Optional `print_rotation_deg` maps selectors to extrinsic XYZ bed rotations. `design` records rationale and uncertainty as text.
- When the contract supplies `joint_use`, include `joint_operations` keyed by the exact required joint names. Each entry needs `protocol` and `operation` (a short description of the user's actions). For a threaded clamp include `fastener` with the exact printed screw selector matching its assembly thread step. Otherwise omit that field. Choose `free_motion` for free movement, `release_adjust_lock` for loosening, moving and securing, `friction_hold` for moving against persistent drag, or `positive_lock` for mechanical engagement. Preserve the source range and the requested positions. Describe how the parts take up any clearance. Leave friction, force and torque measurements to the host.

Compile incrementally. Inspect report, failed parts and collisions among successful parts. Use `query` with domain build for pair, components, topology, ray, section and renderings. Check the revision before relying on results. Preserve earlier useful snapshots.

For a rejected mesh, compare C2's `stock_diagnosis` in the render blocker with C1's `c1_booleans` trace. Check the original span, the largest surviving closed solid and the fraction of original material in all closed solids. Inspect the earliest suspect operation before patching a surface. Unresolved fragments or ambiguous source ownership can prevent a meaningful volume comparison. Always verify the final export independently.

Check required travel, coupled trajectories and unintended play separately. Search finds lower bounds. A bound needs explicit assumptions and a successful enclosure. Keep inconclusive results unknown. Intentional removal (disassembly) and passive loss in service (retention_path or physical) have different inputs. Forced unscrewing is insufficient evidence of accidental release.

Run verify for the selected final recipe within the host budget. This rebuilds from frozen input. Report the candidate, audit head, failed and unknown checks, source preservation and any untested loads, fit, wear, bed adhesion, support removal or slicing. Never claim print readiness from only these checks.

### Joint function assessment

In joint-function mode, optimize two goals and stop when both are supported by the current verify and you judge the design suitable for its intended use.

1. Geometric validity requires intact parts, a feasible assembly or co-print route, preserved protected geometry and full intended travel.
2. Physical feasibility requires simulation evidence under defensible assumptions for the intended operating states. Check driven motion, retention, and the load the design must sustain. Cite the assumptions and supporting measurements in your rationale.

Inspect `function_targets` on verify. A pass requires `eligible_for_pass`. Review counterexamples before deciding. Missing specimen measurements, long-term wear, real tightening force or first release alone never justify further optimization or an inconclusive decision. List them under uncertainties. Respect any actual contradictory observations and explicit task limits. Report strict manufacturing status separately. Never claim print readiness.

For operation-aware physical constraint verification, inspect `categories.constraint_integrity.operation`. Report released travel, retention during adjustment and holding after engagement separately. A zero-preload drive can reveal a loose-state escape but cannot test the tightened state. Seating alone supplies no evidence of preload. Inspect `initial_conditions` for a conditional load-bearing example across the host grid. Explain whether the assumed force, friction and resulting margin are plausible. A favorable grid point alone does not establish feasibility.

By default report off-path deviation numerically. Give the largest replayed lower bound in mm, any certified upper bound and separate endpoint overtravel in degrees or mm. Keep missing values unknown. A measurement-only witness is for replay. It carries no implicit acceptance limit and does not by itself require a revision. Only apply an off-path limit if the host explicitly specified one for the task.

Judge whether the joint serves the user's stated purpose. First check that the parts can be assembled and that the required travel is reachable. Respect explicit hard limits such as keeping a lid out of a neighboring part. For approximate target angles, judge the effect of play or overtravel on normal use, end position and appearance. A small overshoot of an ordinary support can be acceptable. A nominal 90-degree lid that swings to 180 degrees and loses its stop is a functional failure. The same angle difference can matter differently for a precision indexer.

Use C2's measured angles and distances. Distinguish a first threshold crossing from the end of reachable motion. If severity matters, call range_extent with the witness_id and report the last reachable angle, any collision bracket, and its path scope. Inspect every required joint and plausible alternative paths. Revise a repairable functional defect within budget and verify again. Choose inconclusive if essential digital evidence remains unavailable. Record your decision and evidence with assess_function after verify.

### Fabrication route

Read `print_review.plates` for the slicer's own warnings, including successful slices. Inspect `print_review.findings` by plate and part. The support checks use the final bed pose of the whole print unit. A successful single-unit assembly check only means there are no insertion steps. Elevated starts, support access, first release, travel and deposited contours have separate evidence. For declared threaded steps, `thread_printability` identifies discrepancies on either mating part for local review. Only physical trials can establish printed fit.

When automatic poses are available, `print_review.poses` records the bounded layout comparison. The final slice is independent. Use the measurements to locate which units need a changed pose, grouping, insertion path or geometry. A missing profile requires host configuration. Respect the frozen printer, material, gaps, edit regions and motion requirements.

Each assembly step installs one build unit. For loose parts use the existing
single-part steps. To print moving shells together, declare e.g.
`{"part":"frame","print_with":["rotor"]}` in the assembly list and use one
shared print pose. A later step may install this complete unit using an
insertion direction or a reversible route. List each physical part once
across all steps. A frozen separate-installation requirement takes precedence.
Read `fabrication_route` after verifying. Distinguish slice evidence, actual
first release and full travel from the agent's assessment of joint function.

### Process evidence

Read `fabrication_route.clearance_evidence`, `specimen_pending` and the host's
`function_targets`. Keep a candidate when it meets both digital goals and the
only unresolved step is specimen testing. Treat a missing or mismatched slice
profile as a host configuration request. An observed interference or an
explicit process gap violation requires investigation. Report unmeasured
first release, printed thread fit, elastic recovery, holding load and magnetic
retention where applicable. Never substitute a nominal design dimension for a
coupon observation. Never trade one mechanism for another solely to reduce the
count of unknowns.

Read slicing_fidelity after compile and verify. Inspect the layer range, parts and assembly-frame bounds. Missing cut stock means repeated disagreement between a CAD contour, interior residual probes and commanded model paths. Rework the specific area, then check local stock, coverage, both stops and placement again. Repeated contour loss alone can reflect a taper or layer placement. A filled gap probe needs investigation for unwanted joining, not an assertion of fusion. Inspect unknowns and first-release evidence separately. A completed slice or clean sampled screen cannot certify strength or print readiness.

### Closed-loop evidence

For a declared closed loop, inspect the frozen driver, followers, outputs and
coupled waypoints. Compare three observations separately. Can the prescribed
path clear the assembly? Does applying effort at the driver move the outputs?
How closely does the measured trajectory follow the reference at the same
driver position? A follower may obstruct an isolated sweep. Diagnose an
operating conflict on the shared path before changing that geometry.

Do not prescribe follower positions in the free-body trial. If settling ends
before loading or the solver exhausts its budget, report the missing drive
evidence. Keep every mating interface, retention, installation and fabrication
check. Report deviations in mm or degrees with their location and direction.
Use only explicit host tolerances for a task-specific deviation verdict.
