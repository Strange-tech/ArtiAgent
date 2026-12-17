# C1 · Design the missing physical constraints

Start with `generation(action="inputs", arguments={})`. Preserve the frozen links, axes, travel, scale, process and edit permissions. Model in native Blender. The examples below are hypotheses. Choose, combine or invent mechanisms from the observed geometry.

## Read only the relevant guide

Call the separate MCP tool `manual(reference="joint_taxonomy")`, substituting one of these exact names. In a checkout, follow the links. The guides are self-contained. External links document sources for human readers.

| Reference | Question |
| --- | --- |
| [joint_taxonomy](references/joint_taxonomy.md) | What can guide this motion, control its angle or limit travel? Which existing features can do some of the work? |
| [retention_strategies](references/retention_strategies.md) | What prevents each part, including the final connector, from escaping in normal use? |
| [assembly_strategies](references/assembly_strategies.md) | Can every part reach the seated pose in a feasible order? What if an axial approach is blocked? |
| [fdm_design_priors](references/fdm_design_priors.md) | How should fit, wall, flexure and print orientation be sized and calibrated? |

## Start with the automatic analysis

For FDM, use `synthesis.fabrication` to compare shared, separate and mixed build units before choosing the connections. Check elevated starts in a common bed frame, credible support and removal access, and the order in which parts can enter and stay captured. A large first-layer footprint for a group can conceal members that start above the bed. Source poses only screen the unmodified geometry. Compare feasible alternatives under the fixed process and explain your choice in `plan.design`. Leave the connection method and number of parts to the measured requirements.

1. Read the per-joint `synthesis` summary in `manual()` or `generation(action="inputs", arguments={})`. The host already examined the frozen source. Use `joint_analysis(joint)` for the exact signed paths, installation sites and alternatives. After an approved region expansion, fetch the new summary. The measured stock still describes the original parts.
2. Resolve any initial overlap or obstruction of required travel. Distinguish measured extra motion, untested paths and acceptable running play. A clear mixed path may need restraint in only one component. Read travel.mode before sizing the guide. For bounded travel, preserve the entire input interval and design for both stops. Inspect existing faces first. The proposed track is a placement hypothesis. Check stock gaps, contact direction, attachment and insertion. Keep changes inside the original silhouette where possible. For continuous rotation allow a full turn without stops. For coverage_only avoid unnecessary stops. Check load and angle holding separately.
3. Compare proposed site IDs, accessible ends, contact assumptions and uncovered paths. Site coordinates are local unless marked world. Local +Z follows the joint axis. The size interval assumes removal and addition inside the editable envelope at the screened gap. Its upper endpoint can remove valuable material. Preserve silhouettes, connect both sides, keep bearing faces engaged and provide a real assembly route. Recheck any change in gap. An ideal layout intercepting every observed path is still a hypothesis.
4. Use the independent typed tools `local_geometry`, `available_space`, `existing_constraints`, `section` and `ray` to resolve ambiguities. Source queries accept asset IDs and unambiguous single-visual link names. Use build queries for edited parts. The legacy query dispatcher remains available. Never fill unknowns with assumptions of success.
5. In `plan.design`, cite relevant joint and site/path IDs, explain any departure, and record remaining risks. On compile or verify, inspect `source_replay`. Surviving paths are leads for local redesign at the probe scale. Replay uses rigid link ownership. Check new escapes and independent connector motion with C2. Refinement tools still require their declared test contracts.

## Choose a construction from the motion and the available stock

Use `joint_template()` to list geometric starters. Call `manual(reference="joint_taxonomy")` for selection, parameters, role mapping and local frames. Distinguish one-axis rotation or translation, spherical rotation, a two-axis universal joint, a cylindrical slide with spin, and a planar slide with yaw. Check every required coordinate. A closure or detent may complement a guide.

For a small lid compare an integral captive axle with trunnions or a snap seat. For a long seam consider interleaved knuckles. For a free rotor reuse the hub before introducing a separate fastener. For a lamp that must hold arbitrary angles compare a smooth guide plus a screw clamp with preloaded friction. Choose based on accessible space, assembly, release, load and appearance. Compare a different route when a process check is unknown. Do not infer that a screw is required from missing co-print measurements.

For a catalog starter inspect `joint_template(family="snap_ball", options={"scale_mm":10,"clearance_mm":0.3})`, replacing the example with the intended family and measured dimensions. Supply its `plan.joint_protocols` entry and transform the corresponding `asset("joint_0_socket")` and `asset("joint_0_ball")` meshes in Blender. Verify the final geometry. Nominal dimensions and a local family screen cannot demonstrate retention, full motion or a manufacturing route.

## Select how the user operates each joint

Read frozen `joint_use` and the per-joint C1 `operation` options when supplied. Choose a protocol independently of the guide layout. A bearing can permit rotation and still need a separate brake. For angle holding, compare direct adjustment against sustained friction, a user-operated release and clamp, or positive engagement if the required settings allow it. Check stock on both sides, access to the actuator and which surfaces carry the load. A hand-tightened printed screw is a candidate even when preload data are missing. Keep its threads out of the rotating bearing contact where possible. Identify how the joint remains captive while released.

For each requested joint record the selected protocol, the actual user actions and any threaded clamping part in `plan.joint_operations` as specified in the fabrication guide. Explain how it meets the frozen intent. Do not turn a holding task into free rotation when the load evidence is incomplete.

## Make the smallest justified change

Try reusing a sound guide. For example, a wheel already guided by its hub may need only a recessed keeper on the open side. If tilt permits bypassing that keeper, compare a wider thrust face with a second guide. Preserve the silhouette and avoid extending an exposed shaft without evidence. Consider a different family when it resolves the failure more locally.

Use `fit` or `bearing` for dimension estimates when their assumptions hold. Share mating dimensions in `design.py`. In `plan.design` record the observed gap in constraint, chosen geometry, installation, relevant dimensions, assumptions and why a plausible alternative was rejected. Keep this rationale as text. Use only documented plan fields. No family quotas.

Submit and compile. Check C2 assembly, travel, unwanted motion and connector retention separately. If a counterexample survives, consider revising the implicated support, closure or route. Replay the path and repeat prior checks. Report unknowns, especially elastic recovery, torque, wear and real printer fit.

## Local snap design
For a host snap_task, use the frozen snap_profile. The current solver covers a single two-piece Z-axis latch centered at XY = 0. Keep the original bodies, operation and edit window. Keep the structural shank thickness, radial seating clearance and axial separation specified by the host. Check the path from outside through the uncut root as well as through each moving lip. Preserve a rounded root and enough space for the arms to flex. A wider entrance at the rigid base can clear a plug while retaining the working undercut at the tip. Reduce excessive strain by extending the free span or redistributing the local profile. Preserve capture and accessible controls. Inspect actual print orientation.

Declare plan.snap_fit as {"mode":"pull","flex_part":"base","petals":4,"phi_deg":45}. Use the actual arm count and the azimuth of one arm's central plane in degrees measured from +X toward +Y. Arms run from a common root up +Z. Ball mode uses snap_ball and assembly down -Z. Pull uses conical_snap and assembly up +Z. Squeeze uses the conical_snap plug/socket roles with two opposed elastic plug arms, assembly up +Z, and the extra field press_z_mm, the seated height of the exposed pads. In squeeze mode provide a physical press surface and clear space for both tabs to bend toward the axis. The hooks disengage before removal. Use the normal joint_protocols parameters only for the starter scale. Report the different functions of the lead-in, locking shoulder, compliant member and release surface in plan.design.

After compile inspect snap_contact or call snap_analysis(joint="joint"). Use geometry measured on the submitted STL. Review rigid_remainder, occupied deflection space, stress and the force traces. The provisional screen uses a reversible local beam approximation. A rigid path blocked by an intended undercut, a hard obstruction outside flexible arms, and an uncalibrated strain or force prediction are distinct findings. Retain the hole, wall, fit and path checks in any revision. Verify the chosen geometry independently. Never infer fatigue life, measured recovery, strength or a load rating.

### Elastic detents and ratchets

For a host-frozen `pawl_probe`, keep the stator and wheel roles and the prescribed operation.
Locate the root where the straight leaf meets its support. Keep the measured beam section clear
of ribs and separate stops. Check that the tooth valley is reachable during insertion. Prefer a
flat, separately assembled test coupon when a co-printed spring starts in midair. Check positive
advance and release, and test both directions for a detent. A reverse lock also needs engagement
and a load test. Do not substitute rigid, released rotation for a loaded pawl stroke.

## Closed-loop operation

Read the frozen `mechanisms` and C1 `mechanism_suggestions` before resolving
an isolated motion obstruction. A monotone coordinate or a constant screw lead
suggests a possible input. Only the host can declare a closed loop. With a
declaration, preserve the driver's force or torque path and let each follower
move through its real bearing, guide or transmission. For example, a screw
must engage its nut while the nut slides. Cutting away a thread to let the
screw spin against a stationary nut destroys that function.

Use the declared coupled test to inspect the entire operating stroke. A
`virtual_outputs` entry tracks two remote links, such as the platform relative
to the base. Preserve each link and the intervening physical connections.
Record which part the user operates, how motion reaches the output and any
remaining assembly or contact uncertainty in `plan.design`. Keep independent
joints outside the group under their original requirements.
