# Connector retention · 正常使用中的防脱

Follow the material that resists separation. For each moving link and loose connector, name what blocks withdrawal along each direction, what limits tilt and what keeps the last closure attached. Check at both travel limits and intermediate poses. A part assigned to a link for a prescribed sweep can still come loose.

## Choose capture from the escape path

| Observed risk | Local options | Look for the next failure |
| --- | --- | --- |
| Shaft slides out one end | Integral head, recessed flange, closed seat or attached end cap | Check the opposite end, shoulder overlap under tilt, root thickness and endplay. A loose washer needs its own stop. |
| Little axial room, side access | Grooved shaft with side clip, split collar or cross key | Check remaining core, groove wall, lateral clip removal and side clearance throughout travel. A cross key can slide out too. |
| Short hub tips past a stop | Wider recessed thrust faces, opposed lips or separated guide lands | Inspect the tilted section at the narrowest overlap. Check friction area, cutouts and access to install the second face. |
| No straight pin approach | Side-loaded saddle with secured bridge or enclosing housing | Determine how the final bridge seats and stays closed. Follow every independent part. |
| Light lid pops sideways | Opposed trunnions in deeper seats, backed ears or split rigid seats | Increased engagement also increases required insertion deflection. Check cam-out, spreading, wear and recovery. |
| Joint needs service access | Printed shoulder screw in a captive receiver, secured removable cap or keyed closure | Keep a running land for free motion. Check head access, thread engagement, torque transfer and unintended release during cycling. |
| Slider runs off the rail | Integral stop at one end and installed stop at the loading end | Test both ends, lift plus translation, and stop attachment at full extension. |

A printed ring and its groove can fail independently. [Rotor Clip's load discussion](https://www.rotorclip.com/formulas-retaining-ring-load-capacity/) illustrates the distinction for commercial rings. Their ratings do not establish polymer capacity. Measure printed groove strength, installation strain and recovery separately.

## Printed threads subjected to repeated movement

Distinguish a retaining screw on a freely moving bearing from a clamp that the user releases and tightens. A retaining shoulder can bottom against a boss by design. A clamp needs room to take up face clearance before bottoming and a load path through the moving part. Test capture during adjustment, tightening access and holding after seating. For a continuous friction hinge also check adjustment effort under preload. Report the assumptions for each state. Frictional holding after tightening cannot be inferred from a free-body run that starts with open clearance.

- Measure axial displacement and unwrapped twist in the threaded receiver frame, from rest and at comparable cycle ends. Include passive joints. Inspect whether loss of axial overlap lets an existing stop escape. Separate initial settling from continued withdrawal.
- Test a reduced lead when an unwanted turn uses up substantial engagement. For pitch p and z starts the lead L is z times p. For the same reverse twist in degrees an ideal screw withdraws L times the angle divided by 360. Compare this estimate with observed withdrawal and axial play. A smaller lead reduces travel per turn. It does not establish that the screw turns less or locks.
- Control the flank angle, crest width, root, engagement length and thread depth independently. A finer thread with a sharp tip can lose material during slicing. Compare truncated or rounded tips, inspect the core and receiver wall, preserve clearance along the entire helix, and match both threads, handedness, lead, insertion travel and turns in the plan. Include a usable start and runout. Check the actual print orientation and fit on a coupon before assuming thread strength.
- When a moving face rubs the fastener, consider separating the rotating land from the closure or mechanically preventing the fastener from turning. Test changes against the same loads, both starts, neighbouring joints and assembly. Avoid relying on friction or preload the solver does not model.

See [Thomson on pitch and lead](https://www.thomsonlinear.com/en/support/tips/what-is-the-difference-between-pitch-and-lead-when-referring-to-a-screw), [thread profile parameters](https://github.com/BelfrySCAD/BOSL2/wiki/threading.scad) and [printed thread measurements](https://www.mdpi.com/1996-1944/17/21/5143). These are design priors, with no universal FDM pitch or angle.

## Classify the evidence

1. **Geometric escape.** Use pull probes, `search` or `replay` where applicable. A collision-free path shows possible motion under its grouping. A blocked axial pull leaves rocking, lateral exit and coupled motion open. Inspect a freely moving connector separately if it was grouped with a link.
2. **Deliberate service.** Use `disassembly` to examine an actively commanded withdrawal or reverse helix. A screw that exits after five commanded reverse turns can be serviceable. Record the path and leave accidental loosening open.
3. **Normal use.** Start seated. Use the host's actual mounting, gravity orientations, driven stroke, cycles and loss criterion. Keep the connector passive. `retention_path` can screen specified dwell conditions. `physical` can test supported operating profiles. Describe the cause of any observed loss and the model assumptions. Check stationary controls when available.
4. **Imposed disturbance.** A partly loosened start answers how much margin remains. Label this sensitivity separately unless there is evidence normal use reaches that state.

Functional loss can occur before complete separation. For example, if a pin no longer spans the second bearing, the hinge may tip even while the pin remains in the first. Use frozen withdrawal, engagement or unwind limits where supplied. If no operating cause or criterion is specified, report what is unknown. Ordinary motion success, a short run without loss or unmodelled thread friction cannot establish lifetime retention.

## Use the witness to guide refinement

Identify the first loss of engagement, affected part, pose and direction. Save the path. Prefer a local change where contact could block that path without blocking installation. For a migrating clip, protect its side exit or change the closure. Lengthening the main axle may leave the clip failure untouched.

Replay a geometric witness against the revised solids. For a driven operation repeat the same inputs and let the connector respond freely. Search for new paths, retest installation and required motion, and preserve deliberate removal where required. Record any changed assumptions or unsupported loads.
