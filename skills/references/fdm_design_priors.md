# FDM design priors for moving joints

Use these estimates to choose geometry and identify the next measurement. Keep the host's gap, wall, bed, material, assembly and motion requirements fixed. Record assumptions and unresolved tests in `plan.design`. All dimensions below are millimetres. The worked examples use invented measurements for arithmetic only. Source links document the reasoning for human readers. Generation needs no external access.

## Establish a fit for this print

1. Record material, nozzle, extrusion width, layer height, print orientation and support contact for **each** mating surface. Inspect the sliced walls around the bore, ear root and thread. A thin feature can disappear or become a single extrusion. Horizontal bores can sag at the crown. First-layer spreading can close a gap at the bed. See [Prusa's modeling guide](https://help.prusa3d.com/article/modeling-with-3d-printing-in-mind_164135) and [first-layer compensation notes](https://help.prusa3d.com/article/elephant-foot-compensation_114487).
2. When measurements are missing, propose coupons spanning the permitted gap interval. Match the part's orientation, diameter, engagement length, seam and support settings. Include separate axial and radial gaps. If generic settings are provisional, keep the predicted fit provisional too.
3. Repeat measurements across prints and directions. Record tightest and loosest diameters, breakaway force, running play and any cleaning. Preserve enough material for the worst bore and enough overlap for the loosest fit. Recalibrate after changing print direction or process.

## Size a journal

For concentric cylinders, radial clearance per side equals half the bore diameter minus half the shaft diameter. The `fit` action takes **diameter** errors, measured minus nominal, and a **radial** gap interval. For example, suppose the host allowed this interval and coupons gave these errors.

```json
{"action":"fit","arguments":{"shaft_mm":5,"gap_mm":[0.15,0.30],"shaft_error_mm":[0,0.08],"bore_error_mm":[-0.12,-0.02]}}
```

The suggested nominal bore is 5.56. Predicted radial clearance spans 0.18 to 0.27 under those assumptions. If the interval is infeasible, reconsider geometry or report the process limitation. Check misalignment, faceting, axial play and tilt independently. The `bearing` action estimates transverse play for two engaged guide planes. Recheck the printed geometry and the actual distal landmark. A whole-part minimum gap may occur elsewhere.

## Screen a flexible ear

Trace the insertion path and estimate each ear's largest required opening, including tolerance. Divide the opening equally only if both ears actually share deflection. For a slender rectangular cantilever with a fixed root, thickness `t` in bending, length `L` to a tip load and small tip displacement `d`, nominal root strain is approximately `1.5 t d / L²`. For `L=12`, `t=1.2` and `d=0.6`, this gives 0.75%. A longer free arm lowers strain but can also ease unintended release.

Root fillets, short arms, wall flexibility, contact position and large rotations change that estimate. See the [BASF Snap-Fit Design Manual, part IV](https://ptacts.uspto.gov/ptacts/public-informations/petitions/1529702/download-documents?artifactId=qS3ulmCY5CWcGMJ3BonZ4Z1aucAGL4RFnzzCy4zxr4ZvIGobt8dq-u4#page=14). Obtain allowable repeated strain from matching printed specimens. Molded resin data alone cannot establish it. Orient continuous roads along the arm where feasible. Measure recovery, seated engagement and release after cycling. Keep any failed rigid installation result visible.

## Threads and captive prints

- For printed threads, compare pitches and rounded roots that survive slicing. Inspect entrance, crest clearance, engagement length and bottoming. Match handedness and lead (pitch times starts). Test a short mating pair before relying on full engagement. Check shoulder seating, clamp torque, stripping and creep separately. See [Stratasys FDM design guide, threads](https://www.stratasys.com/siteassets/sdm/content---website-storage/design-guides/dg_sdm_fdm_0725a.pdf?v=490918#page=6).
- For print-in-place capture, inspect every closing layer for fused seams, bridge sag and trapped support. Test first release and full travel on a captive coupon. If the host requires separate installation, retain that requirement. Report any unsupported assembly mode or missing slice as unresolved.
