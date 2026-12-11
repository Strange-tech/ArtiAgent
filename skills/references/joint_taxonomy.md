# Joint taxonomy · 按机械功能组合关节

A virtual joint specifies a relative motion. Several physical surfaces may work together to realize it. Choose guidance, capture, holding, limits and installation separately. One feature may serve several functions. Reuse any source feature whose geometry already meets the requirement.

## Read motion in the joint frame

| Target | Allow | Look for unwanted motion |
| --- | --- | --- |
| Revolute | Rotation about local Z over the requested arc | X/Y displacement, axial drift, tilt about X/Y, escape near either endpoint |
| Continuous rotation | Repeated rotation about Z | The same deviations, plus winding, unscrewing and interference across the wrap angle |
| Prismatic | Translation along Z over the stroke | Lift, sideways drift, roll about Z, pitch, yaw and run-off at an end |
| Fixed | No relative motion | Separation, slip or twist. Fuse only when the host allows it and service access survives |

This table describes intent. Finite gaps allow small coupled deviations. Probe a distant functional point as well as the axis. A short loose guide can look aligned at the pivot while the handle tip moves substantially. Preserve the host's metric. Ball joints, universal joints, screw pairs and linkages introduce different or coupled motion. Use them only if the target permits it or the complete assembly suppresses those extra motions.

## Rotational guidance · 旋转支撑

| Construction | When it fits | Size and challenge |
| --- | --- | --- |
| Plain journal, integral stub or separate axle 轴孔 | Existing hub or coaxial boss | Set engagement length, running gap and root fillet. A short cantilever can tilt. Look for axial escape. |
| Separated bearing lands or clevis 双支撑 | Opposed stock or significant overturning moment | Separate supports within the available silhouette. Check coaxiality, roots and whether both remain engaged. Use `bearing` for a first estimate. |
| Opposed rounded trunnions 双侧半球支点 | Light lid between two ears | Choose seat depth, spacing and lead-in. One spherical seat can swivel. Check both seats under spreading and tilt. Snap assembly needs deflection evidence or a split seat. |
| Interleaved knuckles 一体式合页 | Long common seam | Offset the axis so edges clear. Stagger barrels with axial gaps, retain both ends of the pin and check full pin access. |
| Flanged hub with opposed thrust faces 法兰轴套 | Radial stock and little space for protrusion | Compare face radius, endplay and engagement during tilt. Recess a secured keeper if the face can lift. |
| Annular track 环形导向 | Open centre or accessible rim | Size running flanks, axial lips and loading opening. Check local lift, binding and escape through the opening during a full turn. |

## Linear guidance · 移动导向

- A round rail and sleeve allow spin. Add a key, a noncircular section or an offset second guide if spin is forbidden. Check key engagement at both stroke ends.
- T-slots, dovetails and opposed lips resist lift. Size flank clearance and root thickness. Provide end loading or a removable side, then close any unintended exit.
- Spaced rails resist moment. Misalignment can bind two tight parallel rails. Consider lateral accommodation on one rail and recheck play. See the [igus guide alignment notes](https://www.igus.com/linear-bearings/linear-guides-drylin-w-design-notes-com) for the principle. Derive dimensions from this print and load.

## Angle control and travel · 角度控制与限位

| Need | Candidate | Evidence still needed |
| --- | --- | --- |
| Free motion | Running faces, retained shoulder axle | No unintended clamp when seated, full travel, play and capture |
| Move directly and stay | Preloaded friction pivot | Worst gravity moment over descendant poses, adjustment effort, slip and creep |
| Loosen, move, lock | Printed clamp screw or side clamp | Access, compression path and preload before bottoming. Check both states. |
| Tactile positions | Compliant detent and pockets | Release torque, reseating, fatigue and accidental skips |
| Positive discrete lock | Index pin, face teeth with release stroke | Full engagement under load, pin capture and unlocked travel |
| Hard endpoints | Stop faces, lug in arcuate slot, rail end caps | Contact at the intended limits, room to install, impact strength and bypass under tilt |

A URDF limit describes desired travel. Add physical stops only when requested or needed for safe capture within scope. Flag any lock that blocks the prescribed sweep. Separate operating states may need tests beyond the current rigid model.

## Flexible joints · 柔性连接

Living hinges and compliant beams bend through a distributed region. Consider them for compatible materials and cycles when some axis migration and restoring moment are acceptable. Check curvature, peak strain, layer orientation, fatigue and the deformed path. A snap ear may flex only during installation. A living hinge flexes during use. Both need evidence beyond rigid sweeps. Preserve distinct source links and required assembly checks. If those cannot represent the construction, document the limitation and seek a supported alternative.

## Examples of reasoning

- **Flip cap** with two shallow seats. Compare rounded pivots and a split rigid closure. Reject the snap if the ears cannot open and recover.
- **Desk lamp** that must hold arbitrary angles. Keep a smooth guide and consider a separately adjustable friction clamp. Estimate the load moment from downstream links. A successful sweep leaves holding unknown.
- **Reel** that spins freely. Reuse the hub, inspect thrust faces and add only the missing end restraint. Check drag and tilt after seating.
- **Folding stand** with specified working angles. Compare positive indexing and a friction clamp. Choose based on load, release access and permitted adjustment states.

Consult `manual(reference="retention_strategies")` for capture, `assembly_strategies` for installation and `fdm_design_priors` for fit. Examples imply no measured performance.
