# Joint taxonomy · 关节运动与结构选型

Specify the permitted motion first. Then choose the surfaces that guide it, the features that prevent escape and the user's method of setting or releasing it. Check how each feature gets into place. Reuse source geometry that already does its job. A virtual joint, a physical construction and a manufacturing route answer different questions.

## I. Motion in the joint frame · 按自由度分类

| Target | Allowed coordinates | Probe beyond intent |
| --- | --- | --- |
| Revolute 旋转 · 1 | Rotation about Z over an arc or a continuous turn | Axial drift, sideways slip, tilt, escape at either end, winding and unscrewing across the wrap |
| Prismatic 平移 · 1 | Translation along Z | Lift, sideways drift, roll, pitch, yaw and run-off at an end |
| Spherical 球铰 · 3 | Three rotations about one center | Center drift, neck interference under combined tilt, separation and cable twist |
| Universal 万向 · 2 | Successive rotations about intersecting X and Y axes | Independent free roll, center drift, yoke interference, clearance at combined angles |
| Cylindrical 圆柱 · 2 | Independent travel and spin on the same Z axis | Lateral shift, tilt, run-off and coupling of spin to travel |
| Planar 平面 · 3 | Travel along X and Y plus yaw about Z | Lift, tip, loss through an opening, interference at a diagonal position with yaw |

A Cardan joint can transmit shaft rotation while constraining relative roll. A screw instead couples rotation to travel through its lead. A planar four-bar generally constrains the path further than a free planar pair. Fixed closures need a separate check for separation, slip and twist. Preserve contact and service access if fusing components is permitted.

Use the source axes, units and limits. In a bounded multi-axis chart report the sampled coordinate combinations, not just one-axis sweeps. Gaps allow small coupled deviations. Track both the axis and a distant functional point. Report observed lower bounds, proven upper bounds where available and untested motions. Apply only task-specific tolerances.

## II. Physical constructions · 按实现结构分类

The following names select local starter meshes in C1. The final column identifies critical questions for C2 and the remaining physical tests. The builder alone answers none of them.

| Family | Appropriate starting point | Geometry and evidence to inspect |
| --- | --- | --- |
| **A · Hinges 合页** | | |
| `print_in_place_hinge` 一体共印 | A seam with room for alternating barrels and an integral axle | Check radial and end gaps, bridge clearance, support access, common print pose, first release and travel. No loose pin is required. |
| `knuckle_hinge` 分体销钉 | A removable headed pin through three knuckles | Test pin insertion, then keeper insertion. The open U-keeper needs its own side restraint. Recheck the full travel after capture. |
| `living_hinge` 活铰链 | A thin web between two thicker leaves | Estimate bending strain from curvature. Check elastic recovery, axis migration, layer orientation and fatigue. |
| `friction_hinge` 摩擦转轴 | Arbitrary angle setting with a threaded clamp and smooth journal | Check thread and shoulder engagement, fastening access, released motion, preload and slip under the worst downstream load. |
| **B · Ball and socket 球铰** | | |
| `snap_ball` 卡入球铰 | A ball on a stem seats in a four-slot cup | Compare throat, head and neck radii. Check opening deflection, recovery, rim clearance at combined tilt and pull-out. |
| `clamp_ball` 夹紧球铰 | A transverse screw squeezes a split socket | Check how the ball is installed, screw access, achievable closure before bottoming, contact pressure and holding moment. |
| `lined_ball` 软内衬球铰 | A separate compliant liner, for example TPU in a rigid cup | Check liner installation and retention, clearances at both interfaces, compression, creep and drag. The unloaded drawing leaves a gap. |
| `hollow_ball` 通孔球铰 | A cable passes through the cup, ball and stem | Check the actual bent cable path, minimum bend radius, pinching, twist accumulation and room around the bore. |
| **C · Multi-axis assemblies 万向与手腕** | | |
| `cross_universal` 十字轴万向节 | A cruciform spider carries two orthogonal forks | Rotate the spider with the first axis and the output fork with both. Check combined angles, journal overlap and shaft speed variation. |
| `flex_universal` 柔性万向节 | Two orthogonal bending webs with a central hub | Check parasitic travel, elastic torque, torsion and cyclic strain. This template models flexible webs. Do not infer its behavior from the Hobson name. |
| `spherical_wrist` 三轴手腕 | Nested rings and an axial spindle form three serial revolute stages | Track each intermediate body. Check axis concurrence, ring clearance, singular configurations and spindle retention. Three independent ball joints would admit more motion. |
| **D · Indexing and locking 分度与锁定** | | |
| `indexing_gear` 齿轮分度 | Symmetric teeth and a sprung follower for discrete detents | Check both directions, reseating, missed positions, release torque and spring recovery. |
| `hirth` 端面齿锁定 | Mating face teeth align at discrete pitch angles | Add an axial guide and a clamp or preload. Check disengagement stroke, rotation while clear and full seating when locked. Arbitrary angles require another method. |
| `ratchet` 棘轮与弹性棘爪 | A sprung pawl engages asymmetric teeth | Check the intended advance, reverse blocking, pawl deflection, release method and accidental skips. |
| **E · Compliance 柔顺机构** | | |
| `spherical_flexure` 球柔顺关节 | Three inclined leaves suspend a platform around an approximate pivot | Measure center migration, combined bending, restoring moment and peak strain. |
| `kresling` 折纸筒 | A twisted shell of triangular facets | Prescribe a coupled twist and extension path. Check both fold-edge lengths, self-contact, material strain and stability along the path. |
| `bellows` 波纹管 | A corrugated shell offers distributed bending and axial motion | Compare available contour length to extension. Check fold contact, bend radius, buckling and recovery. |
| **F · Joining and capture 拼接与防脱** | | |
| `conical_snap` 锥形卡扣 | A tapered head passes a slotted retaining lip | Test insertion deflection, recovery and pull-out. A circular seat permits spin unless separately keyed. |
| `dovetail` 燕尾榫 | End-fed profiled rail resists lift | Check normal flank gap, neck clearance, engagement, insertion and both end restraints. |
| `rod_connector` 模块化杆接头 | Orthogonal radial sockets accept round rods | Test insertion depth and retention for each rod. Add a key or use a square profile for anti-rotation. |
| `magnetic` 磁吸接头 | Recesses receive physical inserts and a register centers the halves | Include the magnets in the material and installation plan. Test insert capture, polarity, normal pull, shear and peel at the operating gap. |
| **Additional lower pairs 其他运动副** | | |
| `prismatic` 平移副 | A T-rail and slide | Preserve engagement across the stroke. Block unintended end exits after insertion. |
| `cylindrical` 圆柱副 | A plain shaft and round sleeve | Verify simultaneous slide and spin, tilt, sleeve overlap at both ends and axial retention. |
| `planar` 平面副 | A circular puck moves under a retaining lip | Test translations and yaw together, including reach to corners. Check capture against lift, tilt and edge escape. |

## III. From catalog to Blender · 调用方式

In a restricted fabrication session, call `joint_template()` to list families or `joint_template(family="snap_ball", options={"scale_mm":10,"clearance_mm":0.3})` to inspect one. Use `inputs` and `joint_analysis` to select dimensions. For a source joint named `pivot` with final part IDs `frame` and `arm`, the corresponding plan fragment is

```json
{
  "joint_protocols": {
    "pivot": {
      "family": "snap_ball",
      "parameters": {"scale_mm": 10, "clearance_mm": 0.3},
      "parts": {"socket": "frame", "ball": "arm"}
    }
  }
}
```

The host exposes `asset("joint_0_socket")` and `asset("joint_0_ball")` in `design.py`. The number is the zero-based position of the joint name among sorted `joint_protocols` keys. Map every role to a distinct real part. The asset suffix is the role, even when the part has a different name. Import each required source mesh, transform its starter from the joint frame into the frozen assembly and build real attachments. Remove conflicts and remeasure on the resulting meshes. Preserve required links and protected stock. Never enter evidence or a pass flag in the plan.

For standalone development from the project root, use a new output directory per build.

```sh
python main.py joint-catalog snap_ball
python main.py joint-build snap_ball --options '{"scale_mm":10,"clearance_mm":0.3}' --output outputs/snap-ball-example
```

The command writes role STLs and `joint.json`. Local origin is the nominal center. Z is the hinge axis, slide direction, ball stem, shaft or fold axis as applicable. Cross and wrist stages use local X, then Y, with Z as the last wrist axis. For planar motion Z is the plane normal.

- `scale_mm` defaults to 10 and sets one drawing unit. For a ball, this is its radius. `clearance_mm` defaults to 0.3 and denotes a one-sided nominal gap where applicable. Use measured process clearances and stock dimensions. The template's scale and gap bounds protect its topology. They are not printer tolerances or motion acceptance thresholds.
- Indexed families accept `teeth` (16), Kresling accepts `facets` (6) and bellows accept `folds` (4). At scale 10, the default through-hole `bore_radius_mm` is 1.2, `magnet_radius_mm` is 4 and `magnet_thickness_mm` is 2.2. Folded shells specify a radial offset. Inspect local sections before manufacturing.
- The clamp templates use matching printed threads. A purchased M5 fastener requires a separately sized bore, seat and retention detail if hardware is permitted.
- Use `print_with` only for parts that can be built together under the same process and orientation. A nominal assembly may still require split stock, inserted hardware, elastic deformation or a different route. A single compliant body cannot replace two required rigid links without a compatible host representation.
- Keep joint operation, target travel, protection against escape, manufacturing and assembly checks independent. Rigid-body samples cannot establish snap recovery, flexure life, measured preload, magnetic forces or first release after printing.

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
