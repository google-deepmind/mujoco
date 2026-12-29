# Closed-loop mechanisms

Example models of rigid closed-loop linkages and parallel robots built with
MuJoCo's `<connect>` equality constraints. All geometry and MJCF
files are original, primitive-only implementations derived from standard public
kinematics; no external meshes or third-party assets are required.

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/mechanisms/stewart.xml" title="Open stewart.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/mechanisms/stewart.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/mechanisms/delta.xml" title="Open delta.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/mechanisms/delta.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/mechanisms/scissor_lift.xml" title="Open scissor_lift.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/mechanisms/scissor_lift.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/mechanisms/hoberman_sphere.xml" title="Open hoberman_sphere.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/mechanisms/hoberman_sphere.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/mechanisms/strandbeest.xml" title="Open strandbeest.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/mechanisms/strandbeest.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/mechanisms/buggy.xml" title="Open buggy.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/mechanisms/buggy.png" width="32%"></a>
</p>

Click an image to open the model in the browser viewer at [live.mujoco.org](https://live.mujoco.org).

| Model | DOFs (`nv`) | Equalities (`neq`) | Timestep | Description |
| --- | --- | --- | --- | --- |
| [`stewart.xml`](stewart.xml) | 24 | 6 | 1 ms | Six-leg Gough-Stewart U-P-S hexapod platform |
| [`delta.xml`](delta.xml) | 21 | 6 | 1 ms | Three-arm Clavel Delta parallel robot with parallelogram forearms |
| [`scissor_lift.xml`](scissor_lift.xml) | 9 | 4 | 1 ms | Three-stage twin-sided scissor lift with a lead-screw drive |
| [`hoberman_sphere.xml`](hoberman_sphere.xml) | 299 | 181 | 2 ms | Expanding 6-great-circle geodesic angulated-scissor sphere |
| [`strandbeest.xml`](strandbeest.xml) | 79 | 36 | 1 ms | Twelve-leg walker built from Theo Jansen's 13 holy numbers |
| [`buggy.xml`](buggy.xml) | 47 | 12 | 1 ms | Four-wheel double-wishbone buggy with steering, drive, and bump track |

## Models

* **Gough-Stewart platform ([`stewart.xml`](stewart.xml)):** A 6-6 paired
  hexapod based on the parallel platform of V. E. Gough (1947) and D. Stewart
  (1965, *Proc. Inst. Mech. Eng.* 180(1):371-386). Six telescoping U-P-S legs
  link a fixed 12-segment lower ring to a free-jointed upper platform, closed by
  six `<connect>` equalities (6 net DOFs). Each leg uses two orthogonal base
  hinges to form a universal joint without an unactuated axial spin DOF. Six
  position actuators (`leg_0` to `leg_5`) drive the prismatic slides; the slide
  range (`[-0.1, 0.1]` m) keeps every piston rod inside its outer sleeve at both
  stroke extremes.
* **Clavel Delta robot ([`delta.xml`](delta.xml)):** A three-arm parallel
  manipulator following R. Clavel (1988, *Proc. 18th Int. Symp. on Industrial
  Robots*, pp. 91-100; US Patent 4,976,582). Three 120°-spaced upper arms (0.26
  m) mount on an elevated gantry frame and carry twin parallel 0.60 m forearm
  rods spaced 0.09 m apart. Six `<connect>` equalities attach the rods to the
  free-jointed end-effector platform, so the three parallelograms lock
  orientation and leave 3 translational DOFs. Three position actuators
  (`shoulder_0` to `shoulder_2`) drive the shoulder hinges.
* **Scissor lift ([`scissor_lift.xml`](scissor_lift.xml)):** A three-stage
  twin-sided pantograph with 0.65 m bars starting in a 33-56-65 triangle pose
  (30.51°). Outer positive-slope bars and inner negative-slope bars sit in
  separate lateral planes joined by cross-axles and pivot pins. Four `<connect>`
  equalities close the right-side nodes, leaving 1 net DOF. A filtered position
  actuator (`lift`) drives the lower hinge (`j_a0`) over `[-0.40, 0.68]` rad
  (about 7° to 69°, deck height 0.38 to 1.97 m), pulling the bottom carriage
  along the lead screw with nearly uniform height sensitivity and damping across
  the stroke.
* **Hoberman sphere ([`hoberman_sphere.xml`](hoberman_sphere.xml)):** An
  expanding geodesic sphere on the 6 equatorial great circles (30 vertices, 60
  edges) of an icosidodecahedron, following C. Hoberman (expired US Patents
  4,942,700 and 5,024,031), Z. You and S. Pellegrino (1997, *Int. J. Solids
  Struct.* 34(15):1825-1847), and J. Patel and G. K. Ananthasuresh (2007, *Int.
  J. Solids Struct.* 44(18-19):6279-6298). Each 36° edge holds two angulated
  scissor pairs (120 pairs, 240 bent bars total, half-sector angle 9°, interior
  bend angle 162°), joined at 30 inner and 30 outer 4-way hubs with an 8 mm
  tangential pin offset that preserves exact 1-DOF radial foldability. The
  bottom outer hub is fixed to a pedestal, a breadth-first spanning tree of 299
  hinges is closed by 181 `<connect>` equalities, and a single position actuator
  (`expand`) drives the entire sphere under gravity. Each great circle uses a
  distinct color.
* **Strandbeest ([`strandbeest.xml`](strandbeest.xml)):** A 12-leg walker (6
  legs per side) built from Theo Jansen's 13 publicly published holy numbers,
  scaled by 0.01 to meters: `a = 38`, `b = 41.5`, `c = 39.3`, `d = 40.1`, `e =
  55.8`, `f = 39.4`, `g = 36.7`, `h = 65.7`, `i = 49`, `j = 50`, `k = 61.9`, `l
  = 7.8`, and `m = 15`. Two mirrored banks of three crank throws are phased at
  0°, 120°, and 240° for balanced straight-line walking along `+x`. Each leg
  closes three planar loops with `<connect>` equalities (7 net DOFs: 6 chassis
  plus 1 crankshaft). The `crank` actuator uses an affine velocity bias with a
  target speed of `2.0 + ctrl` rad/s, so the walker steps forward immediately at
  zero control; set `ctrl = -2` to stop or lower values to reverse. A procedural
  `dunes` heightfield (`x = 1.8` to `17.8` m, sourced from a warped, clipped 2D
  built-in texture with an Oklab sand ramp) sits ahead of the walker. A `track`
  camera and tracking lights (including a low raking directional sun over the
  dunes) follow the chassis.
* **Double-wishbone suspension buggy ([`buggy.xml`](buggy.xml)):** A
  four-wheel, free-jointed tubular buggy with independent short-long-arm (SLA)
  double-wishbone suspension at all four corners. Each corner pairs
  unequal-length upper and lower A-arms, a ball-jointed upright, a wheel, and a
  telescoping coilover spring-damper preloaded for level static ride height. The
  front axle connects via tie rods to a rear-mounted sliding steering rack
  (positive `steer` turns left); the rear axle replaces the rack with
  fixed-chassis toe links and wider driven tires. Twelve `<connect>` equalities
  close the upper ball joints, outer tie-rod or toe-link ends, and lower shock
  mounts. A velocity actuator (`drive`) acts on a fixed tendon coupling both
  rear wheels with equal 0.5 coefficients (acting as an open differential),
  paired with a `steer` position actuator, tracking lights, and `track` and
  `chase` cameras. A proving-ground track of submerged horizontal capsules lies
  ahead along `+x`, progressing from symmetric speed bumps to staggered
  alternating washboard, diagonal rollers, and broad rhythmic whoops.

## Modeling notes

* **Site-based loop closure:** Every `<connect>` equality pairs
  explicit `site1` and `site2` frames (placed in site group 3 so they stay
  hidden by default) rather than relying on implicit `body1`/`anchor`
  initialization at `qpos0`. This ensures the initial equality residual directly
  reflects the analytical assembly accuracy (below 1e-11 in all six models).
* **Integrator and constraint stiffness:** All six models use
  `integrator="discrete"` with `solimp="0.999 0.9999 0.0005"` and `solref` set
  to `2 * timestep` (0.002 s at 1 ms, 0.004 s at 2 ms). `hoberman_sphere.xml`
  uses the default 2 ms timestep to stay comfortably faster than real time
  despite its 299 DOFs and 181 equalities.
* **Contact filtering:** Internal link collisions are disabled (`contype="0"
  conaffinity="0"`) so adjacent members do not fight the loop constraints, while
  joint limits enforce safe stroke bounds. In `strandbeest.xml` and
  `buggy.xml`, the floor (along with the `strandbeest.xml` dune heightfield and
  `buggy.xml` track capsules) sets `contype="1"` and the feet or tires set
  `conaffinity="1"` so only ground contacts are generated.

## Changelog

* 22-12-2026: Initial release.
