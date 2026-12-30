# Flexible objects (flexes)

Example models demonstrating MuJoCo's [deformable objects](https://mujoco.readthedocs.io/en/latest/modeling.html#cdeformable)
authored with [`<flexcomp>`](https://mujoco.readthedocs.io/en/latest/XMLreference.html#body-flexcomp) across 0D particles,
1D rods and cables, 2D cloths and shells, 3D continuum solids, interpolated reduced-DOF meshes, and contact modes including
standard constraint contact and [IPC contact](https://mujoco.readthedocs.io/en/latest/XMLreference.html#option-flag-ipc).

Click any image to open the model in the browser viewer at [live.mujoco.org](https://live.mujoco.org).

## 0D particles

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/sand_castle.xml" title="Open sand_castle.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/sand_castle.webp" width="32%"></a>
</p>

| Model | Contact | DOFs | Timestep | Description |
| --- | --- | --- | --- | --- |
| [`pour.xml`](pour.xml) | `dim="0"`, O(N) spatial hash (`selfcollide="auto"`) | 958 | 2 ms | 319 granular beads pouring from a tilting translucent beaker into a receiving glass beaker |
| [`sand_castle.xml`](sand_castle.xml) | `dim="0"`, `selfcollide="auto"`, Mohr–Coulomb `adhesion` | 1944 | 4 ms | Three 6×6×6 particle cubes (`0`, `80`, `300 Pa`) dropped onto 28° ramps: dry avalanches, damp slumps, wet stands intact |

## 1D rods, cables, and knots

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/knot.xml" title="Open knot.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/knot.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/curved_rods.xml" title="Open curved_rods.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/curved_rods.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/cable.xml" title="Open cable.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/cable.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/belt.xml" title="Open belt.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/belt.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/coil.xml" title="Open coil.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/coil.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/pulley.xml" title="Open pulley.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/pulley.png" width="32%"></a>
</p>

| Model | Elasticity / contact | DOFs | Timestep | Description |
| --- | --- | --- | --- | --- |
| [`knot.xml`](knot.xml) | Circular DER, edge equalities, IPC | 697 | 2 ms | Actuated overhand knot (self-contact) and two-rope reef knot tightened intersection-free under IPC |
| [`curved_rods.xml`](curved_rods.xml) | Circular DER, edge equalities | 283 | 2 ms | Four rods preserving curved rest shapes: closed ring, planar wave, pinned arc, and pinned hook |
| [`cable.xml`](cable.xml) | Circular DER, edge equalities, self-contact | 157 | 2 ms | 41-vertex rod pinned at one end and connected to a slider, driven by a twist motor |
| [`belt.xml`](belt.xml) | Box-section DER, edge equalities, self-contact | 76 | 1 ms | Flat rectangular ribbon (`section="box"`) twisted in zero gravity |
| [`coil.xml`](coil.xml) | Circular DER, edge equalities, self-contact | 280 | 2 ms | Free-falling 3D helical spring next to a pinned spring stretched by a vertical slider |
| [`pulley.xml`](pulley.xml) | Closed circle, edge equalities | 121 | 2 ms | Circular belt loop tensioned and driven around two expanding, rotating pulleys (includes keyframe) |

## 2D cloth, shells, and contact

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/bag.xml" title="Open bag.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/bag.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/bag_hoop.xml" title="Open bag_hoop.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/bag_hoop.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/drape.xml" title="Open drape.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/drape.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/pinch.xml" title="Open pinch.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/pinch_v3.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/poncho.xml" title="Open poncho.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/poncho.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/poncho_edgeequality.xml" title="Open poncho_edgeequality.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/poncho_edgeequality.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/basket.xml" title="Open basket.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/basket.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/flag.xml" title="Open flag.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/flag.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/trampoline.xml" title="Open trampoline.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/trampoline.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/plate.xml" title="Open plate.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/plate.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/pancake.xml" title="Open pancake.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/pancake.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/cloth_sdf.xml" title="Open cloth_sdf.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/cloth_sdf.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/tape_peel.xml" title="Open tape_peel.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/tape_peel.webp" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/tape_lift.xml" title="Open tape_lift.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/tape_lift.webp" width="32%"></a>
</p>

| Model | Elasticity / contact | DOFs | Timestep | Description |
| --- | --- | --- | --- | --- |
| [`bag.xml`](bag.xml) | `elastic2d="both"`, IPC | 2049 | 2 ms | Liner bag on a rigid-flex bin with a ribbon drawstring sliding inside a stitched sleeve; raise `pull` to cinch |
| [`bag_hoop.xml`](bag_hoop.xml) | `elastic2d="both"`, IPC | 2049 | 2 ms | Variant of `bag.xml` suspended from a capsule hoop so the bag and contents stay fully visible |
| [`drape.xml`](drape.xml) | `elastic2d="both"` | 1521 | 2 ms | Three `13 × 13` cloths draped over a sphere with cloth–cloth, self-, and sphere contacts |
| [`pinch.xml`](pinch.xml) | `elastic2d="both"`, elliptic cones vs. IPC | 515 | 2 ms | Side-by-side pinch-and-lift comparing standard constraint contact (blue) against per-flex IPC (`ipc="true"`, green) with compliant trilinear rubber pads |
| [`poncho.xml`](poncho.xml) | `elastic2d="both"` | 1458 | 5 ms | Direct-mesh 2D poncho draping over a static humanoid mannequin (`mannequin.xml`) |
| [`poncho_edgeequality.xml`](poncho_edgeequality.xml) | `elastic2d="bend"`, edge equalities | 1458 | 5 ms | Same poncho using inextensible edge equalities with bend-only shell elasticity |
| [`basket.xml`](basket.xml) | `type="box"`, `elastic2d="bend"`, edge equalities | 1050 | 1 ms | Hollow `8 × 8 × 8` box shell catching 45 falling spheres |
| [`flag.xml`](flag.xml) | `type="grid"`, edge equalities | 513 | 2 ms | Corner-pinned `9 × 19` cloth passively flapping in an aerodynamic wind field |
| [`trampoline.xml`](trampoline.xml) | `type="grid"`, `elastic2d="stretch"` | 762 | 1 ms | Four-corner-pinned `16 × 16` stretch-only membrane catching a falling sphere |
| [`plate.xml`](plate.xml) | `type="grid"`, `elastic2d="bend"`, edge equalities | 768 | 2 ms | Stiff `16 × 16` bending plate dropping onto an angled mocap capsule |
| [`pancake.xml`](pancake.xml) | `type="disc"`, `elastic2d="bend"`, edge equalities | 243 | 1 ms | Circular `9 × 9` disc shell settling onto the floor |
| [`cloth_sdf.xml`](cloth_sdf.xml) | `type="grid"`, edge equalities, SDF plugin | 198 | 2 ms | `8 × 8` cloth draping over a `mujoco.sdf.torus` signed-distance-field geom while cradling a sphere |
| [`bowl_sdf.xml`](bowl_sdf.xml) | `elastic2d="both"` + 3D `dof="trilinear"`, SDF plugin, IPC | 894 | 2 ms | Two layered cloths and a 3D trilinear soft ball dropping into a concave `mujoco.sdf.bowl` SDF under IPC |
| [`tape_peel.xml`](tape_peel.xml) | `elastic2d="both"` + 3D `dof="trilinear"`, IPC adhesion | 332 | 2 ms | One-sided 2D adhesive tape peeling progressively at 90° off a firm anchored elastomer pad, pulling a localized elastic ridge |
| [`tape_lift.xml`](tape_lift.xml) | `elastic2d="both"` + 3D `dof="trilinear"`, IPC adhesion | 367 | 2 ms | Flex-to-flex adhesive pickup of a deformable rubber cube by a thin 2D tape strip with partial peel and draping tail |

## Concave assemblies and IPC

Examples combining `rigid="true"` concave housings with multi-cell `dof="trilinear"` cantilevered spring latches under
[IPC contact](https://mujoco.readthedocs.io/en/latest/XMLreference.html#option-flag-ipc) for intersection-free 1:1
hardware-scale connector insertion, latching, and release without convex decomposition or SDFs.

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/osfp.xml" title="Open osfp.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/osfp.webp" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/usbc.xml" title="Open usbc.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/usbc.webp" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/rj45.xml" title="Open rj45.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/rj45.webp" width="32%"></a>
</p>

| Model | Discretization | Elasticity / contact | DOFs | Timestep | Description |
| --- | --- | --- | --- | --- | --- |
| [`osfp.xml`](osfp.xml) | Rigid cage, plug, and cam wedges + twin `4 × 1 × 1` `dof="trilinear"` side latches | Cantilevered spring tabs, IPC | 100 | 2 ms | 1:1 OSFP-800G transceiver (`22.58 × 13.00 mm` nose in `22.85 × 13.50 mm` cage): `9.6 N` insert, holds `130 N` latched tug, `11.3 N` pull-tab cam release |
| [`usbc.xml`](usbc.xml) | Rigid cage, tongue, and hollow barrel + twin `4 × 1 × 1` `dof="trilinear"` retention springs | Cantilevered side detents, IPC | 99 | 2 ms | 1:1 USB-IF Type-C plug (`8.25 × 2.40 mm` shell in `8.34 × 2.56 mm` cage over `0.70 mm` tongue, `0.045 mm` Y clearance): `7.7 N` insert, `11.3 N` extract |
| [`rj45.xml`](rj45.xml) | Rigid cutaway jack, plug body, and plunger + `4 × 1 × 1` `dof="trilinear"` clip | Cantilevered bending clip, IPC | 52 | 2 ms | 1:1 IEC 60603-7 RJ45 plug (`11.68 × 6.60 mm`) with bending latch snapping behind catch lip (`5.1 N` insert, holds `60 N` tug, thumb-depressed release) |

## Soft grippers and strain constraints

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/gripper.xml" title="Open gripper.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/gripper.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/gripper_trilinear.xml" title="Open gripper_trilinear.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/gripper_trilinear.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/gripper_2d.xml" title="Open gripper_2d.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/gripper_2d.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/hollow_vs_solid.xml" title="Open hollow_vs_solid.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/hollow_vs_solid.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/strain.xml" title="Open strain.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/strain.png" width="32%"></a>
</p>

| Model | Discretization | Elasticity / constraints | DOFs | Timestep | Description |
| --- | --- | --- | --- | --- | --- |
| [`gripper.xml`](gripper.xml) | Full 3D mesh (`cap.obj`) | Edge equalities | 1047 | 2 ms | Parallel gripper with full-DOF soft fingertip pads grasping a box |
| [`gripper_trilinear.xml`](gripper_trilinear.xml) | 3D `dof="trilinear"` (1 cell/pad) | Continuum elasticity | 33 | 2 ms | Same gripper with reduced single-cell trilinear pads (33 vs. 1047 DOFs) |
| [`gripper_2d.xml`](gripper_2d.xml) | Direct 2D mesh, `dof="2d"` | Edge equalities | 201 | 2 ms | Planar Fin Ray skeleton fingers with tapered walls and ribs conforming around a cylinder |
| [`hollow_vs_solid.xml`](hollow_vs_solid.xml) | 3D `dof="trilinear"` (`6 × 1 × 6` cells) | `equality="strain"` vs. `elastic2d="both"` | 594 | 2 ms | Side-by-side grippers squeezing strain-constrained solid vs. thin-shell multicell blocks |
| [`strain.xml`](strain.xml) | 3D `dof="trilinear"` (4 pads) | `equality="strain"` | 54 | 2 ms | Four cantilevered trilinear pads with strain equality constraints supporting a dropped box |

## Interpolated mesh flexes (Stanford bunny)

Five variations of the Stanford bunny (`asset/bunny.obj`) under a vertical position-controlled press, comparing
interpolation order, cell subdivision, UV texturing, and thin-shell elasticity.

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/bunny.xml" title="Open bunny.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/bunny.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/bunny_with_uv.xml" title="Open bunny_with_uv.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/bunny_with_uv.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/bunny_multicell.xml" title="Open bunny_multicell.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/bunny_multicell.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/bunny_quadratic.xml" title="Open bunny_quadratic.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/bunny_quadratic.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/bunny_shell.xml" title="Open bunny_shell.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/bunny_shell.png" width="32%"></a>
</p>

| Model | Discretization | Elasticity / constraints | DOFs | Timestep | Description |
| --- | --- | --- | --- | --- | --- |
| [`bunny.xml`](bunny.xml) | `dof="trilinear"` (1 cell) | Continuum elasticity | 25 | 1 ms | Single-cell trilinear bunny |
| [`bunny_with_uv.xml`](bunny_with_uv.xml) | `dof="trilinear"` (1 cell) | Continuum elasticity | 25 | 1 ms | Single-cell trilinear bunny with UV texture (`bunny_with_uv.obj` and `sponge.png`) |
| [`bunny_multicell.xml`](bunny_multicell.xml) | `dof="trilinear"` (`3 × 3 × 3` cells) | Continuum elasticity | 178 | 2 ms | Multicell trilinear grid enabling localized indentation under the press |
| [`bunny_quadratic.xml`](bunny_quadratic.xml) | `dof="quadratic"` (1 cell) | Continuum elasticity | 82 | 0.5 ms | Single-cell 27-node quadratic interpolation capturing smooth curvature |
| [`bunny_shell.xml`](bunny_shell.xml) | `dof="trilinear"` (`3 × 3 × 3` cells) | `elastic2d="both"` | 169 | 2 ms | Thin-shell multicell bunny with shrink-wrapped triangle cage elasticity |

## 3D continuum blocks and spheres

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/jelly.xml" title="Open jelly.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/jelly.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/trilinear.xml" title="Open trilinear.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/trilinear.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/quadratic.xml" title="Open quadratic.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/quadratic.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/softbox.xml" title="Open softbox.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/softbox.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/floppy.xml" title="Open floppy.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/floppy.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/press.xml" title="Open press.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/press.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/sphere_full.xml" title="Open sphere_full.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/sphere_full.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/sphere_radial.xml" title="Open sphere_radial.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/sphere_radial.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/sphere_trilinear.xml" title="Open sphere_trilinear.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/sphere_trilinear.png" width="32%"></a>
</p>

| Model | Discretization | Elasticity / constraints | DOFs | Timestep | Description |
| --- | --- | --- | --- | --- | --- |
| [`jelly.xml`](jelly.xml) | Full `8 × 8 × 8` grid | Continuum elasticity | 1536 | 1 ms | Full-DOF tetrahedral cube dropping onto an angled capsule inside bounding walls |
| [`trilinear.xml`](trilinear.xml) | `dof="trilinear"` (1 cell) | Continuum elasticity | 24 | 1 ms | Same `8 × 8 × 8` surface mesh driven by a single 8-node trilinear cell |
| [`quadratic.xml`](quadratic.xml) | `dof="quadratic"` (1 cell) | Continuum elasticity | 81 | 1 ms | Same cube driven by a single 27-node quadratic cell |
| [`softbox.xml`](softbox.xml) | `type="box"`, `dof="radial"` | Edge equalities | 224 | 2 ms | Sponge-textured box using radial vertex DOFs around a rigid free body |
| [`floppy.xml`](floppy.xml) | Full `24 × 4 × 4` grid | Continuum elasticity | 1153 | 1 ms | Long elastic bar draping over a motorized rotating cylinder |
| [`press.xml`](press.xml) | Two full `4 × 4 × 4` grids | Continuum elasticity | 386 | 1 ms | Side-by-side presses comparing soft nearly incompressible (ν ≈ 0.44) vs. stiff (ν = 0) blocks |
| [`sphere_full.xml`](sphere_full.xml) | Full `8 × 8 × 8` ellipsoid | Edge equalities | 891 | 1 ms | Full-DOF deformable ellipsoid rolling down an inclined ramp |
| [`sphere_radial.xml`](sphere_radial.xml) | `dof="radial"` ellipsoid | Edge equalities | 302 | 1 ms | Same ramp test using radial DOFs around a free body |
| [`sphere_trilinear.xml`](sphere_trilinear.xml) | Two `dof="trilinear"` ellipsoids | Continuum elasticity | 48 | 1 ms | Soft damped high-Poisson (ν = 0.49) vs. bouncy rubber (ν = 0.4) trilinear spheres on the ramp |

## Elastic mechanisms

The [`mechanisms/`](mechanisms/README.md) subdirectory contains three elastic mechanism benchmarks comparing multicell
quadratic beams and 1D discrete elastic rods. See [`mechanisms/README.md`](mechanisms/README.md) for detailed
descriptions and material parameters.

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/mechanisms/cantilever.xml" title="Open cantilever.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/mechanisms/cantilever.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/mechanisms/slidercrank.xml" title="Open slidercrank.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/mechanisms/slidercrank.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/flex/mechanisms/dipper.xml" title="Open dipper.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/flex/mechanisms/dipper.png" width="32%"></a>
</p>

## Shared includes and assets

* [`scene.xml`](scene.xml): common lighting, skybox, ground plane, and `asset/` compiler paths included by most scenes.
* [`mannequin.xml`](mannequin.xml): static humanoid rig included by [`poncho.xml`](poncho.xml) and
  [`poncho_edgeequality.xml`](poncho_edgeequality.xml).
* `asset/`: shared meshes (`bunny.obj`, `bunny_with_uv.obj`, `cap.obj`, `osfp_*.obj`, `rj45_*.obj`, `usbc_*.obj`)
  and texture (`sponge.png`).

## Changelog

* 15-12-2026: Added `bowl_sdf.xml`.
* 10-12-2026: Added `tape_peel.xml` and `tape_lift.xml`.
* 04-12-2026: Added `osfp.xml`, `usbc.xml`, and `rj45.xml`.
* 03-12-2026: Added `knot.xml`.
* 02-12-2026: Initial README with preview images and live viewer links.
