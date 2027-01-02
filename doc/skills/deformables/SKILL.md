---
name: mujoco-deformables
description: >-
  Models, tunes, and attaches deformable objects and compliant mechanisms in
  MuJoCo using MJCF (flexcomp, flex, skin, elasticity, pin) and Python MjSpec
  (make_flex, add_flex). Covers 1D rods (cables, ropes, wires, coils, belts),
  2D cloth, garments, thin shells, and adhesive tapes, 3D FEM soft bodies
  (sponges, foam, rubber, elasto-plastic clay, gripper pads), and snap-fit
  connectors / tight insertions (OSFP, USB-C, RJ45, LC, UQD cages, compliant
  latches, detents, and clips via trilinear IPC flexes), plus implicit
  elasticity, reduced-DOF interpolation, and CPU vs. MJWarp GPU benchmarks. Use
  for creating, migrating (from removed composite/cable plugins), attaching,
  debugging, or benchmarking flex, soft-body, or compliant connector/latch
  models. Don't use for non-IPC rigid-body modeling (mujoco-spec-editing),
  stepping (mujoco-python), non-flex GPU setup (mujoco-accelerated), parity
  (mujoco-parity), or rendering (mujoco-rendering).
metadata:
  publisher: google
---

# MuJoCo Deformables: Modeling, Tuning & Attachments

> [!TIP]
> **Official MuJoCo docs (`doc/*.rst`):** Grep literal `.. _Label:` anchors in
> [`../../modeling.rst`](../../modeling.rst) (`.. _CDeformable:`, `.. _CRod:`,
> `.. _CTuningDeformable:`, `.. _CSize:`),
> [`../../XMLreference.rst`](../../XMLreference.rst) (`.. _body-flexcomp:`,
> `.. _deformable-flex:`, `.. _flex-elasticity:`, `.. _flex-contact:`,
> `.. _deformable-skin:`),
> [`../../computation/index.rst`](../../computation/index.rst)
> (`.. _geIntegrators:`), and [`../../changelog.rst`](../../changelog.rst).
> Online: `https://mujoco.readthedocs.io/en/latest/` and GitHub `model/flex/`.
> **Related skills:** [mujoco-spec-editing](../spec_editing/SKILL.md),
> [mujoco-python](../python/SKILL.md), [mujoco-studio](../studio/SKILL.md),
> [mujoco-accelerated](../accelerated/SKILL.md),
> [mujoco-parity](../parity/SKILL.md).

> [!CAUTION]
> - **Removed APIs:** `<composite>`, `mujoco.elasticity.cable`, `<flexvert>`,
>   and `<edge equality="vert"/>` (`2`) are removed; use `<flexcomp>`/`<flex>`.
> - **Integrators:** `<elasticity>` rejects `implicit`/`implicitfast`;
>   `MjSpec` `flex.elastic3d = 1` rejects non-`discrete`.
> - **No `<edge stiffness/damping>` under `discrete`:** Use `<elasticity
>   damping="..."/>` (seconds) and `<edge equality="..."/>` instead.
> - **Parent joints & joint `damping`:** Unpinned `full`/`trilinear`/`quadratic`
>   flexes forbid parent/ancestor joints (`2d`/`radial` exempt); scope
>   `<default><joint damping="..."/>` away from `<flexcomp>` (compile error).

## 1. Choosing Dimension (`dim`), `type` & DOF Parametrization (`dof`)

Cost grows with flex DOFs, while **collision always uses the full flex mesh**
(`.. _CTuningDeformable:`). `full`/`2d`/`radial` put DOFs on vertices;
`trilinear`/`quadratic` use a coarser node lattice; pinned points add 0 DOFs.
Deflection errors below are signed relative to theory (negative = too stiff).

| Use Case | `dim` | `dof` | Unpinned DOFs | Guidance |
| :--- | :--- | :--- | :--- | :--- |
| Granular beads, particle clouds | `0` | `full` | `3 * nvert` | Edgeless 0-simplex spheres (`radius > 0`, `flex_edgenum = 0`). Uses spatial hashing for `selfcollide="auto"` and `dim="0"`–`dim="0"` cross-flex collision (honoring `margin` and `gap` in self-collision), analytic sphere–primitive and SDF narrowphase, optional `<contact adhesion="..."/>` cohesion (`N/m^2` scaled by `pi * r^2`), and sphere rendering. Disallows interpolation, `<edge equality>`, `<elasticity>`, `yield`, and `<contact ipc="true"/>` (falls back to native collision under deprecated `<flag ipc="enable"/>`). |
| Cables, wires, ropes, coils, slender beams | `1` | `full` | `4 * nvert - 1` for elastic open rods (3 slides per vertex + 1 twist hinge per edge; `4 * (nvert - 2)` with `<pin id="0 1"/>`) | Discrete elastic rod (`section="circle"` or `"box"`). Cheapest and most accurate for slender parts: within 1.5% of beam theory from 9 vertices (half-segment clamp offset, Sec. 3.1); supports `yield` bending and torsion plasticity. |
| Cloth, garments, flags, thin plates/shells | `2` | `full` | `3 * nvert` | Pair positive collision `radius` with physical `thickness` and `elastic2d="both"` (or `"stretch"`). Required for flat 2D sheets (cloth, plates). |
| Compliant solids or shell cages | `2` or `3` | `trilinear` | `3 * (cx+1)*(cy+1)*(cz+1)` volume (`24` for `1 1 1`); boundary nodes only for shell (`78` for `2 2 2`) | **Default for compact solids and shells.** Two independent choices: `dim` picks the embedded/collision mesh (`2` surface triangles, `3` tets); `elastic2d` picks mechanics (`"none"` = 3D volume/cut-cell, `bunny_multicell.xml`; else = shrink-wrapped triangle shell cage on boundary nodes only, `bunny_shell.xml`; both at `dim=3` in `hollow_vs_solid.xml`). Under-predicts volume bending deflection by 50-98% at 1-8 cells; supports `yield`. |
| 3D beams or solids that bend | `2` or `3` | `quadratic` | `3 * (2*cx+1)*(2*cy+1)*(2*cz+1)` (`81` for `1 1 1`) | **CPU-only (use `trilinear` for MJWarp).** Volume-only (`elastic2d="none"`) with independent `dim` (`2` triangles as in `bunny_quadratic.xml`, `3` tets), without shear locking: -6% / -2% bending error at `cellcount="2 1 1"` / `"4 1 1"` (`mechanisms/cantilever.xml`); supports `yield`. |
| Fine local indentation (`3`) or 2D shell bend plasticity (`2`) | `2` or `3` | `full` | `3 * nvert` | Highest cost in 3D and still stiff in bending (-56% / -25% bending error at 17x3x3 / 33x5x5 for 3-15x the cost of `quadratic`); use only when localized 3D dents/yield (`model/plastic/clay.xml`) or 2D shell bending plasticity (`paper.xml`, `foil.xml`) need per-vertex DOFs (1D rods also support bending/torsion `yield`). |
| Planar compliant mechanisms (e.g. Fin-Ray) | `2` or `3` | `2d` | `2 * nvert` | X-Y slide DOFs in parent frame (`model/flex/gripper_2d.xml`); parent body may have joints even when unpinned. |
| Hollow pressurized / spherical-like blobs | `2` or `3` | `radial` | `nvert - 1` (+6 parent `freejoint`) | 1 radial slide DOF per shell vertex; center vertex `0` is pinned to the parent (`type` `box`/`cylinder`/`ellipsoid`, `model/flex/softbox.xml`). Add a parent `<freejoint/>` for free motion. |
| Exact non-convex rigid collider | `2` or `3` | `rigid="true"` | `0` extra DOFs | Pins all vertices to parent body (auto-set if all points are pinned); exact triangle/tet collisions without convex hulling or SDFs (static or slide-only parent under IPC). |
| Snap-fit connectors, plugs, cages & latches | `2` | `rigid="true"` + `trilinear` | `0` (cage) + `1` (slide latch) or `3 * (cx+1)*(cy+1)*(cz+1)` | Combine `rigid="true"` static concave cages with 1-DOF `rigid="true"` spring-slide latches (static-frame planar detents) or `dof="trilinear"` `cellcount="2 1 1"`/`"4 1 1"` cantilevered beams, plus stiff `dof="trilinear"` `cellcount="1 1 1"` free 6-DOF plugs (merge co-moving sub-parts; use `rigid="true"` only on static or slide-only carriers) under `<contact ipc="true"/>` (`osfp.xml`, `usbc.xml`, `rj45.xml`). Runs in CPU and MJWarp. |
| High-res visual skin over coarse flex or links | -- | `<skin>` | `0` physics DOFs | Hide coarse physics `<flexcomp group="3">` (`0..2` visible, `3..5` hidden) and bind `<deformable><skin group="0" inflate="...">` (`spec.add_skin()`) via `<bone body="<flex>_<i>"/>`. |

-   **Guardrails ([`references/benchmarks.md`](references/benchmarks.md)):** 1D
    rod if length > 5x thickness; for bending use `quadratic` with >= 2 span
    cells on CPU (`trilinear` under-predicts bending deflection by 50-98% at
    1-8 cells, but is required for MJWarp GPU parity — tune `young` on a
    `4 1 1` `trilinear` lattice for GPU latches/flaps); DOF spacing
    `<= 0.5 * contact_radius` under contacts (`quadratic` cheapest on CPU);
    compact solids default to `trilinear` `1 1 1` (24 DOFs, exact uniform
    strain) or `2 2 2` (81 DOFs); `dof="full"` > ~100 3D vertices only for
    local dents/plasticity. **Interpolated lattices need a non-degenerate 3D
    bounding box** -- flat sheets (cloth, plates) must use `dof="full"`.
-   **`<flexcomp type="...">` (`.. _body-flexcomp:`):** `grid` (centered at
    `+-0.5*(count-1)*spacing` on `pos`), `circle` (`dim=1`), `square`/`disc`
    (`dim=2`), `box`/`cylinder`/`ellipsoid` (`dim="3"` solid or `dim="2"` open
    box, `basket.xml`), `direct` (`point`/`element`, `bag.xml`; `dim="1"`
    auto-chains `[0,1, 1,2, ...]`, `coil.xml`), `mesh`/`gmsh` (Sec. 5). Per
    `.. _body-flexcomp-mass:`, each point gets `mass / npnt` even if `<pin>`.

## 2. Deformation Models, Integrators & Solvers

### Track A: Continuum `<elasticity>` + `integrator="discrete"`

Implicit position-stiffness (`integrator="discrete"`) integrates `<elasticity>`,
springs, and servo `kp` in `M_hat = M + h*D + h^2*K`, stable up to `0.016` s
(`Euler` is explicit: `h < 2 / (damping * omega_max^2)` -- `< 0.1` ms at
`damping="0.005"` and `0.2`-`0.5` ms undamped on the benchmark cantilever),
adds numerical damping `damping = timestep`
([`references/benchmarks.md`](references/benchmarks.md)), stores `qacc =
(v_next - v)/h`, and skips `refsafe` on equalities. The unconstrained smooth
solve `qacc_smooth = (M_hat)^-1 f` (`mj_effSolve`) follows `opt.solver`: 1D
rods and non-interpolated 2D flexes use a per-step 3x3-block sparse Cholesky
factor (1 iter on rods/2D stretch, a few on 2D bend); otherwise, `Newton`
solves `M_hat` directly by sparse/dense Cholesky (no iteration cap), whereas
`CG` uses symmetric Gauss-Seidel (SGS) preconditioned PCG up to `opt.iterations`
(hitting the cap warns `"Flex stiffness is too ill-conditioned..."` as
`mjWARN_INERTIA`, leaving `qacc_smooth` unconverged).

-   **`solver="Newton"` (default -- unless factorization is prohibitive):**
    Sparse-Cholesky factors `M_hat` directly (skipping the redundant
    unconstrained `qacc_smooth` solve on constrained steps; `gradient ~
    1e-12`-`1e-15`). Supports all `dof` modes, articulated attachments (`<pin>`
    on jointed bodies, `<connect>`, `<weld>`, `2d`, `radial`), and `ipc`
    (`tolerance="1e-6"`, `iterations="150"`-`"400"` in contact-rich scenes).
-   **`solver="CG"` (energy-accurate vs. `Newton` force-accurate):** `Newton`
    drives `gradient` (unbalanced generalized force) to `~1e-15`; `CG` stops
    once `improvement` (per-iteration drop in step-error energy) is below
    `tolerance`, so stiff-mode positions match `Newton` but
    `gradient ~ O(sqrt(tolerance))`
    ([`benchmarks.md`](references/benchmarks.md)), preconditioned by 3x3 flex
    blocks plus per-tree dense Cholesky blocks on coupled rigid trees. Faster
    at high 3D/cloth fill-in below `opt.iterations` (`clay`, `press`, `floppy`,
    `poncho`, `poncho_edgeequality`, `bag`, `bag_hoop`, `bunny_multicell`,
    `bunny_quadratic`, `bunny_shell`, `basket`, `plate`, `sphere_full`); on
    large 2D `ipc` cloth (`bag`, `bag_hoop`), pair `tolerance="1e-5"` with
    `iterations="500"` (`1e-6` can push full lifts slower than `Newton`). Use
    `Newton` if `gradient < tolerance` is needed or `CG` stalls/drifts (`PGS`
    and dual `noslip` fail under `discrete`; `<flag primalnoslip="enable"/>` +
    `sleep`/`island` ok sans `ipc`).
-   **Material `<elasticity>`:** `young` in `Pa` (`1e4`-`1e5` foam, `1e6`-`2e7`
    rubber/rods); **keep 3D `poisson <= 0.45`** in `[0, 0.5)` (`0.5` locks &
    fails compile); `damping` in **seconds** (`0.002`-`0.05` s in `D = damping *
    K`, so scaling `young` by `alpha` scales `D` unless `damping /= alpha`).

### Track B: `<edge equality="...">` + `integrator="Euler"` / `"implicitfast"`

For soft parts -- or parts whose exact material response does not matter -- in
scenes that must stay on `Euler` or `implicitfast`, replace `<elasticity>` with
soft constraints: stiffness comes from `solref`/`solimp` (not `young`), and
`refsafe` clamps **every** `timeconst >= 2 * timestep` (**equalities included**;
only `discrete` skips this), capping stiffness by `timestep`. Constrain edges
(`equality="true"` on `full`/`radial`/`2d`) or strain (`equality="strain"`, the
**only** mode on `trilinear`/`quadratic`; disables `yield`); `young > 0` fails
except on 1D rods and `elastic2d="bend"` (Sec. 8). **Set `solref`/`solimp` on
`<edge>`** (ignores `<default><equality>`) with **`timeconst <= 0.005` s** (at
`timestep="0.002"`, `< 0.004` is silently raised to `0.004`; 0.8% vs. 2.8%
stretch at 17v vs. 33v, [`references/benchmarks.md`](references/benchmarks.md)):

```xml
<mujoco model="compliant_pad">
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <worldbody>
    <geom name="target" type="sphere" size="0.015" pos="0 0 0.08" contype="2" conaffinity="2"/>
    <body name="finger" pos="0 0 0.11">
      <joint name="grip" type="slide" axis="0 0 1" damping="1.0"/>
      <geom type="box" size="0.02 0.02 0.005" pos="0 0 0.008"/>
      <flexcomp name="pad" type="grid" dim="3" count="4 4 2" spacing="0.01 0.01 0.008" radius="0.001" mass="0.05">
        <pin gridrange="0 0 1 3 3 1"/>
        <edge equality="true" solref="0.005 1" solimp="0.95 0.99 0.001 0.5 2"/>
        <contact selfcollide="none" contype="2" conaffinity="2"/>
      </flexcomp>
    </body>
  </worldbody>
</mujoco>
```

## 3. Canonical MJCF Recipes by Geometry

### 3.1 -- 1D Discrete Elastic Rods (Cables, Wires, Coils & Beams)

1D `<elasticity>` models **bending and torsion only** (`.. _CRod:`); pair it
with `<edge equality="true" solref="0.003 1"/>` (`timeconst <= 0.005`):

```xml
<mujoco model="clamped_cable">
  <compiler autolimits="true"/>
  <option timestep="0.002" integrator="discrete" solver="Newton" tolerance="1e-6"/>
  <worldbody>
    <body name="mount" pos="0 0 0.5">  <!-- x in [-0.04, 0.6]: v1 at mount, v16 at slider -->
      <flexcomp name="cable" type="grid" dim="1" count="17 1 1" pos="0.28 0 0"
                spacing="0.04 1 1" radius="0.005" mass="0.06" rgba="0.8 0.25 0.15 1">
        <pin id="0 1"/>  <!-- Clamps edge 0; cable_twist is the last edge's hinge -->
        <edge equality="true" solref="0.003 1" solimp="0.99 0.999 0.001"/>
        <elasticity young="4e6" shear="1.5e6" damping="0.005" section="circle"/>
        <contact condim="3" selfcollide="auto"/>
      </flexcomp>
    </body>
    <body name="slider" pos="0.6 0 0.5">
      <joint name="slide_x" type="slide" axis="1 0 0" damping="0.5"/>
      <geom type="sphere" size="0.01" mass="0.05" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <equality><connect body1="cable_16" body2="slider" anchor="0 0 0" solref="0.002 1"/></equality>
  <actuator><motor name="twist_drive" joint="cable_twist" ctrlrange="-0.005 0.005"/></actuator>
</mujoco>
```

-   **Twist joints & clamping:** Open elastic rods add 1 twist hinge per edge
    (`<name>_twist_0` ... `<name>_twist`, under world) + 3 slides/vertex. `<pin
    id="0 1"/>` clamps edge 0 (omits `_twist_0`); `id="0"` is a ball anchor.
-   **Clamp offset (root `x = 0`, tip `x = L` with `<pin id="0 1"/>`):** Zero
    offset (`x_0 = 0`) clamps edge `0` inside `[0, L]`, making bending ~9-18%
    stiff and torsion `-1/(n - 1)` stiff at 9-17v; place `x_0` behind the root:
    -   *Pure torsion (`<name>_twist`):* **Full-segment offset** `x_0 =
        -spacing` (`spacing = L/(n - 2)`, `grid` `pos` x `= (L - spacing)/2`)
        gives **0% twist error from 9v** (`nv = 28`, as in `clamped_cable`).
    -   *Cantilever bending:* **Half-segment offset** `x_0 = -0.5*spacing`
        (`spacing = L/(n - 1.5)`, `grid` `pos` x `= (L - 0.5*spacing)/2`) gives
        **-1.5% to -0.1% sag error at 9-17v** (use `>= 30` edges if combined).
-   **Sections & rest curvature:** `section="circle"` sets `I, J` and collision
    size from `radius > 0`, so `grid` needs `spacing > 2*radius + margin` (`n <
    L/(2*radius) + 1.5`; use 9-15 `grid` vertices or `direct` if `2*radius`
    nears `L/15.5`). `section="box" sectionsize="hy hz"` sets `(half-y, half-z)`
    along `x` (omit `radius`); `shear` overrides `G = young/(2*(1 + poisson))`.
    `qpos0` bends `> 1e-4 rad` (`coil.xml`) are stress-free; author straight to
    store pre-load energy.
-   **`<composite type="cable">` migration:** `count`/`curve`/`vertex` ->
    `grid`/`circle`/`direct` + `<edge equality="true"/>`; `<geom size="r">` ->
    `radius="r"`; `bend`/`twist` -> `<elasticity young shear damping>`;
    `initial` `none`/`ball`/`free` -> `<pin id="0 1"/>` / `"0"` / unpinned.

### 3.2 -- 2D Cloth, Membranes & Thin Shells (`dim="2"`)

2D flexes decouple collision `2*radius` from `thickness` (stretch `~ thickness`,
bend `D = young * thickness^3 / (12*(1 - poisson^2))`). Bending uses an
area-weighted Crouzeix-Raviart ($CR_1$) shell model with full Poisson coupling
and zero rest force on curved meshes, so `type="grid"` works cleanly for both
cloth/drape and plate/shell bending without the old uniform-diagonal hinge
anisotropy (-3.1% simply supported and -0.3% clamped error at 33x33 in
[`references/benchmarks.md`](references/benchmarks.md)):

```xml
<mujoco model="cloth_drape">
  <option timestep="0.002" integrator="discrete" solver="Newton" tolerance="1e-6" iterations="300"/>
  <worldbody>
    <geom name="floor" type="plane" size="1 1 0.1"/>
    <geom name="pedestal" type="sphere" size="0.2" pos="0 0 0.2"/>
    <flexcomp name="cloth" type="grid" dim="2" count="15 15 1" pos="0 0 0.5"
              spacing="0.04 0.04 0.04" radius="0.003" mass="0.2" rgba="0.85 0.35 0.25 1">
      <elasticity young="5e4" poisson="0.35" thickness="1.5e-3" elastic2d="both" damping="0.01"/>
      <contact selfcollide="auto" solref="0.008 1" solimp="0.95 0.99 0.0005"/>
    </flexcomp>
  </worldbody>
</mujoco>
```

```python
# Staggered type="direct" plate mesh: odd rows shifted by dx/2, (ny-1)/(nx-1) ~ 2/sqrt(3)
dx, ys = a / (nx - 1), np.linspace(-a / 2, a / 2, ny)  # e.g. nx, ny = 25, 29 (<5% Kirchhoff err)
rows = [(dx * np.arange(nx) if j % 2 == 0 else
         np.r_[0.0, dx * np.arange(nx - 1) + dx / 2, a]) - a / 2 for j in range(ny)]
s, elems = np.cumsum([0] + [len(r) for r in rows]), []
for j in range(ny - 1):
  i = k = 0
  while i < len(rows[j]) - 1 or k < len(rows[j + 1]) - 1:
    step_i = k == len(rows[j + 1]) - 1 or (i < len(rows[j]) - 1 and rows[j][i + 1] <= rows[j + 1][k + 1])
    elems += [s[j] + i, s[j] + i + 1, s[j + 1] + k] if step_i else [s[j] + i, s[j + 1] + k + 1, s[j + 1] + k]
    i, k = i + int(step_i), k + int(not step_i)
point_attr = ' '.join(f'{v:.8g}' for j, r in enumerate(rows) for x in r for v in (x, ys[j], 0.0))
elem_attr = ' '.join(map(str, elems))  # <flexcomp dim="2" type="direct" point=... element=...>
```

-   **`spacing`, `elastic2d` & `thickness`:** Generators reject `spacing < 2 *
    radius + margin` (keep `>= 5 * radius` against fold locking). **`elastic2d`
    defaults to `"none"`** (zero elastic force on `dof="full"` cloth!) and
    `thickness` defaults to `-1` (error): set `"both"`/`"stretch"`/`"bend"` with
    `thickness > 0`.
-   **Woven cloth (`shear`):** Woven fabric shears along its bias far more
    easily than it stretches along its threads. On 2D flexes and interpolated
    shells with `elastic2d="stretch"`/`"both"`, `<elasticity shear="G"/>` sets
    the in-plane shear modulus alone (`0` = isotropic
    `young / (2*(1 + poisson))`): stretching along the material axes and
    bending stay isotropic. On interpolated shells, material axes follow the
    coarse cage quads; on non-interpolated 2D flexes, they come from
    `texcoord` (first axis: `u` increasing at constant `v`), so they move with
    the flex. `grid`/`square`/`disc` generate it (`grid`: first axis = its
    `x`, including via `make_flex`); other types and `<flex>` must supply
    `texcoord`. On non-interpolated 2D flexes, missing/degenerate `texcoord` is a
    compile error; stretching `yield` with `shear > 0` is a compile error on
    both.
-   **Triangle quality:** Avoid sliver triangles from surface reconstructions:
    the condition number of a triangle's stretching metric grows as
    `1/angle^4` (and with `G_iso/G`). It exceeds what `float32` (`MJWarp`)
    resolves (`1/eps = 8e6`) for every triangle below `~1 deg`, and for
    elongated ones up to `~3 deg` (`~7 deg` at `shear = 0.01 * G_iso`). The
    compiler warns about such triangles: forces on them are inaccurate in
    `float32` and rollouts diverge from CPU. Remesh, e.g. with `TriWild`.
-   **Interpolated shells (`dof="trilinear"`, `dim="2"` or `"3"`):**
    `elastic2d != "none"` wraps the surface in a shrink-wrapped coarse closed
    triangle shell cage (`bunny_shell.xml`, boundary nodes only, 4-node linear
    barycentric vertex tracking; `dof="quadratic"` and `equality="strain"` are
    volume-only — double `cellcount` with `dof="trilinear"` and use
    `elastic2d="both"` instead). Membrane stretching uses StVK triangle
    elasticity and bending shares the implicit area-weighted $CR_1$ engine with
    damping and bending `yield` plasticity. **Standalone shells need
    `elastic2d="both"`** (`"bend"` alone has zero membrane stiffness).

### 3.3 -- 3D Volumetric Solids & Elasto-Plasticity (`dim="3"`)

```xml
<mujoco model="soft_and_plastic">
  <option timestep="0.002" integrator="discrete" solver="Newton" tolerance="1e-6" iterations="200"/>
  <worldbody>
    <geom name="floor" type="plane" size="1 1 0.1"/>
    <body name="sponge_frame" pos="-0.25 0 0.2">  <!-- 2x2x2 trilinear = 81 DOFs -->
      <flexcomp name="sponge" type="grid" dim="3" dof="trilinear" count="6 6 6"
                cellcount="2 2 2" spacing="0.03 0.03 0.03" radius="0.002" mass="0.3" rgba="0.2 0.7 0.7 1">
        <elasticity young="3e4" poisson="0.2" damping="0.01"/>
        <contact selfcollide="none" solref="0.005 1"/>
      </flexcomp>
    </body>
    <body name="clay_frame" pos="0.25 0 0.04">  <!-- pinned iz=0, smooth shading -->
      <flexcomp name="clay" type="grid" dim="3" count="9 9 4" radius="0.002"
                spacing="0.02 0.02 0.02" mass="0.5" flatskin="false" rgba="0.78 0.4 0.22 1">
        <pin gridrange="0 0 0 8 8 0"/>
        <elasticity young="4.5e4" poisson="0.0" damping="0.02" yield="0.002"/>
        <contact condim="1" selfcollide="none" solref="0.004 1" solimp="0.98 0.995 0.001"/>
      </flexcomp>
    </body>
    <body name="stamp" pos="0.25 0 0.115"><freejoint/><geom type="sphere" size="0.04" mass="0.12"/></body>
  </worldbody>
</mujoco>
```

-   **Plasticity (`yield`, `.. _flex-elasticity-yield:`):** Dimensionless von
    Mises (`J2`) yield strain (`0` = elastic) in `data.plastic` (Sec. 6) on
    `full` (1D rod bending & torsion, 2D shell stretch & bending, 3D stretch)
    and `trilinear`/`quadratic` (3D cells, 2D stretch & bending; disabled by
    `equality="strain"` on 3D volumes). Set
    `flatskin="false"` for smooth shading (`box`/`cylinder`/3D `grid` set
    `"true"`, `<flex>` `"false"`).
-   **Experimental Neo-Hookean (`flex.elastic3d`, `MjSpec`-only):** Set
    `flex.elastic3d = 1` after `make_flex` (`0` = default StVK; `1` = simplified
    Stable Neo-Hookean, `dim=3`, `dof="full"`, `integrator="discrete"` only). No
    MJCF attribute -- `spec.to_file()` raises `FatalError` (cache compiled
    `.mjb` via `mj_saveModel` + `MjModel.from_binary_path`; avoid
    `spec.to_xml()`). Use on `dof="full"` 3D tets under compression to avoid
    StVK softening (`+2.5%` vs. `+9.4%` block error; `P1` tets still lock near
    `poisson = 0.5`, [`references/benchmarks.md`](references/benchmarks.md)).

## 4. Pinning & Rigid-Body Attachments

### Pinning to the Parent Body (`<pin>`, `.. _flexcomp-pin:`)

Pinned points bind to `<flexcomp>`'s **named** parent body (`flex_vertbodyid`/
`flex_nodebodyid`) with **0 extra bodies/DOFs** (pinning all auto-sets
`rigid="true"`). Parent may be `<worldbody>`, a 0-DOF `<body>`, or jointed (when
`>= 1` point is pinned):

-   **`id`/`range` vs. `grid`/`gridrange`:** `<pin id="0 1 2"/>` or `range="0
    8"` (inclusive). `grid`/`gridrange` (`dim="2"`/`"3"` only; fails on `"1"`)
    take `dim` ints/point or `2*dim`/range (`"0 0 14 0"`, `"0 0 0 8 8 0"`).
-   **Interpolated & pruned nodes (`trilinear`/`quadratic`):** `id`/`range`
    index nodes (`z` fastest, `y`, `x`); `grid`/`gridrange` use `0..p*cx` (`p` =
    1 or 2), even on `mesh`/`gmsh`. Cut-cell and shell modes **auto-pin
    empty/interior nodes** -- inspect `[b.name for b in spec.bodies]` first.

### Attaching Remote Vertices / Nodes (`<connect>`)

Attach remote ends to moving bodies (`model/flex/mechanisms/cantilever.xml`):

```xml
<mujoco model="cantilever_3d">
  <option timestep="0.002" integrator="discrete" solver="Newton" tolerance="1e-6"/>
  <worldbody>
    <body name="clamp" pos="0 0 0.5">  <!-- 17x3x3 (L=0.48 m): ix=0 at clamp -->
      <flexcomp name="beam" type="grid" dim="3" dof="quadratic" count="17 3 3"
                cellcount="2 1 1" spacing="0.03 0.02 0.02" pos="0.24 0 0" radius="0.001" mass="0.15">
        <pin gridrange="0 0 0 0 2 2"/>  <!-- pins all 9 root nodes on ix=0 face -->
        <elasticity young="5e6" poisson="0.25" damping="0.005"/>
        <contact selfcollide="none" contype="0" conaffinity="0"/>
      </flexcomp>
    </body>
    <body name="tip" pos="0.48 0 0.5"><freejoint/><geom type="box" size="0.02 0.02 0.02" mass="0.1"/></body>
  </worldbody>
  <equality>  <!-- 4 end-face corner nodes (ix = 2*cx = 4) lock 6-DOF tip pose -->
    <connect body1="beam_4_0_0" body2="tip" anchor="0 0 0" solref="0.002 1"/>
    <connect body1="beam_4_0_2" body2="tip" anchor="0 0 0" solref="0.002 1"/>
    <connect body1="beam_4_2_0" body2="tip" anchor="0 0 0" solref="0.002 1"/>
    <connect body1="beam_4_2_2" body2="tip" anchor="0 0 0" solref="0.002 1"/>
  </equality>
</mujoco>
```

1.  **Body names, `anchor` & `solref`:** Unpinned vertices create `<name>_<i>`;
    nodes create `<name>_<ix>_<iy>_<iz>`. **`anchor` is in `body1`'s frame**
    (`"0 0 0"` on `<flex_node>`); set `solref="0.002 1"` (`~timestep`) so heavy
    payloads do not droop mm under `0.02 1` (measure deflection at
    `data.flexvert_xpos`, not payload).
2.  **`<connect>` count vs. `<weld>`:** **1** = ball joint; **2** adjacent 1D
    rod vertices = clamped tangent; **3+ non-collinear** (4 corners) = 6-DOF
    pose lock. `<weld>` to a flex vertex/node locks world orientation (3 slides
    only).
3.  **Collision isolation (`contype`/`conaffinity`, NOT `<exclude>`):**
    `<exclude>` **does NOT filter `flex:geom` contacts**. Use `contype="0"
    conaffinity="0"` on fittings (`cantilever.xml`), or `2`/`2` on pads and
    `contype="2" conaffinity="1"` on grasped objects while fingers stay on `1`
    (`gripper.xml`).
4.  **`mocap="true"` rule:** Non-interpolated (`full`/`radial`/`2d`) elastic
    flexes reject `mocap="true"` when **`dim > 1` or `damping > 0`**.
    `trilinear`/`quadratic`, undamped 1D rods, and `<edge equality="true"/>`
    work on mocap; else `<weld>` a free body to the mocap.

## 5. Collisions, Meshing & Memory Sizing

-   **Self-collision & contact caps (`.. _flex-contact:`):** `selfcollide`
    defaults to `"auto"` (`sap` 1D/2D, `bvh` 3D); use `"none"` if non-folding,
    never `"narrow"` (`O(N^2)`). Interpolated self-collision skips same/adjacent
    cells (needs `cellcount >= 3`); self-collisions ignore `margin`/`gap`.
    Interpolated flexes cap at 50 contacts/geom (`mjMAXCONPAIR`). Under heavy
    indenters, use `solref` ~ `2*timestep` + `"0.9999 0.9999 0.001"` `solimp`.
-   **Solver contacts vs. `ipc`:**
    -   *Grasping / exact stiction / `condim="4"`/`"6"` / general contact:* Use
        standard solver contacts with `<option cone="elliptic" impratio="10"/>`
        and `condim="4"`/`"6" priority="1"` (exact Coulomb cone,
        torsional/rolling friction; `drape.xml`, `pinch.xml`).
    -   *IPC (`<contact ipc="true"/>`):* Barrier AL+CCD contact for
        `dim="2"` flexes (including `rigid="true"` concave housings/plugs with 0
        extra flex DOFs on static or pure slide-only bodies), interpolated
        (`trilinear`/`quadratic`, volume or shell) `dim="2"`/`"3"` flexes
        (e.g., multi-cell cantilevered latches or almost-rigid ABD meshes), and
        positive-radius circular `dim="1"` flexes with isotropic lagged Coulomb
        sliding friction (`condim >= 3`, `1e-3` m/s slip threshold; `condim="1"`
        for frictionless; `discrete` + `Newton`/`CG`; static or slide-only
        parent bodies; no `sleep`/`fwdinv`). Static `sdf` geoms (mesh octree and
        analytic plugins) are supported for `dim >= 2` at flex vertices only
        (smooth curved/concave obstacles such as `bowl_sdf.xml`; use finer flex
        meshes or `rigid="true"` flexes for sharp ridges/rims narrower than the
        flex edge length). For `dim="2"` flex-flex pairs, IPC
        rest standoff is `min(r1, r2, 1 mm)`, so size `radius` strictly below
        the tightest physical clearance in 1:1 connector assemblies (`bag.xml`,
        `knot.xml`, `osfp.xml`, `usbc.xml`, `rj45.xml`). On large 2D IPC cloth
        where sparse Cholesky fill-in dominates (`bag.xml`, `bag_hoop.xml`), use
        `solver="CG" tolerance="1e-5" iterations="500"`. Per-flex
        `<contact ipc="true"/>` (`flex_ipc=1`, default `false`; or
        `<default><flex><contact ipc="true"/></flex></default>` model-wide) lets
        IPC and standard constraint-solved flexes coexist in the same model (the
        legacy model-wide `<flag ipc="enable"/>` is deprecated and acts as an
        override).
    -   *Snap-fit connectors & tight insertions (`osfp.xml`, `usbc.xml`,
        `rj45.xml`):* Use IPC flexes when tunneling-free sub-mm clearances and
        latch retention matter without hand-decomposing concave cages or
        hand-rigging fixed-tendon cam linkages (note: `osfp.xml`, `usbc.xml`,
        and `rj45.xml` show slide-only plugs with cantilevered `4 1 1` bending
        latches — not the 1-DOF slide latch, free 6-DOF plug, or `<connect>`
        patterns below):
        -   **Static concave cage/receptacle:** `dim="2"` `rigid="true"`
            `<flexcomp>` (`0` extra DOFs; exact concave triangle mesh).
        -   **Static-frame linear latches / detents (lean default):** `dim="2"`
            `rigid="true"` `<flexcomp>` on a 1-DOF
            `<joint type="slide" stiffness="..." damping="..."/>` (`1` DOF per
            latch, exact detent mesh, real spring stiffness without shear
            locking; e.g., `10–15 kN/m` for `>= 125 N` OSFP-class retention).
            Because a `rigid="true"` flex adds no mass/inertia to its parent
            body, declare an explicit `<inertial>` on the sliding body (as
            `osfp.xml` does for its carrier) to satisfy `mjMINVAL`. Slide joints
            only — IPC forbids hinges, ball, or free joints on any `<pin>` or
            `rigid="true"` parent chain (for plug-mounted latches on rotating
            6-DOF plugs, keep a `dof="trilinear"` flex unpinned under
            `worldbody` and attach its root nodes with
            `<connect solref="0.002 1"/>`, or merge it into the plug flex;
            default `solref` lets latch roots pull 0.2–0.6 mm off the plug under
            load, which swamps sub-mm clearances).
        -   **Compliant cantilevered latches / clips (when continuous bending
            matters):** `dim="2"` `dof="trilinear"` `cellcount="2 1 1"` or
            `"4 1 1"` with `<pin>` at the root nodes on a static or slide-only
            parent (or unpinned + `<connect solref="0.002 1"/>` on rotating
            6-DOF plugs) and `<elasticity elastic2d="none"/>` (avoid `1 1 1`
            cantilevers with scaled-down `young`, which shear-lock or slip under
            retention tug). Use `dof="trilinear"` rather than `dof="quadratic"`
            for **MJWarp GPU parity**.
        -   **Moving plug/housing & co-moving parts:** Use a stiff unpinned
            `dof="trilinear"` `cellcount="1 1 1"` (`24` DOFs) flex attached via
            `<connect solref="0.002 1"/>` for free 6-DOF robot-grasped plugs
            (IPC forbids rotations on `rigid="true"` bodies). **Merge rigidly
            co-moving sub-parts** (e.g., left/right unlatch cams on the same
            pull-tab) into a single flex to save `24` DOFs and `8` `<connect>`
            equalities per pair. Reserve `rigid="true"` moving plugs for
            slide-only bench rigs (`osfp.xml`).
        -   **Clearance & opt-in:** Enable `<contact ipc="true"/>` (or
            `<default><flex><contact ipc="true"/></flex></default>`) and set
            `radius` strictly below the tightest physical clearance (e.g.,
            `3.5e-5` m in `osfp.xml`), isolating non-mating pairs via
            `contype`/`conaffinity`.
        -   **Speed vs. fidelity:** In scenes already running
            `integrator="discrete"` + IPC (e.g., cables), 1–2 lean IPC
            connectors add ~25–35% per-step cost; in isolated or pure-rigid
            scenes, lean free-plug IPC is ~2.4–3.8x slower than hand-rigged
            convex decomposition (~1.4–1.9x for slide-only `rigid="true"`
            rigs). Hand-rigged rigid convex decomposition is faster and seats
            well under smooth, velocity-controlled insertions, but penalty
            contacts can pop out on sharp impulsive tugs or axial+wiggle loads
            (an RL exploit), tunnel past thin rear stops on fast impacts, or
            jam under strong in-bore side-loads. Prefer IPC when
            zero-penetration latch retention, non-tunneling stops, or fast
            CAD-to-sim authoring without manual convex decomposition and tendon
            rigging matters.
    -   *AL-IPC flex adhesion (`<contact adhesion="..." gap="..."
        adhesionside="..."/>`):* Cohesive contact requiring
        `<contact ipc="true"/>` + `integrator="discrete"` on IPC-supported
        `dim >= 2` flexes (`full` 2D or interpolated `trilinear`/`quadratic`
        2D/3D; ignored without `ipc`; not 1D rods or non-interpolated 3D).
        -   **Parameters:** `adhesion` sets peak tensile stress `sigma`
            (`N/m^2`) with mesh-invariant fracture energy
            `G_c = 0.5 * sigma * d_a`; `gap` sets detachment range `d_a`
            (defaults to `2*ghat` = `6 mm` when `0`, and also expands non-IPC
            contact buffers); `adhesionside` (`both`, `pos` for `+n`, `neg` for
            `-n`) selects sticky face(s) on 2D shells.
        -   **Latching & zero snap-in:** Approaching surfaces exert zero pull
            until physical contact latches the bond; active tensile tension is
            stored as negative values in `data.flexvert_lambda`.
        -   **Supported pairs & friction:** Adheres to static geoms
            (`body_weldid == 0`) and other flexes (including self-adhesion),
            **not** moving rigid bodies; tangential shear adhesion couples into
            lagged Coulomb friction (`condim >= 3`).
        -   **`priority` mixing:** Higher `priority` overrides the partner
            (e.g., `priority="1" adhesion="0"` creates a non-stick release
            liner). Equal-priority flex--geom pairs sum forces
            (`flex_adhesion * area + geom_adhesion`, where `geom/adhesion` is
            per-vertex N using `geom/gap`); equal-priority flex--flex pairs
            take the stronger surface.
        -   **Tuning (`tape_peel.xml`, `tape_lift.xml`):** Choose `adhesion`
            comparable to or a few x substrate `young` on soft pads (e.g.
            `6200`-`8000 N/m^2` on `3.8e3`-`4.5e3 Pa` elastomer), `gap`
            `2`-`6 mm`, and thin shell `thickness` (`2.5e-4`-`1e-3 m`) for
            clean peel bending:

```xml
<mujoco model="adhesive_tape">
  <option timestep="0.002" integrator="discrete" solver="Newton" tolerance="1e-6" iterations="100"/>
  <worldbody>
    <geom name="plate" type="box" size="0.06 0.05 0.01" pos="0.06 0 0.01" condim="3" friction="1 0.005 0.0001"/>
    <geom name="liner" type="box" size="0.02 0.05 0.01" pos="-0.02 0 0.01" priority="1" adhesion="0"/>
    <flexcomp name="tape" type="grid" dim="2" count="9 3 1" spacing="0.015 0.015 0.015"
              pos="0.04 0 0.021" radius="0.001" mass="0.004" rgba="0.95 0.76 0.16 1">
      <elasticity young="5e6" poisson="0.2" thickness="5e-4" elastic2d="both" damping="0.002"/>
      <contact ipc="true" condim="3" friction="1 0.005 0.0001" selfcollide="none"
               adhesion="6000" gap="0.004" adhesionside="neg"/>
    </flexcomp>
    <body name="tab" pos="-0.02 0 0.021">
      <joint name="lift" type="slide" axis="0 0 1" stiffness="40" damping="60" springref="0.08"/>
      <geom type="sphere" size="0.004" mass="0.01" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <equality>
    <connect body1="tape_0" body2="tab" anchor="0 0 0" solref="0.004 1"/>
    <connect body1="tape_1" body2="tab" anchor="0 0 0" solref="0.004 1"/>
    <connect body1="tape_2" body2="tab" anchor="0 0 0" solref="0.004 1"/>
  </equality>
</mujoco>
```
-   **`type="mesh"` vs. `type="gmsh"`:** `type="mesh"` loads surface triangles
    (`dim="2"` XML default; **Python `make_flex` defaults `dim=3`**, pass `2`!).
    `dim="3"` connects faces to `origin` (star-convex; **omitting `origin`
    errors** unless `<mesh>` has `usertet`). Use `mesh="asset"` for `scale`/
    `refpos`. At `dim="2"`, `trilinear`/`quadratic` embeds triangles directly
    (cut-cell volume if `elastic2d="none"`, shell else); for non-convex `full`
    3D tets, export `type="gmsh"` v4.1/v2.2 (`fTetWild`/`Gmsh`, types `2`/`4`).
-   **Arena sizing (`.. _CSize:`):** Omitting `<size memory>` auto-sizes arena
    memory. Only on `mjWARN_CNSTRFULL`, set `<size memory="100M"/>`
    (`spec.memory = 100 * 1024**2`, not `spec.size.memory`); **never `"4M"`**.

## 6. Procedural Deformables in Python (`MjSpec`) & Runtime State

`body.make_flex(...)` expands `<flexcomp>` on a **named** `MjsBody`
(`spec.worldbody` is `"world"`; a jointless `add_body(name=...)` welds with `0`
extra DOFs) and returns `MjsFlex`:

```python
# MjsBody.make_flex(name, type=None, dim=3, dof=None, count=None, cellcount=None,
#   spacing=None, scale=None, radius=None, mass=1.0, inertiabox=0.005, equality=0,
#   rigid=0, flatskin=None, elastic2d=None, pos=None, quat=None, origin=None,
#   file=None, mesh=None, vfs=None, default=None) -> MjsFlex
import mujoco, numpy as np
spec = mujoco.MjSpec()
spec.option.timestep, spec.option.tolerance = 0.002, 1e-6
spec.option.integrator = mujoco.mjtIntegrator.mjINT_DISCRETE
spec.option.solver = mujoco.mjtSolver.mjSOL_NEWTON  # spec.memory = 64 * 1024**2
spec.worldbody.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1, 1, 0.1])
holder = spec.worldbody.add_body(name='soft_holder', pos=[0, 0, 0.2])  # 0 DOFs
flex = holder.make_flex(
    name='cube', type='grid', dim=3, dof='trilinear', count=[6, 6, 6],
    cellcount=[2, 2, 2], spacing=[0.03, 0.03, 0.03], radius=0.002, mass=0.4,
    equality=0)  # 0: none, 1: edge, 3: strain (2: removed)
flex.young, flex.poisson, flex.damping = 2e4, 0.2, 0.01
flex.selfcollide = mujoco.mjtFlexSelf.mjFLEXSELF_NONE  # flex.solref = [0.004, 1]
model = spec.compile()
data = mujoco.MjData(model)
mujoco.mj_step(model, data, 100)
assert data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0
assert np.all(np.isfinite(data.flexvert_xpos))
```

1.  **`make_flex` traps:** **`dim` defaults to `3`** (pass `dim=2` on cloth/
    surface meshes; 3-vectors `count`, `cellcount`, `spacing`, `scale`, `pos`,
    `origin` need len 3); **`radius` defaults to `None`** (inherits `0.005`
    from `main` default; must be `> 0` on circle rods); **parent needs `name`**;
    set `mesh.scale`/`uservert` **before** `make_flex` (never both `file=` &
    `mesh=`); pass `flatskin=0` (or set `flex.flatskin = False` after) on
    `box`/`cylinder`/3D `grid`.
2.  **`MjsFlex` fields:** Mirror XML except **`stressyield`** (XML `yield`;
    `flex.yield` is a `SyntaxError`!), `elastic3d` (`0`/`1`, Sec. 3.3),
    `elastic2d` = `0`-`3` (`none`/`bend`/`stretch`/`both`), `equality` =
    `0`/`1`/`3` (`3` adds 1 eq/cell: set `solref` on `name1`=flex),
    `adhesion` (peak IPC stress in `N/m^2`, paired with `gap`), and
    `adhesionside` (`0`/`1`/`2` for `both`/`pos`/`neg`).
3.  **Pinning in Python:** `make_flex` has no `pin` arg and omits rod twist
    joints; parse `<flexcomp>` via `MjSpec.from_string(xml)` + **`spec.attach(
    sub, site=..., prefix=...)`** on parent `MjSpec`, or use `spec.add_flex`.

| Expression | Shape / Type | Notes |
| :--- | :--- | :--- |
| `data.flexvert_xpos` | `(model.nflexvert, 3)` | World vertex positions (m) after `mj_forward`/`mj_step`; static-pinned points stay fixed. |
| `data.plastic` | `(model.nplastic,)` | Plastic strain (`yield > 0`) plus 1D rod reference frames and twists; saved by `mjSTATE_PLASTIC` (`mjSTATE_PHYSICS`). |
| `data.flexvert_lambda` | `(model.nflexvert,)` | Weighted IPC flex contact multipliers: positive = compressive normal load, negative = active tensile adhesion when not under compression (`0` when unbonded); zeroed by `mj_resetData` and not saved by `mj_getState`/`mj_setState`. |
| `data.contact[i]` | `MjContact` | Flex contacts set `flex`/`elem`/`vert >= 0`. |
| `data.solver[k]` | `MjSolverStat` | Last step stat on island `i` (`n = data.solver_niter[i]`): `k = i*mujoco.mjNSOLVER + n - 1`; force-accurate `Newton` reaches `gradient < opt.tolerance` (`~1e-15`), while energy-accurate `CG` stops once `improvement < opt.tolerance` at `gradient ~ O(sqrt(tolerance))` (`n == opt.iterations` flags cap stall). |
| `data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number` | `int` | Assert `== 0` in tests to catch transient `QACC` blowups. |

## 7. Batched GPU Simulation (`MJWarp`)

Tracks A and B run on **`MJWarp` (`mujoco_warp`, `impl='warp'`)** in `float32`
(`MJX-JAX` `impl='jax'` does **not** support flex; H100 vs. CPU timings in
[`references/mjwarp.md`](references/mjwarp.md), setup in
[`mujoco-accelerated`](../accelerated/SKILL.md)):

-   **Use for batched rollouts:** At `nworld=64` on H100, all 44 unmodified
    runnable flex scenes (of 54 across `model/flex/` and `model/plastic/`)
    finish 1000 steps with `0` NaNs and beat 1 CPU core (`1.8x`-`68.1x` vs. AMD
    EPYC 7B13); at `nworld=1` it is usually slower (`gripper_2d.xml`: `4.9x`
    slower at `1`, `9.5x` faster at `64` -- use CPU `mujoco.batch.Batch` /
    `mujoco.rollout` for small batches).
-   **Integrator & solver regimes:** **`Euler`** runs `<= 1.60` ms/step at `1`
    world across all 15 runnable scenes (`12` `Newton`, plus `3` `CG` on
    `basket`/`plate`/`sphere_full`, `18.1x`-`21.1x` at `64`). **`Newton` +
    `discrete`** (`16` runnable scenes, `opt.run_qacc_smooth = False` by
    default) runs 1D rods in `1.02`-`1.33` ms at `1` world via exact sparse
    `effChol` (`6.3x`-`12.8x` at `64`), reaches `18.2x`-`41.1x` at `64` on
    `gripper.xml` (`2.23` ms), `pinch.xml` (`3.99` ms, `29.0x` at `64`),
    `plastic/paper.xml` (`5.56` ms, `1.43x` faster than CPU at `1`), and
    `plastic/foil.xml` (`1.24` ms, `1.04x` faster than CPU at `1`), runs the
    1:1 trilinear IPC connectors (`osfp.xml`, `rj45.xml`, `usbc.xml`) in
    `1.34`-`1.50` ms (`1.8x`-`1.9x` at `64`), and runs `hollow_vs_solid.xml`
    in `2.37` ms (`17.7x` at `64`) and `strain.xml` in `1.11` ms (`13.0x` at
    `64`). **`CG` + `discrete`** (`12` unmodified runnable scenes: `bag`,
    `bag_hoop`, `bunny_multicell`, `bunny_shell`, `drape`, `floppy`, `poncho`,
    `poncho_edgeequality`, `press`, `plastic/clay`, `plastic/roller`,
    `plastic/torsion`) avoids dense fill-in and reaches `7.5x`-`68.1x` CPU
    throughput at `64` worlds (`drape.xml` `4.28` ms / `34.8x`, `poncho.xml`
    `5.17` ms / `30.7x`, `poncho_edgeequality.xml` `4.66` ms / `33.6x`,
    `plastic/roller.xml` `1.21` ms / `23.5x`, `plastic/clay.xml` `1.27` ms /
    `68.1x`). Unlike CPU, other `discrete` flexes keep parallel Jacobi PCG in
    `eff_solve` when `run_qacc_smooth` runs: serial per-world sweeps are much
    slower on GPU (`references/mjwarp.md`).
-   **2D and 3D trilinear `IPC` (`<contact ipc="true"/>` and `mjENBL_IPC`):**
    Both per-flex `flex_ipc` (`<contact ipc="true"/>`) and deprecated
    `<flag ipc="enable"/>` (`EnableBit.IPC`) run natively on non-interpolated
    and volumetric trilinear `dim="2"` flexes and volumetric trilinear `dim="3"`
    flexes on GPU (including mixed IPC and native-EFC flex scenes, and pinned
    trilinear pads on slide joints), and `opt.run_qacc_smooth = False` still
    computes pre-friction `qacc_smooth` for step-start broadphase while
    deferring only the post-friction smooth solve inside `ipc` (excluding `CG`
    with 1D bending rods). Unmodified `bag.xml` and `bag_hoop.xml` (default
    `CG` + `discrete`, 1000 steps) beat 1 CPU core even at `nworld=1` (`9.44`
    vs. `13.96` ms, `1.48x`; `10.17` vs. `12.38` ms, `1.22x`), reach `30.5x`
    (`0.458` ms/w) and `27.6x` (`0.448` ms/w) at `nworld=64`, and pass the
    `nworld=1` default `make_data` overflow check (`0` overflows, `0` NaNs).
-   **Size buffers (`make_data` / `put_data`):** Defaults overflow on 20/44
    unmodified runnable scenes (`nefc`, narrowphase, `njmax_nnz`, broadphase);
    `nconmax >= 16384`, `njmax >= 16384`, `njmax_nnz >= 1048576` cleared
    buffer-capacity overflows on all 44 (`model/plastic/paper.xml` still sets
    `epa_horizon` at `nworld=64` with `0` NaNs; check `--measure_alloc` /
    `d.overflow`).
-   **0D particle flexes (`dim="0"`):** Supported on `MJWarp` (analytic
    sphere-primitive/flex narrowphase, BVH self/cross-flex collision,
    `<contact adhesion="..."/>` Mohr–Coulomb cohesion and `gap` tensile bridges,
    contact Jacobian weights, and Warp raytracer sphere rendering;
    flex-`SDF`/`HField` remain unsupported). `model/flex/pour.xml` (`CG` +
    `implicitfast`) runs in `2.63` ms at `nworld=1` (`1.7x` slower than CPU)
    and `0.071` ms/w (`22.5x`) at `nworld=64`.
-   **Not supported:** IPC on 1D flexes, shell cages (`elastic2d != "none"` +
    `dof="trilinear"`), or quadratic flexes; IPC flex adhesion (`flex_adhesion`
    is supported only for `dim="0"` contact cohesion; `flex_adhesionside` is
    CPU-only); and IPC with capstan friction; `dof="quadratic"`, `rigid` flexes
    (except `dim="2"` under `integrator="discrete"`), non-IPC volumetric
    interpolated self-collision (shell cages and IPC trilinear self-collision
    are supported), flex-`SDF`/`HField`, `sleep` with `discrete`/`<edge
    equality="true"/>`, and contact sensor `linvel`/`angvel`.

## 8. Quick Troubleshooting Matrix

| Symptom / Error | Root Cause | Fix |
| :--- | :--- | :--- |
| Runtime error on `implicit`, `implicitfast`, `Euler`, or `RK4` | `<elasticity>` rejects `implicit`/`implicitfast`; `MjSpec` `flex.elastic3d = 1` rejects all non-`discrete` integrators | Set `<option integrator="discrete" solver="Newton"/>`. |
| `"PGS and noslip not yet supported"`, slow `Newton`, or unconverged `CG` | `discrete` flex rejects `PGS` and dual `noslip_iterations > 0` (without `<flag primalnoslip="enable"/>`); `Newton` factors can fill in at large `nv`, while energy-accurate `CG` stops once `improvement < tolerance` at `gradient ~ O(sqrt(tolerance))` and can hit `opt.iterations` on stiff coupled contacts | Use `Newton` when `gradient < opt.tolerance` is required or `solver_niter == opt.iterations`; use `CG` on large/high-fill-in meshes that finish below `opt.iterations`; keep `noslip_iterations="0"` or enable `<flag primalnoslip="enable"/>` with `Newton`/`CG`. |
| `mjWARN_INERTIA` (`"Flex stiffness is too ill-conditioned..."`) | `mj_effSolve` PCG on `M_hat` hit `opt.iterations` (under `solver="CG"`, or on tight-stack/matrix-free fallback under `Newton`), leaving `qacc_smooth` under-converged | Switch to `solver="Newton"` (direct Cholesky), increase `<option iterations="300"/>` (or `"500"`), or reduce `young` / mesh or lattice resolution. |
| Compile error on parent/ancestor joints or joint `damping` | Unpinned `full`/`trilinear`/`quadratic` flex under jointed body, or `<default><joint damping="..."/>` active on flex | Remove parent joints (or `<pin>` >= 1 node), and scope joint `damping` defaults away from `<flexcomp>`. |
| `"Spacing must be larger than geometry size"` or step-1 `QACC` | Procedural `spacing < 2*radius + margin` (compile error), initial overlap, or `Euler` with `<elasticity damping>` exceeding `2 / (damping * omega_max^2)` | Keep `spacing >= 5*radius`, use `integrator="discrete"` with `<elasticity damping="0.01"/>`, or set `selfcollide="none"`. |
| `dim="2"` zero stiffness, `"positive thickness"`, `"R0 is not orthonormal"`, or `"Pin grid..."` | `elastic2d` defaults to `"none"`; `thickness` defaults to `-1`; flat `dim="2"` interpolated lattice has degenerate 3D bounding box; `<pin grid>` int count mismatch | Set `elastic2d="both"`/`"stretch"` with `thickness > 0`, use `dof="full"` on flat sheets, and pass `dim` ints per `grid` point / `2*dim` per `gridrange`. |
| `"flex constraints and elasticity (young) cannot both be present"` | `<edge equality>` plus `young > 0` on a 2D/3D flex (only 1D rods and `elastic2d="bend"` allow both) | Drop `young` (Track B) or drop `<edge equality>` (Track A). |
| 3D beam too stiff; 1D rod stretches; or `"positive radius"` | `trilinear` under-predicts bending deflection by 50-98% and `poisson > 0.45` locks; `<edge equality>` stretch scales with `timeconst` (`>= 2*timestep` under `refsafe`) and vertex count | Use `dof="quadratic" cellcount="2 1 1"` (CPU-only; for MJWarp, tune `young` on `dof="trilinear" cellcount="4 1 1"`) and `poisson <= 0.45`; tighten `<edge equality="true" solref="0.002 1"/>` (`discrete`) and `radius > 0`. |
| Cloth slides or creeps on static sphere; or `<connect>` end jitters | `condim="1"` or `friction="0"` disables friction (or `ipc` lagged friction creeps up to `1e-3` m/s); `<exclude>` ignores `flex:geom` pairs so attached geom hits flex | Set `condim="3"` and positive `friction` (or standard solver contacts for exact stiction / `condim="4"`/`"6"`); isolate fittings with `contype`/`conaffinity` bitmasks (`0` or `2`). |
| Heavy rigid body sinks into a fine flex or droops on `<connect>`/`<weld>` | Contact and equality stiffnesses scale with light flex vertex masses (`0.02 1` default `solref` droops mm; default `solimp` penetrates 0.5-1.3 mm) | Set `solref="0.002 1"` on `<connect>`/`<weld>`; for contacts set `solref="0.004 1"` (`~2*timestep`) and `solimp="0.9999 0.9999 0.001"`, or use coarser DOFs. |
| IPC flex adhesion does not stick or peel | Failing to stick: missing `<contact ipc="true"/>`, wrong `adhesionside` (`pos`/`neg` opposite face normal), target is a moving rigid body instead of a static geom or flex, higher-priority `adhesion="0"` partner, or surfaces never physically touched to latch; failing to peel: overly high `adhesion`/`gap` (fracture energy `G_c = 0.5 * sigma * d_a`) | Enable `<contact ipc="true"/>` with `integrator="discrete"` on a `dim >= 2` IPC flex; verify `adhesionside` (`+n`/`-n`) or use `"both"`; target static geoms (`body_weldid == 0`) or flexes; establish initial contact first; to ease peeling, lower `adhesion`/`gap` or add a higher-priority `adhesion="0"` starter edge. |
| `mjWARN_CNSTRFULL`, or `MJWarp` `d.overflow` / `NaN`s | Heavy contact fill-in exceeded `mjData.arena` (or small `<size memory="4M"/>`); on `MJWarp`, default `make_data` capacities (`nefc`, narrowphase, CCD, `njmax_nnz`) overflowed | Remove small `<size memory>` or raise `<size memory="100M"/>` (`spec.memory` bytes); on `MJWarp`, pass `nconmax >= 16384`, `njmax >= 16384`, `njmax_nnz >= 1048576`. |

## 9. Reference Models ([`model/flex/`](../../../model/flex/))

-   **0D particles:** `pour.xml`, `sand_castle.xml`.
-   **1D rods & mechanisms:** `cable.xml`, `coil.xml`, `curved_rods.xml`,
    `knot.xml` (`ipc`), `belt.xml`, `pulley.xml`, `mechanisms/cantilever.xml`,
    `mechanisms/slidercrank.xml`, `mechanisms/dipper.xml`.
-   **2D cloth, shells & adhesion:** `drape.xml`, `pinch.xml`, `poncho.xml`,
    `poncho_edgeequality.xml`, `cloth_sdf.xml`, `flag.xml`, `floppy.xml`,
    `pancake.xml`, `plate.xml`, `trampoline.xml`, `basket.xml` (`type="box"
    dim="2"`), `bag.xml`, `bag_hoop.xml` (`ipc`), `tape_peel.xml`,
    `tape_lift.xml` (`ipc` adhesion), `bunny_shell.xml`, `gripper_2d.xml`
    (`2d`).
-   **Concave IPC connectors:** `osfp.xml`, `usbc.xml`, `rj45.xml`
    (`rigid="true"` 1:1 housings/plugs on static or slide-only bodies +
    `4 x 1 x 1` `dof="trilinear"` cantilevered spring latches under `ipc`).
-   **3D solids:** `trilinear.xml`, `quadratic.xml`, `bunny.xml`,
    `bunny_with_uv.xml`, `bunny_multicell.xml`, `bunny_quadratic.xml`,
    `strain.xml`, `hollow_vs_solid.xml`, `press.xml`, `sphere_full.xml`,
    `sphere_radial.xml`, `sphere_trilinear.xml`, `gripper.xml`,
    `gripper_trilinear.xml`, `jelly.xml`, `softbox.xml` (`radial`).
-   **Elasto-plasticity ([`model/plastic/`](../../../model/plastic/)):**
    `../plastic/clay.xml` (3D `full` `yield`, `CG` at `nv = 6349`),
    `../plastic/roller.xml`, `../plastic/torsion.xml` (3D `trilinear` `yield`),
    `../plastic/paper.xml`, `../plastic/foil.xml` (2D shell `yield`),
    `../plastic/paperclip.xml`, `../plastic/cable_knot.xml` (1D rod `yield` +
    `ipc`), `../plastic/wire.xml` (hinge/tendon `springyield`, non-flex).
