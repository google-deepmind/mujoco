# MJWarp Flex Benchmarks: CPU vs. H100 GPU (54 Models)

Measured over 1000 steps from `qpos0` (`t = 0 .. 1000 * timestep`, default XML
`<option>` settings) at MuJoCo `4.1.1` with this skill's
`scripts/benchmark_mjwarp.py`. Compares single-core C MuJoCo (`float64`,
`-c opt`, AMD EPYC 7B13, pinned with `taskset -c 0`) against `mujoco_warp`
(`float32`) on one NVIDIA H100 (80 GB HBM3, 132 SMs) at `nworld=1` and
`nworld=64` with `nconmax=max(default, 16384)`, `njmax=max(default, 16384)`,
`njmax_nnz=1048576` across all 47 flex scenes under `model/flex/` and all 7 flex
scenes under `model/plastic/` (`mannequin.xml`, `scene.xml`,
`mechanisms/scene.xml`, and `model/plastic/wire.xml` have `nflex = 0` and are
skipped).

**When to rerun:** Rerun 1000-step timings across `model/flex/` and
`model/plastic/` via `scripts/benchmark_mjwarp.py` (and update the summary in
`SKILL.md`) whenever `mujoco_warp` or C MuJoCo changes 1D-rod or general `M+K`
metric preconditioning, sparse `Newton` Cholesky factoring or `qacc_smooth`
skips, default `make_data` flex buffer heuristics, or supported flex features
(`dof="quadratic"`, `ipc`, or flex-`SDF`).

## 1. Decision Rules & Operational Guardrails

-   **Use `MJWarp` for batched rollouts (`nworld >= 64`):** All 44 unmodified
    runnable scenes finish 1000 steps with `0` NaNs and beat 1 CPU core at
    `nworld=64` (`1.8x`-`68.1x` higher throughput per world-step). At
    `nworld=1`, kernel launch and single-CTA solver latency make GPU slower than
    a fast CPU core on most models (e.g. `gripper_2d.xml` is `4.9x` slower at
    `nworld=1`, `9.5x` faster at `nworld=64`; GPU beats 1 CPU core at `nworld=1`
    on `model/plastic/clay.xml`, `drape.xml`, `model/plastic/paper.xml`,
    `model/plastic/foil.xml`, `bag.xml`, and `bag_hoop.xml`); prefer
    `mujoco.batch.Batch` or `mujoco.rollout` on CPU for single-world or
    small-batch runs.
-   **Size buffers explicitly (`make_data` / `put_data`):** Default `make_data`
    capacities overflow on 20 of 44 unmodified runnable scenes (15 `nefc`, 7
    narrowphase, 3 `njmax_nnz`, 3 broadphase; 0 CCD). Starting with
    `nconmax=max(default, 16384)`, `njmax=max(default, 16384)`,
    `njmax_nnz=1048576` (preserving larger IPC defaults like `bag.xml`'s `45120`
    and `bag_hoop.xml`'s `28992`) clears all buffer capacity overflows across
    all 44 scenes (`model/plastic/paper.xml` still sets the `epa_horizon` flag
    at `nworld=64` with `0` NaNs); tighten per scene via
    `mjwarp-testspeed --measure_alloc` and `d.overflow`.
-   **Integrator & solver regimes:**
    -   **`Newton` + `Euler` (Track B, 12 runnable scenes):** All 12 runnable
        scenes finish at `<= 1.60` ms/step at `nworld=1` (`0.37`-`1.60` ms) even
        in sustained contact, and run `2.6x`-`24.2x` faster than 1 CPU core at
        `nworld=64`.
    -   **`CG` + `Euler` (Track B, 3 scenes: `basket.xml`, `plate.xml`,
        `sphere_full.xml`):** On higher-DOF `Euler` edge-equality meshes (`nv =
        768`-`1050`), `CG` avoids factoring a dense Hessian, running in
        `1.09`-`1.28` ms/step at `nworld=1` and `18.1x`-`21.1x` faster than 1
        CPU core at `nworld=64`.
    -   **`CG` + `implicitfast` (0D particle flex, 1 scene: `pour.xml`):** Runs
        in `2.63` ms/step at `nworld=1` (`1.7x` slower than CPU) and `0.071`
        ms/world-step (`22.5x`) at `nworld=64` with `0` NaNs.
    -   **`Newton` + `discrete` (Track A, 16 runnable scenes):** `mujoco_warp`
        defaults `opt.run_qacc_smooth = False` under `discrete` (matching C
        MuJoCo's constrained-step `qacc_smooth` skip), keeping 1D rods at
        `1.02`-`1.33` ms/step (`6.3x`-`12.8x` at `nworld=64` with exact sparse
        3x3-blocked Cholesky `effChol`), `model/plastic/foil.xml` at `1.24` ms
        (`1.04x` at `nworld=1`, `41.1x` at `nworld=64`), `pinch.xml` (dual
        `efc` + trilinear IPC, `nv = 515`) at `3.99` ms (`1.4x` slower at
        `nworld=1`, `29.0x` at `nworld=64`), `osfp.xml`/`rj45.xml`/`usbc.xml`
        connectors at `1.34`-`1.50` ms (`1.8x`-`1.9x`), `strain.xml` at `1.11`
        ms (`13.0x`),
        `gripper.xml` at `2.23` ms (`18.2x`), `hollow_vs_solid.xml` at `2.37` ms
        (`17.7x`), `gripper_trilinear.xml` at `0.79` ms (`2.1x`), and
        `model/plastic/paper.xml` at `5.56` ms (`1.43x` at `nworld=1`, `37.2x`
        at `nworld=64`). Other CSR-assembled `discrete` flexes keep parallel
        Jacobi PCG in `eff_solve` when `run_qacc_smooth` runs, unlike CPU
        `mj_effSolve` (direct Cholesky under `Newton`, Eisenstat SGS under
        `CG`): serial per-world factorizations or sweeps over large `nv` lose
        badly to `(nworld, nv)`-parallel GPU matvecs.
    -   **`CG` + `discrete` (Track A, 12 unmodified runnable scenes: `bag.xml`,
        `bag_hoop.xml`, `bunny_multicell.xml`, `bunny_shell.xml`, `drape.xml`,
        `floppy.xml`, `poncho.xml`, `poncho_edgeequality.xml`, `press.xml`,
        `model/plastic/clay.xml`, `model/plastic/roller.xml`,
        `model/plastic/torsion.xml`):** Although both solvers check
        `improvement < opt.tolerance || gradient < opt.tolerance` in
        `mj_solPrimal`, `Newton`'s exact Hessian step is force-accurate
        (`~1e-15`), whereas `CG` is energy-accurate and stops once
        `improvement < opt.tolerance` (`gradient ~ O(sqrt(tolerance))`). Where
        `CG` avoids `Newton`'s dense Cholesky fill-in, GPU speedups are strong:
        `drape.xml` runs in `4.28` ms at `nworld=1` (`1.66x` faster than C,
        `34.8x` at `nworld=64`), `poncho.xml` in `5.17` ms (`30.7x`),
        `poncho_edgeequality.xml` in `4.66` ms (`33.6x`), `floppy.xml` in
        `1.42` ms (`28.2x`), `model/plastic/roller.xml` in `1.21` ms (`23.5x`),
        `model/plastic/torsion.xml` in `0.96` ms (`10.8x`), `press.xml` in
        `0.80` ms (`13.7x`), and `model/plastic/clay.xml` (`nv = 6349`) in
        `1.27` ms (`5.9x` faster than C, `68.1x` at `nworld=64`).
    -   **2D and 3D trilinear `IPC` (`<contact ipc="true"/>` and
        `mjENBL_IPC`):** Both per-flex `flex_ipc` (`<contact ipc="true"/>`) and
        deprecated `<flag ipc="enable"/>` (`EnableBit.IPC`) run natively on
        non-interpolated and volumetric trilinear `dim="2"` flexes and
        volumetric trilinear `dim="3"` flexes (including mixed IPC and
        native-EFC scenes, and pinned trilinear pads on slide joints), with
        `opt.run_qacc_smooth = False` still computing pre-friction `qacc_smooth`
        for step-start broadphase and deferring only the post-friction smooth
        solve inside `ipc` (excluding `CG` with 1D bending rods). Unmodified
        `bag.xml` and `bag_hoop.xml` pass the `nworld=1` default `make_data`
        capacity check with `0` overflows and `0` NaNs, beating 1 CPU core at
        `nworld=1` (`1.48x` and `1.22x`) and reaching `30.5x` and `27.6x` at
        `nworld=64`.
-   **Unsupported on `MJWarp` (`MJX-JAX` supports no flex at all):**
    `dof="quadratic"` (`mechanisms/cantilever.xml`, `quadratic.xml`,
    `bunny_quadratic.xml`), IPC on 1D flexes, shell cages (`elastic2d !=
    "none"` + `dof="trilinear"`), or quadratic flexes (`knot.xml`,
    `model/plastic/cable_knot.xml`, `model/plastic/paperclip.xml`), IPC flex
    adhesion (`tape_lift.xml`, `tape_peel.xml`; `flex_adhesion` is supported
    only for `dim="0"` contact cohesion; `flex_adhesionside` and `dim >= 2` IPC
    adhesion remain unsupported), IPC with capstan friction (1D-only scenes
    under legacy `mjENBL_IPC` skip IPC when `has_ipc_eligible_flex` is false),
    flex vs. `SDF` (`cloth_sdf.xml`, `bowl_sdf.xml`) or `HField` geoms,
    `rigid="true"` flexes (except `dim="2"` under `integrator="discrete"`),
    non-IPC volumetric interpolated self-collision (shell cages and IPC
    trilinear self-collision are supported), `sleep` with `discrete` flexes or
    `<edge equality="true"/>`, and flex contact sensors reading
    `linvel`/`angvel`.

## 2. Per-Scene 1000-Step Timings (`model/flex/` & `model/plastic/`)

Columns report: active-contact step share (`Con%`), 1000-step single-core C
`ms/step`, H100 `nworld=1` overall and sustained (`steps 500..999`) `ms/step`,
overall `nworld=1` ratio vs. C, H100 `nworld=64` `ms / world-step` and
throughput speedup vs. 1 C core (`> 1x` = faster than C), and which default
`make_data(model)` buffers overflowed without explicit sizing.

### 2.1 `Newton` + `discrete` (23 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `belt.xml` | 76 | 0% | 0.05 | 0.75 (0.74) | 16.3x slower | 0.015 (3.0x) | ok |
| `bowl_sdf.xml` | 894 | 0% | 12.71 | -- | Unsupported (flex-`SDF`) | -- | -- |
| `cable.xml` | 157 | 100% | 0.15 | 1.02 (1.01) | 6.8x slower | 0.024 (6.3x) | ok |
| `coil.xml` | 280 | 100% | 0.30 | 1.33 (1.30) | 4.4x slower | 0.032 (9.6x) | ok |
| `curved_rods.xml` | 283 | 89% | 0.32 | 1.08 (1.08) | 3.4x slower | 0.025 (12.8x) | ok |
| `gripper.xml` | 1047 | 100% | 0.97 | 2.23 (2.23) | 2.3x slower | 0.053 (18.2x) | `nefc` |
| `gripper_trilinear.xml` | 33 | 100% | 0.04 | 0.79 (0.79) | 19.8x slower | 0.020 (2.1x) | ok |
| `hollow_vs_solid.xml` | 594 | 95% | 1.11 | 2.37 (2.29) | 2.1x slower | 0.063 (17.7x) | `nefc` |
| `knot.xml` | 697 | 0% | 1.11 | -- | Unsupported (`ipc`) | -- | -- |
| `mechanisms/cantilever.xml` | 436 | 0% | 0.55 | -- | Unsupported (`quadratic`) | -- | -- |
| `mechanisms/dipper.xml` | 106 | 0% | 0.09 | 0.76 (0.76) | 8.2x slower | 0.016 (6.0x) | ok |
| `mechanisms/slidercrank.xml` | 87 | 0% | 0.07 | 0.69 (0.69) | 9.5x slower | 0.014 (5.2x) | ok |
| `model/plastic/cable_knot.xml` | 774 | 98% | 1.26 | -- | Unsupported (`ipc`) | -- | -- |
| `model/plastic/foil.xml` | 792 | 94% | 1.29 | 1.24 (1.18) | 1.04x faster | 0.031 (41.1x) | ok |
| `model/plastic/paper.xml` | 1736 | 99% | 7.93 | 5.56 (6.37) | 1.43x faster | 0.213 (37.2x)\* | `nefc` |
| `model/plastic/paperclip.xml` | 490 | 0% | 2.04 | -- | Unsupported (`ipc`) | -- | -- |
| `osfp.xml` | 100 | 0% | 0.10 | 1.42 (1.42) | 14.5x slower | 0.054 (1.8x) | ok |
| `pinch.xml` | 515 | 99% | 2.82 | 3.99 (3.55) | 1.4x slower | 0.097 (29.0x) | ok |
| `rj45.xml` | 52 | 0% | 0.08 | 1.50 (1.50) | 18.0x slower | 0.044 (1.9x) | ok |
| `strain.xml` | 54 | 84% | 0.48 | 1.11 (0.99) | 2.3x slower | 0.037 (13.0x) | `nefc`, narrowphase |
| `tape_lift.xml` | 367 | 0% | 9.47 | -- | Unsupported (`ipc`) | -- | -- |
| `tape_peel.xml` | 332 | 0% | 4.66 | -- | Unsupported (`ipc`) | -- | -- |
| `usbc.xml` | 99 | 0% | 0.09 | 1.34 (1.34) | 15.6x slower | 0.045 (1.9x) | ok |

*\*`model/plastic/paper.xml` set `OverflowType.EPA_HORIZON` at `nworld=64` with `0` NaNs and `0` buffer-capacity overflows.*

### 2.2 `CG` + `discrete` (13 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bag.xml` | 2049 | 100% | 13.96 | 9.44 (6.72) | 1.48x faster | 0.458 (30.5x) | ok |
| `bag_hoop.xml` | 2049 | 100% | 12.38 | 10.17 (7.58) | 1.22x faster | 0.448 (27.6x) | ok |
| `bunny_multicell.xml` | 178 | 96% | 0.30 | 1.28 (1.26) | 4.3x slower | 0.040 (7.6x) | narrowphase |
| `bunny_quadratic.xml` | 82 | 87% | 0.27 | -- | Unsupported (`quadratic`) | -- | -- |
| `bunny_shell.xml` | 169 | 96% | 0.29 | 1.38 (1.12) | 4.8x slower | 0.038 (7.5x) | narrowphase |
| `drape.xml` | 1521 | 94% | 7.08 | 4.28 (4.05) | 1.66x faster | 0.203 (34.8x) | `nefc`, `njmax_nnz`, narrowphase, broadphase |
| `floppy.xml` | 1153 | 70% | 1.17 | 1.42 (1.76) | 1.2x slower | 0.042 (28.2x) | ok |
| `model/plastic/clay.xml` | 6349 | 4% | 7.45 | 1.27 (1.11) | 5.9x faster | 0.109 (68.1x) | narrowphase |
| `model/plastic/roller.xml` | 794 | 97% | 0.91 | 1.21 (1.02) | 1.3x slower | 0.039 (23.5x) | ok |
| `model/plastic/torsion.xml` | 438 | 6% | 0.33 | 0.96 (0.81) | 2.9x slower | 0.031 (10.8x) | ok |
| `poncho.xml` | 1458 | 100% | 4.76 | 5.17 (5.50) | 1.1x slower | 0.155 (30.7x) | `nefc`, `njmax_nnz`, broadphase |
| `poncho_edgeequality.xml` | 1458 | 100% | 4.55 | 4.66 (4.93) | 1.0x slower | 0.135 (33.6x) | `nefc` |
| `press.xml` | 386 | 78% | 0.24 | 0.80 (0.68) | 3.3x slower | 0.018 (13.7x) | ok |

### 2.3 `Newton` + `Euler` (14 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bunny.xml` | 25 | 74% | 0.09 | 0.65 (0.67) | 7.1x slower | 0.021 (4.3x) | narrowphase |
| `bunny_with_uv.xml` | 25 | 74% | 0.09 | 0.65 (0.66) | 6.8x slower | 0.020 (4.7x) | narrowphase |
| `cloth_sdf.xml` | 198 | 91% | 0.19 | -- | Unsupported (flex-`SDF`) | -- | -- |
| `flag.xml` | 513 | 25% | 0.57 | 0.99 (1.26) | 1.7x slower | 0.025 (22.5x) | `nefc` |
| `gripper_2d.xml` | 201 | 92% | 0.16 | 0.78 (0.78) | 4.9x slower | 0.017 (9.5x) | ok |
| `jelly.xml` | 1536 | 66% | 0.51 | 0.79 (0.93) | 1.5x slower | 0.025 (20.7x) | ok |
| `pancake.xml` | 243 | 68% | 0.17 | 0.61 (0.65) | 3.7x slower | 0.015 (11.3x) | `nefc` |
| `pulley.xml` | 121 | 0% | 0.03 | 0.43 (0.43) | 16.8x slower | 0.010 (2.7x) | ok |
| `quadratic.xml` | 81 | 13% | 0.04 | -- | Unsupported (`quadratic`) | -- | -- |
| `softbox.xml` | 224 | 77% | 0.42 | 0.91 (0.92) | 2.2x slower | 0.020 (20.8x) | `nefc` |
| `sphere_radial.xml` | 302 | 75% | 0.83 | 1.60 (1.71) | 1.9x slower | 0.034 (24.2x) | `nefc` |
| `sphere_trilinear.xml` | 48 | 75% | 0.08 | 0.57 (0.63) | 6.8x slower | 0.017 (4.9x) | ok |
| `trampoline.xml` | 762 | 55% | 0.29 | 0.61 (0.76) | 2.1x slower | 0.017 (17.4x) | ok |
| `trilinear.xml` | 24 | 38% | 0.03 | 0.37 (0.39) | 14.2x slower | 0.010 (2.6x) | ok |

### 2.4 `CG` + `Euler` (3 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `basket.xml` | 1050 | 100% | 0.63 | 1.11 (1.42) | 1.8x slower | 0.030 (21.1x) | `nefc` |
| `plate.xml` | 768 | 80% | 0.66 | 1.28 (1.28) | 1.9x slower | 0.033 (19.6x) | `nefc` |
| `sphere_full.xml` | 891 | 75% | 0.57 | 1.09 (1.30) | 1.9x slower | 0.032 (18.1x) | `nefc` |

### 2.5 `CG` + `implicitfast` (1 Scene, 0D Particle Flex)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `pour.xml` | 958 | 100% | 1.59 | 2.63 (2.63) | 1.7x slower | 0.071 (22.5x) | `nefc`, `njmax_nnz`, broadphase |

### 2.6 `IPC` Notes

*`bag.xml`, `bag_hoop.xml`, `pinch.xml`, `osfp.xml`, `rj45.xml`, and `usbc.xml` run natively with per-flex `<contact ipc="true"/>` (`flex_ipc`) in Sections 2.1–2.2 above (`0` overflows and `0` NaNs in the `nworld=1` default `make_data` check: `bag.xml` `nconmax=45120`, `njmax=15040`; `bag_hoop.xml` `nconmax=28992`, `njmax=9664`; `pinch.xml` `nconmax=6144`, `njmax=2048`). Note that `benchmark_mjwarp.py` runs unactuated from `qpos0` (`ctrl = 0`), so the zero-gravity connectors (`osfp.xml`, `rj45.xml`, `usbc.xml`) do not exercise mating contact in the table above. The other 6 IPC scenes remain unsupported on MJWarp (`tape_lift.xml`, `tape_peel.xml`: IPC adhesion; `bowl_sdf.xml`: flex-`SDF`; `model/plastic/paperclip.xml`: 1D with rigid flex; `knot.xml`, `model/plastic/cable_knot.xml`: 1D flexes).*
