# MJWarp Flex Benchmarks: CPU vs. H100 GPU (52 Models)

Measured over 1000 steps from `qpos0` (`t = 0 .. 1000 * timestep`, default XML
`<option>` settings) at MuJoCo `4.1.1` with this skill's
`scripts/benchmark_mjwarp.py`. Compares single-core C MuJoCo (`float64`,
`-c opt`, AMD EPYC 7B13) against `mujoco_warp` (`float32`) on one NVIDIA H100
(80 GB HBM3, 132 SMs) at `nworld=1` and `nworld=64` with `nconmax=16384`,
`njmax=16384`, `njmax_nnz=1048576` across all 45 flex scenes under `model/flex/`
and all 7 flex scenes under `model/plastic/` (`model/plastic/wire.xml` uses
joint/tendon `springyield` with `nflex = 0` and is skipped).

**When to rerun:** Rerun 1000-step timings across `model/flex/` and
`model/plastic/` via `scripts/benchmark_mjwarp.py` (and update the summary in
`SKILL.md`) whenever `mujoco_warp` or C MuJoCo changes 1D-rod or general `M+K`
metric preconditioning, sparse `Newton` Cholesky factoring or `qacc_smooth`
skips, default `make_data` flex buffer heuristics, or supported flex features
(`dof="quadratic"`, `ipc`, or flex-`SDF`).

## 1. Decision Rules & Operational Guardrails

-   **Use `MJWarp` for batched rollouts (`nworld >= 64`):** All 38 runnable
    scenes finish 1000 steps with `0` NaNs and beat 1 CPU core at `nworld=64`
    (`1.4x`-`197.7x` higher throughput per world-step). At `nworld=1`, kernel
    launch and single-CTA solver latency make GPU slower than a fast CPU core on
    most models (e.g. `gripper_2d.xml` is `6.6x` slower at `nworld=1`, `5.9x`
    faster at `nworld=64`; GPU beats 1 CPU core at `nworld=1` on the largest
    `CG` + `discrete` scenes: `drape.xml`, `model/plastic/clay.xml`,
    `poncho_edgeequality.xml`, and `poncho.xml`); prefer `mujoco.batch.Batch` or
    `mujoco.rollout` on CPU for single-world or small-batch runs.
-   **Size buffers explicitly (`make_data` / `put_data`):** Default `make_data`
    capacities overflow on 19 of 38 runnable scenes (17 `nefc`, 6 narrowphase,
    2 broadphase, 1 `njmax_nnz`; 0 CCD), dropping constraints or producing
    `NaN`s. Start with `nconmax=16384`, `njmax=16384`, `njmax_nnz=1048576`
    (clears capacity overflows on all 38 scenes) and tighten per scene via
    `mjwarp-testspeed --measure_alloc` and `d.overflow`.
-   **Integrator & solver regimes:**
    -   **`Newton` + `Euler` (Track B, 12 runnable scenes):** All 12 runnable
        scenes finish under `2.4` ms/step at `nworld=1` (`0.43`-`2.38` ms) even
        in sustained contact, and run `1.5x`-`20.4x` faster than 1 CPU core at
        `nworld=64`.
    -   **`CG` + `Euler` (Track B, 3 scenes: `basket.xml`, `plate.xml`,
        `sphere_full.xml`):** On higher-DOF `Euler` edge-equality meshes (`nv =
        768`-`1050`, softer default `solref="0.02 1"` plus `<edge damping>` on
        `basket`/`plate` and sustained contact support, so `CG` settles to the
        same velocities as `Newton` without visible flutter), `CG` exits on
        `improvement < opt.tolerance` well below `opt.iterations` (`0%` cap
        hits) without factoring a dense Hessian, running in `1.21`-`1.46`
        ms/step at `nworld=1` and `18.6x`-`19.6x` faster than 1 CPU core at
        `nworld=64`.
    -   **`Newton` + `discrete` (Track A, 13 runnable scenes):** `mujoco_warp`
        defaults `opt.run_qacc_smooth = False` under `discrete` (matching C
        MuJoCo's constrained-step `qacc_smooth` skip), cutting `nworld=1`
        latency across 1D rods (`0.89`-`1.65` ms/step with exact sparse
        3x3-blocked Cholesky `effChol`, `1.9x`-`9.6x` faster than 1 CPU core at
        `nworld=64`), `model/plastic/foil.xml` (`2.31` ms/step, `20.9x` at
        `nworld=64`), `pinch.xml` (`1.64` ms/step, `14.8x` at `nworld=64`),
        `strain.xml` (`1.24` ms, `20.0x` at `nworld=64`), `hollow_vs_solid.xml`
        (`3.96` ms, `12.4x` at `nworld=64`), and articulated
        `gripper_trilinear.xml` (`1.58` ms, `1.4x` at `nworld=64`). Other
        CSR-assembled `discrete` flexes (3D `full`, `trilinear`, 2D stretch
        cloth) keep parallel Jacobi PCG in `eff_solve` when `run_qacc_smooth`
        runs, unlike CPU `mj_effSolve` (direct Cholesky under `Newton`,
        Eisenstat SGS under `CG`): serial per-world factorizations or sweeps
        over large `nv` lose badly to `(nworld, nv)`-parallel GPU matvecs. The
        remaining two high-latency `nworld=1` scenes are `gripper.xml`
        (`25.44` ms/step, `2.2x` at `nworld=64` due to dense 3D contact Cholesky
        fill-in) and `model/plastic/paper.xml` (`34.09` ms/step at `nworld=1`,
        `5.4x` at `nworld=64`, `nv = 1736` with dense edge-equality + bending
        Cholesky fill-in).
    -   **`CG` + `discrete` (Track A, 10 runnable scenes: `bunny_multicell.xml`,
        `bunny_shell.xml`, `drape.xml`, `floppy.xml`, `poncho.xml`,
        `poncho_edgeequality.xml`, `press.xml`, `model/plastic/clay.xml`,
        `model/plastic/roller.xml`, `model/plastic/torsion.xml`):** Although
        both solvers check `improvement < opt.tolerance || gradient <
        opt.tolerance` in `mj_solPrimal`, `Newton`'s exact Hessian step is
        force-accurate (`~1e-15`), whereas `CG` is energy-accurate and stops
        once `improvement < opt.tolerance` (`gradient ~ O(sqrt(tolerance))`).
        Where `CG` avoids `Newton`'s dense Cholesky fill-in (`0%` cap hits on
        `poncho.xml` and `poncho_edgeequality.xml` with `iterations="200"`,
        which also benefit from per-tree rigid-body preconditioner blocks on
        mixed rigid-flex models), GPU speedups are large: `drape.xml` drops
        from `452.08` ms (`Newton`) to `5.88` ms at `nworld=1` (`8.8x` faster
        than C, `197.7x` at `nworld=64`), `poncho.xml` drops from `~100` ms to
        `5.64` ms at `nworld=1` (`1.15x` faster than C, `39.0x` at
        `nworld=64`), `poncho_edgeequality.xml` drops from `~123` ms to `2.20`
        ms at `nworld=1` (`2.5x` faster than C, `41.7x` at `nworld=64`),
        `floppy.xml` runs in `1.62` ms (`25.5x` at `nworld=64`),
        `model/plastic/roller.xml` runs in `1.84` ms (`19.9x` at `nworld=64`),
        `model/plastic/torsion.xml` runs in `1.61` ms (`7.7x` at `nworld=64`),
        `press.xml` runs in `0.92` ms (`10.9x` at `nworld=64`), and
        `model/plastic/clay.xml` (`nv = 6349`) runs in `1.46` ms at `nworld=1`
        (`5.8x` faster than C, `67.6x` at `nworld=64`). On stiff coupled
        contacts where `CG` stalls at `opt.iterations` (`strain`, `gripper`),
        keep `Newton`.
-   **Unsupported on `MJWarp` (`MJX-JAX` supports no flex at all):**
    `dof="quadratic"` (`mechanisms/cantilever.xml`, `quadratic.xml`,
    `bunny_quadratic.xml`), per-flex `<contact ipc="true"/>` (`flex_ipc`; used
    by `bag.xml`, `bag_hoop.xml`, `knot.xml`, `model/plastic/cable_knot.xml`,
    `model/plastic/paperclip.xml`, `osfp.xml`, `rj45.xml`, `tape_lift.xml`,
    `tape_peel.xml`, `usbc.xml`), IPC on 1D/3D or interpolated 2D flexes, IPC
    flex adhesion (`flex_adhesion`, `flex_adhesionside`), and IPC with capstan
    friction (deprecated `<flag ipc="enable"/>` / `mjENBL_IPC` is supported for
    non-interpolated `dim="2"` flexes), flex vs. `SDF` (`cloth_sdf.xml`) or
    `HField` geoms, `rigid="true"` flexes (except `dim="2"` under
    `integrator="discrete"` or `mjENBL_IPC`), volumetric interpolated
    self-collision (shell cages are supported), `sleep` with `discrete` flexes
    or `<edge equality="true"/>`, and flex contact sensors reading
    `linvel`/`angvel`.

## 2. Per-Scene 1000-Step Timings (`model/flex/` & `model/plastic/`)

Columns report: active-contact step share (`Con%`), 1000-step single-core C
`ms/step`, H100 `nworld=1` overall and sustained (`steps 500..999`) `ms/step`,
overall `nworld=1` ratio vs. C, H100 `nworld=64` `ms / world-step` and
throughput speedup vs. 1 C core (`> 1x` = faster than C), and which default
`make_data(model)` buffers overflowed without explicit sizing.

### 2.1 `Newton` + `discrete` (24 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bag.xml` | 2049 | 100% | 30.37 | -- | Unsupported (`ipc`) | -- | -- |
| `bag_hoop.xml` | 2049 | 100% | 34.00 | -- | Unsupported (`ipc`) | -- | -- |
| `belt.xml` | 76 | 0% | 0.05 | 1.00 (1.00) | 21.6x slower | 0.025 (1.9x) | ok |
| `cable.xml` | 157 | 100% | 0.15 | 1.19 (1.19) | 8.1x slower | 0.030 (4.9x) | ok |
| `coil.xml` | 280 | 100% | 0.30 | 1.65 (1.61) | 5.4x slower | 0.041 (7.4x) | ok |
| `curved_rods.xml` | 283 | 89% | 0.32 | 1.39 (1.38) | 4.4x slower | 0.033 (9.6x) | ok |
| `gripper.xml` | 1047 | 100% | 1.09 | 25.44 (25.43) | 23.4x slower | 0.498 (2.2x) | `nefc` |
| `gripper_trilinear.xml` | 33 | 100% | 0.05 | 1.58 (1.58) | 30.6x slower | 0.036 (1.4x) | ok |
| `hollow_vs_solid.xml` | 594 | 95% | 1.27 | 3.96 (3.81) | 3.1x slower | 0.102 (12.4x) | `nefc` |
| `knot.xml` | 697 | 0% | 1.34 | -- | Unsupported (`ipc`) | -- | -- |
| `mechanisms/cantilever.xml` | 436 | 0% | 0.56 | -- | Unsupported (`quadratic`) | -- | -- |
| `mechanisms/dipper.xml` | 106 | 0% | 0.11 | 0.93 (0.93) | 8.6x slower | 0.022 (5.0x) | ok |
| `mechanisms/slidercrank.xml` | 87 | 0% | 0.07 | 0.89 (0.89) | 12.0x slower | 0.021 (3.6x) | ok |
| `model/plastic/cable_knot.xml` | 774 | 98% | 1.92 | -- | Unsupported (`ipc`) | -- | -- |
| `model/plastic/foil.xml` | 792 | 94% | 1.30 | 2.31 (2.10) | 1.8x slower | 0.062 (20.9x) | ok |
| `model/plastic/paper.xml` | 1736 | 99% | 7.33 | 34.09 (36.30) | 4.6x slower | 1.359 (5.4x) | `nefc` |
| `model/plastic/paperclip.xml` | 490 | 0% | 2.13 | -- | Unsupported (`ipc`) | -- | -- |
| `osfp.xml` | 100 | 0% | 0.09 | -- | Unsupported (`ipc`) | -- | -- |
| `pinch.xml` | 246 | 99% | 0.56 | 1.64 (1.53) | 3.0x slower | 0.038 (14.8x) | ok |
| `rj45.xml` | 52 | 0% | 0.08 | -- | Unsupported (`ipc`) | -- | -- |
| `strain.xml` | 54 | 83% | 0.84 | 1.24 (1.11) | 1.5x slower | 0.042 (20.0x) | `nefc`, narrowphase |
| `tape_lift.xml` | 367 | 0% | 4.36 | -- | Unsupported (`ipc`) | -- | -- |
| `tape_peel.xml` | 332 | 0% | 4.94 | -- | Unsupported (`ipc`) | -- | -- |
| `usbc.xml` | 99 | 0% | 0.08 | -- | Unsupported (`ipc`) | -- | -- |

### 2.2 `CG` + `discrete` (11 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bunny_multicell.xml` | 178 | 96% | 0.30 | 1.67 (1.60) | 5.6x slower | 0.045 (6.7x) | `nefc`, `njmax_nnz`, narrowphase |
| `bunny_quadratic.xml` | 82 | 87% | 0.28 | -- | Unsupported (`quadratic`) | -- | -- |
| `bunny_shell.xml` | 169 | 96% | 0.29 | 1.45 (1.12) | 5.0x slower | 0.040 (7.1x) | `nefc`, narrowphase |
| `drape.xml` | 1521 | 94% | 51.78 | 5.88 (6.30) | 8.8x faster | 0.262 (197.7x) | `nefc`, broadphase |
| `floppy.xml` | 1153 | 70% | 1.24 | 1.62 (2.01) | 1.3x slower | 0.049 (25.5x) | ok |
| `model/plastic/clay.xml` | 6349 | 4% | 8.48 | 1.46 (1.22) | 5.8x faster | 0.126 (67.6x) | narrowphase |
| `model/plastic/roller.xml` | 794 | 97% | 1.05 | 1.84 (1.63) | 1.8x slower | 0.053 (19.9x) | ok |
| `model/plastic/torsion.xml` | 438 | 6% | 0.33 | 1.61 (1.44) | 4.9x slower | 0.042 (7.7x) | ok |
| `poncho.xml` | 1458 | 100% | 6.49 | 5.64 (6.11) | 1.15x faster | 0.166 (39.0x) | broadphase |
| `poncho_edgeequality.xml` | 1458 | 100% | 5.56 | 2.20 (1.79) | 2.5x faster | 0.134 (41.7x) | `nefc` |
| `press.xml` | 386 | 78% | 0.27 | 0.92 (0.82) | 3.4x slower | 0.025 (10.9x) | ok |

### 2.3 `Newton` + `Euler` (14 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bunny.xml` | 25 | 74% | 0.09 | 1.34 (0.91) | 14.2x slower | 0.031 (3.0x) | `nefc`, narrowphase |
| `bunny_with_uv.xml` | 25 | 74% | 0.09 | 1.34 (0.90) | 14.3x slower | 0.030 (3.1x) | `nefc`, narrowphase |
| `cloth_sdf.xml` | 198 | 91% | 1.77 | -- | Unsupported (flex-`SDF`) | -- | -- |
| `flag.xml` | 513 | 25% | 0.68 | 2.38 (3.59) | 3.5x slower | 0.063 (10.7x) | `nefc` |
| `gripper_2d.xml` | 201 | 92% | 0.15 | 1.03 (1.03) | 6.6x slower | 0.026 (5.9x) | ok |
| `jelly.xml` | 1536 | 65% | 0.51 | 0.68 (0.71) | 1.3x slower | 0.025 (20.4x) | ok |
| `pancake.xml` | 243 | 68% | 0.21 | 0.75 (0.76) | 3.5x slower | 0.021 (9.9x) | `nefc` |
| `pulley.xml` | 121 | 0% | 0.03 | 0.60 (0.60) | 23.1x slower | 0.018 (1.5x) | ok |
| `quadratic.xml` | 81 | 15% | 0.04 | -- | Unsupported (`quadratic`) | -- | -- |
| `softbox.xml` | 224 | 77% | 0.44 | 1.04 (1.04) | 2.4x slower | 0.024 (18.1x) | `nefc` |
| `sphere_radial.xml` | 302 | 75% | 0.96 | 1.93 (2.04) | 2.0x slower | 0.050 (19.4x) | `nefc` |
| `sphere_trilinear.xml` | 48 | 75% | 0.11 | 0.67 (0.73) | 6.0x slower | 0.020 (5.6x) | ok |
| `trampoline.xml` | 762 | 55% | 0.40 | 0.63 (0.72) | 1.6x slower | 0.020 (19.5x) | ok |
| `trilinear.xml` | 24 | 38% | 0.02 | 0.43 (0.44) | 17.9x slower | 0.012 (2.0x) | ok |

### 2.4 `CG` + `Euler` (3 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `basket.xml` | 1050 | 100% | 0.62 | 1.27 (1.62) | 2.0x slower | 0.034 (18.6x) | `nefc` |
| `plate.xml` | 768 | 80% | 0.75 | 1.46 (1.44) | 1.9x slower | 0.040 (18.7x) | `nefc` |
| `sphere_full.xml` | 891 | 75% | 0.70 | 1.21 (1.42) | 1.7x slower | 0.036 (19.6x) | `nefc` |
