# MJWarp Flex Benchmarks: CPU vs. H100 GPU (44 Models)

Measured over 1000 steps from `qpos0` (`t = 0 .. 1000 * timestep`, default XML
`<option>` settings) at MuJoCo `4.1.1` with this skill's
`scripts/benchmark_mjwarp.py`. Compares single-core C MuJoCo (`float64`,
`-c opt`, AMD EPYC 7B13) against `mujoco_warp` (`float32`) on one NVIDIA H100
(80 GB HBM3, 132 SMs) at `nworld=1` and `nworld=64` with `nconmax=16384`,
`njmax=16384`, `njmax_nnz=1048576`.

**When to rerun:** Rerun 1000-step timings across `model/flex/` and
`model/plastic/clay.xml` via `scripts/benchmark_mjwarp.py` (and update the
summary in `SKILL.md`) whenever `mujoco_warp` or C MuJoCo changes 1D-rod or
general `M+K` metric preconditioning, sparse `Newton` Cholesky factoring or
`qacc_smooth` skips, default `make_data` flex buffer heuristics, or supported
flex features (`dof="quadratic"`, `ipc`, or flex-`SDF`).

## 1. Decision Rules & Operational Guardrails

-   **Use `MJWarp` for batched rollouts (`nworld >= 64`):** All 34 runnable
    scenes finish 1000 steps with `0` NaNs and beat 1 CPU core at `nworld=64`
    (`1.1x`-`59.2x` higher throughput per world-step). At `nworld=1`, kernel
    launch and single-CTA solver latency make GPU slower than a fast CPU core on
    most models (e.g. `gripper_2d.xml` is `6.6x` slower at `nworld=1`, `6.0x`
    faster at `nworld=64`; GPU beats 1 CPU core at `nworld=1` on the largest
    `CG` + `discrete` scenes: `clay.xml`, `poncho_edgeequality.xml`, and
    `poncho.xml`); prefer `mujoco.batch.Batch` or `mujoco.rollout` on CPU for
    single-world or small-batch runs.
-   **Size buffers explicitly (`make_data` / `put_data`):** Default `make_data`
    capacities overflow on 19 of 34 runnable scenes (15 `nefc`, 5 narrowphase,
    3 CCD, 2 broadphase, 1 `njmax_nnz`), dropping constraints or producing
    `NaN`s. Start with `nconmax=16384`, `njmax=16384`, `njmax_nnz=1048576`
    (clears capacity overflows on all 34 scenes) and tighten per scene via
    `mjwarp-testspeed --measure_alloc` and `d.overflow`.
-   **Integrator & solver regimes:**
    -   **`Newton` + `Euler` (Track B, 12 runnable scenes):** All 12 runnable
        scenes finish under `2.4` ms/step at `nworld=1` (`0.43`-`2.38` ms) even
        in sustained contact, and run `1.5x`-`20.6x` faster than 1 CPU core at
        `nworld=64`.
    -   **`CG` + `Euler` (Track B, 3 scenes: `basket.xml`, `plate.xml`,
        `sphere_full.xml`):** On higher-DOF `Euler` edge-equality meshes (`nv =
        768`-`1050`, softer default `solref="0.02 1"` plus `<edge damping>` on
        `basket`/`plate` and sustained contact support, so `CG` settles to the
        same velocities as `Newton` without visible flutter), `CG` exits on
        `improvement < opt.tolerance` well below `opt.iterations` (`0%` cap
        hits) without factoring a dense Hessian, running in `1.25`-`1.45`
        ms/step at `nworld=1` and `18.5x`-`19.0x` faster than 1 CPU core at
        `nworld=64`.
    -   **`Newton` + `discrete` (Track A, 12 runnable scenes):** `mujoco_warp`
        defaults `opt.run_qacc_smooth = False` under `discrete` (matching C
        MuJoCo's constrained-step `qacc_smooth` skip), cutting `nworld=1`
        latency across 1D rods (`0.89`-`1.63` ms/step with exact sparse
        3x3-blocked Cholesky `effChol`, `1.8x`-`9.8x` faster than 1 CPU core at
        `nworld=64`), `pinch.xml` (`2.71` ms/step, `18.4x` at `nworld=64`),
        `strain.xml` (`1.23` ms, `16.5x` at `nworld=64`), `hollow_vs_solid.xml`
        (`4.06` ms, `11.1x` at `nworld=64`), and articulated
        `gripper_trilinear.xml` (`1.58` ms, `1.1x` at `nworld=64`). Other
        CSR-assembled `discrete` flexes (3D `full`, `trilinear`, 2D stretch
        cloth) keep parallel Jacobi PCG in `eff_solve` when `run_qacc_smooth`
        runs, unlike CPU `mj_effSolve` (direct Cholesky under `Newton`,
        Eisenstat SGS under `CG`): serial per-world factorizations or sweeps
        over large `nv` lose badly to `(nworld, nv)`-parallel GPU matvecs. The
        remaining two high-latency `nworld=1` scenes are `gripper.xml` (`25.47`
        ms/step, `2.0x` at `nworld=64` due to dense 3D contact Cholesky fill-in)
        and `drape.xml` (`45.37` ms/step at `nworld=1`, `11.3x` faster than C at
        `nworld=64` because `Newton` routes `nefc == 0` passive-contact cloth
        through per-world sparse-tile Cholesky under both
        `run_qacc_smooth=False` (`solve`) and `run_qacc_smooth=True`
        (`eff_solve_newton`); switch to `solver="CG"` if single-world latency
        matters more than force-accurate `Newton`).
    -   **`CG` + `discrete` (Track A, 7 runnable scenes: `bunny_multicell.xml`,
        `bunny_shell.xml`, `floppy.xml`, `poncho.xml`,
        `poncho_edgeequality.xml`, `press.xml`, `model/plastic/clay.xml`):**
        Although both solvers check `improvement < opt.tolerance || gradient <
        opt.tolerance` in `mj_solPrimal`, `Newton`'s exact Hessian step is
        force-accurate (`~1e-15`), whereas `CG` is energy-accurate and stops
        once `improvement < opt.tolerance` (`gradient ~ O(sqrt(tolerance))`).
        Where `CG` finishes below `opt.iterations` (`0%` cap hits, including
        `poncho.xml` and `poncho_edgeequality.xml` with `iterations="200"`,
        which also benefit from per-tree rigid-body preconditioner blocks on
        mixed rigid-flex models), it avoids `Newton`'s Cholesky fill-in:
        `poncho.xml` drops from `~100` ms to `5.71` ms at `nworld=1` (`1.10x`
        faster than C, `37.8x` at `nworld=64`), `poncho_edgeequality.xml` drops
        from `~123` ms to `2.21` ms at `nworld=1` (`2.3x` faster than C, `38.5x`
        at `nworld=64`), `floppy.xml` runs in `1.63` ms (`24.8x` at
        `nworld=64`), `press.xml` runs in `0.93` ms (`11.6x` at `nworld=64`),
        and `model/plastic/clay.xml` (`nv = 6349`) runs in `1.46` ms at
        `nworld=1` (`5.1x` faster than C, `59.2x` at `nworld=64`). On stiff
        coupled contacts where `CG` stalls at `opt.iterations` (`strain`,
        `gripper`), keep `Newton`.
-   **Unsupported on `MJWarp` (`MJX-JAX` supports no flex at all):**
    `dof="quadratic"` (`mechanisms/cantilever.xml`, `quadratic.xml`,
    `bunny_quadratic.xml`), `<flag ipc="enable"/>` (`bag.xml`, `bag_hoop.xml`,
    `knot.xml`, `osfp.xml`, `rj45.xml`, `usbc.xml`), flex vs. `SDF`
    (`cloth_sdf.xml`) or `HField` geoms, `rigid="true"` flexes, volumetric
    interpolated self-collision (shell cages are supported), `sleep` with
    `discrete` flexes or `<edge equality="true"/>`, and flex contact sensors
    reading `linvel`/`angvel`.

## 2. Per-Scene 1000-Step Timings (`model/flex/` & `model/plastic/clay.xml`)

Columns report: active-contact step share (`Con%`), 1000-step single-core C
`ms/step`, H100 `nworld=1` overall and sustained (`steps 500..999`) `ms/step`,
overall `nworld=1` ratio vs. C, H100 `nworld=64` `ms / world-step` and
throughput speedup vs. 1 C core (`> 1x` = faster than C), and which default
`make_data(model)` buffers overflowed without explicit sizing.

### 2.1 `Newton` + `discrete` (19 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bag.xml` | 2049 | 100% | 31.32 | -- | Unsupported (`ipc`) | -- | -- |
| `bag_hoop.xml` | 2049 | 100% | 35.04 | -- | Unsupported (`ipc`) | -- | -- |
| `belt.xml` | 76 | 0% | 0.05 | 0.99 (0.99) | 21.8x slower | 0.025 (1.8x) | ok |
| `cable.xml` | 157 | 100% | 0.15 | 1.20 (1.20) | 8.2x slower | 0.030 (4.9x) | ok |
| `coil.xml` | 280 | 100% | 0.30 | 1.63 (1.59) | 5.5x slower | 0.041 (7.3x) | ok |
| `curved_rods.xml` | 283 | 89% | 0.32 | 1.38 (1.37) | 4.3x slower | 0.033 (9.8x) | ok |
| `drape.xml` | 1521 | 94% | 12.91 | 45.37 (53.28) | 3.5x slower | 1.140 (11.3x) | narrowphase, broadphase |
| `gripper.xml` | 1047 | 100% | 0.97 | 25.47 (25.47) | 26.1x slower | 0.497 (2.0x) | `nefc` |
| `gripper_trilinear.xml` | 33 | 100% | 0.04 | 1.58 (1.58) | 38.9x slower | 0.036 (1.1x) | ok |
| `hollow_vs_solid.xml` | 594 | 95% | 1.23 | 4.06 (3.98) | 3.3x slower | 0.111 (11.1x) | `nefc` |
| `knot.xml` | 697 | 0% | 1.37 | -- | Unsupported (`ipc`) | -- | -- |
| `mechanisms/cantilever.xml` | 436 | 0% | 0.54 | -- | Unsupported (`quadratic`) | -- | -- |
| `mechanisms/dipper.xml` | 106 | 0% | 0.10 | 0.95 (0.94) | 9.7x slower | 0.022 (4.5x) | ok |
| `mechanisms/slidercrank.xml` | 87 | 0% | 0.07 | 0.89 (0.89) | 12.1x slower | 0.021 (3.6x) | ok |
| `osfp.xml` | 100 | 0% | 0.09 | -- | Unsupported (`ipc`) | -- | -- |
| `pinch.xml` | 491 | 99% | 1.33 | 2.71 (2.51) | 2.0x slower | 0.072 (18.4x) | ok |
| `rj45.xml` | 52 | 0% | 0.08 | -- | Unsupported (`ipc`) | -- | -- |
| `strain.xml` | 54 | 84% | 0.73 | 1.23 (1.09) | 1.7x slower | 0.044 (16.5x) | `nefc`, CCD |
| `usbc.xml` | 99 | 0% | 0.08 | -- | Unsupported (`ipc`) | -- | -- |

### 2.2 `CG` + `discrete` (8 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bunny_multicell.xml` | 178 | 96% | 0.33 | 1.67 (1.60) | 5.1x slower | 0.046 (7.2x) | `nefc`, `njmax_nnz`, narrowphase |
| `bunny_quadratic.xml` | 82 | 87% | 0.29 | -- | Unsupported (`quadratic`) | -- | -- |
| `bunny_shell.xml` | 169 | 96% | 0.29 | 1.46 (1.13) | 5.0x slower | 0.040 (7.3x) | `nefc`, narrowphase |
| `floppy.xml` | 1153 | 70% | 1.20 | 1.63 (2.02) | 1.4x slower | 0.049 (24.8x) | ok |
| `model/plastic/clay.xml` | 6349 | 4% | 7.45 | 1.46 (1.24) | 5.1x faster | 0.126 (59.2x) | CCD |
| `poncho.xml` | 1458 | 100% | 6.30 | 5.71 (6.16) | 1.10x faster | 0.167 (37.8x) | broadphase |
| `poncho_edgeequality.xml` | 1458 | 100% | 5.12 | 2.21 (1.82) | 2.3x faster | 0.133 (38.5x) | `nefc` |
| `press.xml` | 386 | 78% | 0.29 | 0.93 (0.82) | 3.2x slower | 0.025 (11.6x) | ok |

### 2.3 `Newton` + `Euler` (14 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bunny.xml` | 25 | 74% | 0.09 | 1.37 (0.93) | 14.5x slower | 0.032 (2.9x) | `nefc`, narrowphase |
| `bunny_with_uv.xml` | 25 | 74% | 0.09 | 1.34 (0.91) | 14.5x slower | 0.030 (3.0x) | `nefc`, narrowphase |
| `cloth_sdf.xml` | 198 | 91% | 1.76 | -- | Unsupported (flex-`SDF`) | -- | -- |
| `flag.xml` | 513 | 25% | 0.71 | 2.38 (3.59) | 3.4x slower | 0.063 (11.2x) | `nefc` |
| `gripper_2d.xml` | 201 | 92% | 0.16 | 1.03 (1.03) | 6.6x slower | 0.026 (6.0x) | ok |
| `jelly.xml` | 1536 | 65% | 0.52 | 0.68 (0.72) | 1.3x slower | 0.025 (20.6x) | ok |
| `pancake.xml` | 243 | 68% | 0.21 | 0.76 (0.77) | 3.6x slower | 0.021 (10.0x) | `nefc` |
| `pulley.xml` | 121 | 0% | 0.03 | 0.61 (0.61) | 23.0x slower | 0.018 (1.5x) | ok |
| `quadratic.xml` | 81 | 15% | 0.04 | -- | Unsupported (`quadratic`) | -- | -- |
| `softbox.xml` | 224 | 77% | 0.41 | 1.05 (1.04) | 2.6x slower | 0.025 (16.7x) | `nefc` |
| `sphere_radial.xml` | 302 | 75% | 0.93 | 1.97 (2.08) | 2.1x slower | 0.051 (18.3x) | `nefc` |
| `sphere_trilinear.xml` | 48 | 75% | 0.11 | 0.69 (0.75) | 6.1x slower | 0.021 (5.5x) | CCD |
| `trampoline.xml` | 762 | 55% | 0.40 | 0.64 (0.73) | 1.6x slower | 0.020 (19.7x) | ok |
| `trilinear.xml` | 24 | 38% | 0.02 | 0.43 (0.44) | 17.3x slower | 0.012 (2.0x) | ok |

### 2.4 `CG` + `Euler` (3 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, AMD EPYC 7B13 CPU vs. Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `basket.xml` | 1050 | 100% | 0.63 | 1.25 (1.59) | 2.0x slower | 0.033 (19.0x) | `nefc` |
| `plate.xml` | 768 | 80% | 0.76 | 1.45 (1.44) | 1.9x slower | 0.040 (19.0x) | `nefc` |
| `sphere_full.xml` | 891 | 75% | 0.68 | 1.27 (1.50) | 1.9x slower | 0.037 (18.5x) | `nefc` |
