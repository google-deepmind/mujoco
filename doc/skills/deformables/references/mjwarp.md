# MJWarp Flex Benchmarks: CPU vs. H100 GPU (44 Models)

Measured over 1000 steps from `qpos0` (`t = 0 .. 1000 * timestep`, default XML
`<option>` settings) at MuJoCo `4.1.1` with this skill's
`scripts/benchmark_mjwarp.py`. Compares single-core C MuJoCo (`float64`)
against `mujoco_warp` (`float32`) on one NVIDIA H100 (80 GB HBM3, 132 SMs) at
`nworld=1` and `nworld=64` with `nconmax=16384`, `njmax=16384`,
`njmax_nnz=1048576`.

**When to rerun:** Rerun 1000-step timings across `model/flex/` and
`model/plastic/clay.xml` via `scripts/benchmark_mjwarp.py` (and update the
summary in `SKILL.md`) whenever `mujoco_warp` or C MuJoCo changes 1D-rod or
general `M+K` metric preconditioning, sparse `Newton` Cholesky factoring or
`qacc_smooth` skips, default `make_data` flex buffer heuristics, or supported
flex features (`dof="quadratic"`, `ipc`, or flex-`SDF`).

## 1. Decision Rules & Operational Guardrails

-   **Use `MJWarp` for batched rollouts (`nworld >= 64`):** All 34 runnable
    scenes finish 1000 steps with `0` NaNs and beat 1 CPU core at `nworld=64`
    (`1.6x`-`177.2x` higher throughput per world-step). At `nworld=1`, kernel
    launch and single-CTA solver latency often make GPU slower than CPU (e.g.
    `gripper_2d.xml` is `3.7x` slower at `nworld=1`, `10.7x` faster at
    `nworld=64`); prefer `mujoco.batch.Batch` or `mujoco.rollout` on CPU for
    single-world or small-batch runs.
-   **Size buffers explicitly (`make_data` / `put_data`):** Default `make_data`
    capacities overflow on 19 of 34 runnable scenes (15 `nefc`, 5 narrowphase,
    3 CCD, 2 broadphase, 1 `njmax_nnz`), dropping constraints or producing
    `NaN`s. Start with `nconmax=16384`, `njmax=16384`, `njmax_nnz=1048576`
    (clears capacity overflows on all 34 scenes) and tighten per scene via
    `mjwarp-testspeed --measure_alloc` and `d.overflow`.
-   **Integrator & solver regimes:**
    -   **`Newton` + `Euler` (Track B, 12 runnable scenes):** All 12 runnable
        scenes finish under `2.4` ms/step at `nworld=1` (`0.43`-`2.39` ms) even
        in sustained contact, and run `3.1x`-`49.9x` faster than 1 CPU core at
        `nworld=64` (`jelly.xml` and `trampoline.xml` also beat 1 CPU core at
        `nworld=1`).
    -   **`CG` + `Euler` (Track B, 3 scenes: `basket.xml`, `plate.xml`,
        `sphere_full.xml`):** On higher-DOF `Euler` edge-equality meshes (`nv =
        768`-`1050`, softer default `solref="0.02 1"` plus `<edge damping>` on
        `basket`/`plate` and sustained contact support, so `CG` settles to the
        same velocities as `Newton` without visible flutter), `CG` exits on
        `improvement < opt.tolerance` well below `opt.iterations` (`0%` cap
        hits) without factoring a dense Hessian, running in `1.24`-`1.80`
        ms/step at `nworld=1` and `22.1x`-`28.4x` faster than 1 CPU core at
        `nworld=64`.
    -   **`Newton` + `discrete` (Track A, 12 runnable scenes):** `mujoco_warp`
        defaults `opt.run_qacc_smooth = False` under `discrete` (matching C
        MuJoCo's constrained-step `qacc_smooth` skip), cutting `nworld=1`
        latency across 1D rods (`0.88`-`1.62` ms/step with exact sparse
        3x3-blocked Cholesky `effChol`, `4.5x`-`21.3x` faster than 1 CPU core at
        `nworld=64`), `pinch.xml` (`2.59` ms/step, `1.3x` faster than C at
        `nworld=1` and `47.3x` at `nworld=64`), `strain.xml` (`1.35` ms,
        `27.1x` at `nworld=64`), `hollow_vs_solid.xml` (`2.98` ms, `20.2x` at
        `nworld=64`), and articulated `gripper_trilinear.xml` (`1.58` ms, `1.6x`
        at `nworld=64`). Other CSR-assembled `discrete` flexes (3D `full`,
        `trilinear`, 2D stretch cloth) keep parallel Jacobi PCG in `eff_solve`
        when `run_qacc_smooth` runs, unlike CPU `mj_effSolve` (direct Cholesky
        under `Newton`, Eisenstat SGS under `CG`): serial per-world
        factorizations or sweeps over large `nv` lose badly to
        `(nworld, nv)`-parallel GPU matvecs. The remaining two high-latency
        `nworld=1` scenes are `gripper.xml` (`25.40` ms/step, `3.0x` at
        `nworld=64` due to dense 3D contact Cholesky fill-in) and `drape.xml`
        (`43.83` ms/step at `nworld=1`, `17.9x` faster than C at `nworld=64`
        because `Newton` routes `nefc == 0` passive-contact cloth through
        per-world sparse-tile Cholesky under both `run_qacc_smooth=False`
        (`solve`) and `run_qacc_smooth=True` (`eff_solve_newton`); switch to
        `solver="CG"` if single-world latency matters more than force-accurate
        `Newton`).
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
        `poncho.xml` drops from `~100` ms to `7.71` ms at `nworld=1` (`1.4x`
        faster than C, `55.1x` at `nworld=64`), `poncho_edgeequality.xml` drops
        from `~123` ms to `3.16` ms at `nworld=1` (`3.0x` faster than C, `73.6x`
        at `nworld=64`), `floppy.xml` beats C at both `nworld=1` (`1.6x`) and
        `nworld=64` (`56.2x`), and `model/plastic/clay.xml` (`nv = 6349`) runs
        in `1.46` ms at `nworld=1` (`15.2x` faster than C, `177.2x` at
        `nworld=64`). On stiff coupled contacts where `CG` stalls at
        `opt.iterations` (`strain`, `gripper`), keep `Newton`.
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

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bag.xml` | 2049 | 100% | 67.33 | -- | Unsupported (`ipc`) | -- | -- |
| `bag_hoop.xml` | 2049 | 100% | 60.36 | -- | Unsupported (`ipc`) | -- | -- |
| `belt.xml` | 76 | 0% | 0.14 | 0.98 (0.98) | 7.0x slower | 0.024 (5.7x) | ok |
| `cable.xml` | 157 | 100% | 0.26 | 1.18 (1.18) | 4.6x slower | 0.030 (8.7x) | ok |
| `coil.xml` | 280 | 100% | 0.66 | 1.62 (1.58) | 2.4x slower | 0.040 (16.5x) | ok |
| `curved_rods.xml` | 283 | 89% | 0.69 | 1.37 (1.36) | 2.0x slower | 0.033 (21.3x) | ok |
| `drape.xml` | 1521 | 94% | 20.52 | 43.83 (51.83) | 2.1x slower | 1.146 (17.9x) | narrowphase, broadphase |
| `gripper.xml` | 1047 | 100% | 1.51 | 25.40 (25.40) | 16.8x slower | 0.498 (3.0x) | `nefc` |
| `gripper_trilinear.xml` | 33 | 100% | 0.06 | 1.58 (1.58) | 27.8x slower | 0.036 (1.6x) | ok |
| `hollow_vs_solid.xml` | 594 | 95% | 1.48 | 2.98 (2.96) | 2.0x slower | 0.073 (20.2x) | `nefc` |
| `knot.xml` | 697 | 0% | 1.65 | -- | Unsupported (`ipc`) | -- | -- |
| `mechanisms/cantilever.xml` | 436 | 0% | 0.68 | -- | Unsupported (`quadratic`) | -- | -- |
| `mechanisms/dipper.xml` | 106 | 0% | 0.21 | 0.94 (0.94) | 4.5x slower | 0.022 (9.6x) | ok |
| `mechanisms/slidercrank.xml` | 87 | 0% | 0.09 | 0.88 (0.88) | 9.7x slower | 0.020 (4.5x) | ok |
| `osfp.xml` | 100 | 0% | 0.15 | -- | Unsupported (`ipc`) | -- | -- |
| `pinch.xml` | 491 | 99% | 3.28 | 2.59 (2.38) | 1.3x faster | 0.069 (47.3x) | ok |
| `rj45.xml` | 52 | 0% | 0.08 | -- | Unsupported (`ipc`) | -- | -- |
| `strain.xml` | 54 | 84% | 1.27 | 1.35 (1.22) | 1.06x slower | 0.047 (27.1x) | `nefc`, CCD |
| `usbc.xml` | 99 | 0% | 0.16 | -- | Unsupported (`ipc`) | -- | -- |

### 2.2 `CG` + `discrete` (8 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, Forge H100).*

| Scene | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bunny_multicell.xml` | 178 | 96% | 0.46 | 1.97 (1.91) | 4.3x slower | 0.051 (9.0x) | `nefc`, `njmax_nnz`, narrowphase |
| `bunny_quadratic.xml` | 82 | 87% | 0.38 | -- | Unsupported (`quadratic`) | -- | -- |
| `bunny_shell.xml` | 169 | 96% | 0.67 | 2.21 (1.96) | 3.3x slower | 0.063 (10.6x) | `nefc`, narrowphase |
| `floppy.xml` | 1153 | 69% | 3.10 | 1.95 (2.39) | 1.6x faster | 0.055 (56.2x) | ok |
| `model/plastic/clay.xml` | 6349 | 4% | 22.27 | 1.46 (1.24) | 15.2x faster | 0.126 (177.2x) | CCD |
| `poncho.xml` | 1458 | 100% | 11.12 | 7.71 (8.21) | 1.4x faster | 0.202 (55.1x) | broadphase |
| `poncho_edgeequality.xml` | 1458 | 100% | 9.52 | 3.16 (2.06) | 3.0x faster | 0.129 (73.6x) | `nefc` |
| `press.xml` | 386 | 78% | 0.67 | 1.43 (1.35) | 2.1x slower | 0.033 (20.2x) | ok |

### 2.3 `Newton` + `Euler` (14 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `bunny.xml` | 25 | 74% | 0.15 | 1.32 (0.90) | 8.9x slower | 0.032 (4.6x) | `nefc`, narrowphase |
| `bunny_with_uv.xml` | 25 | 74% | 0.19 | 1.31 (0.90) | 7.0x slower | 0.031 (6.2x) | `nefc`, narrowphase |
| `cloth_sdf.xml` | 198 | 91% | 2.74 | -- | Unsupported (flex-`SDF`) | -- | -- |
| `flag.xml` | 513 | 25% | 2.00 | 2.39 (3.62) | 1.2x slower | 0.063 (31.6x) | `nefc` |
| `gripper_2d.xml` | 201 | 92% | 0.28 | 1.02 (1.02) | 3.7x slower | 0.026 (10.7x) | ok |
| `jelly.xml` | 1536 | 65% | 1.25 | 0.68 (0.71) | 1.8x faster | 0.025 (49.9x) | ok |
| `pancake.xml` | 243 | 68% | 0.43 | 0.75 (0.76) | 1.7x slower | 0.021 (20.3x) | `nefc` |
| `pulley.xml` | 121 | 0% | 0.05 | 0.61 (0.61) | 11.2x slower | 0.017 (3.1x) | ok |
| `quadratic.xml` | 81 | 15% | 0.14 | -- | Unsupported (`quadratic`) | -- | -- |
| `softbox.xml` | 224 | 77% | 0.71 | 1.05 (1.04) | 1.5x slower | 0.025 (28.9x) | `nefc` |
| `sphere_radial.xml` | 302 | 75% | 1.73 | 1.94 (2.03) | 1.12x slower | 0.050 (34.7x) | `nefc` |
| `sphere_trilinear.xml` | 48 | 75% | 0.15 | 0.70 (0.75) | 4.5x slower | 0.020 (7.6x) | CCD |
| `trampoline.xml` | 762 | 55% | 0.73 | 0.63 (0.71) | 1.2x faster | 0.020 (36.3x) | ok |
| `trilinear.xml` | 24 | 38% | 0.08 | 0.43 (0.44) | 5.0x slower | 0.012 (6.9x) | ok |

### 2.4 `CG` + `Euler` (3 Scenes)

*Measured at MuJoCo `4.1.1` with `benchmark_mjwarp.py` (1000 steps, Forge H100).*

| Scene (`model/flex/...`) | nv | Con% | C ms | MJW nw=1 (500+) ms | nw=1 vs. C | MJW nw=64 ms/w (xC) | Default `make_data` |
| :--- | ---: | ---: | ---: | ---: | :--- | :--- | :--- |
| `basket.xml` | 1050 | 100% | 1.31 | 1.80 (1.93) | 1.4x slower | 0.046 (28.4x) | `nefc` |
| `plate.xml` | 768 | 80% | 1.19 | 1.53 (1.54) | 1.3x slower | 0.043 (27.8x) | `nefc` |
| `sphere_full.xml` | 891 | 75% | 0.80 | 1.24 (1.46) | 1.6x slower | 0.036 (22.1x) | `nefc` |
