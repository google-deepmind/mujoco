# Cube

3×3×3 Rubik's cube model, originally contributed by Kevin Zakka (see the
[original repository](https://github.com/kevinzakka/mujoco_cube)) and updated
with calibrated mass, inertia, flush outer collision hulls, and internal drive
and 90-degree detent mechanics.

## Physical & Simulation Parameters

* **Dimensions, mass & structure:** 57 mm edge length and 97.1 g total mass
  (15.8 g core, 1.95 g centers, 3.05 g edges, 4.12 g corners) with isotropic
  whole-cube inertia (`4.9947e-5 kg·m²`, full cubic symmetry, zero
  center-of-mass offset) derived directly from the collision geom masses.
  Preserves 27 non-world bodies (`nbody=28`), 26 joints (`nq=86`, `nv=66`),
  6 face motors, 184 geoms, and 4 convex meshes; each cubelet's geoms sit in a
  local `<frame>` at its ±19.12 mm piece center using proper cubic rotations
  and `<default>` local offsets while keeping `<joint>` directly under
  `<body>`.
* **Outer visuals & collision hulls:** Group 2 holds the 26 non-colliding
  chamfered cubelet meshes and cubemap sticker textures. Group 3 holds 26 flush
  outer collision hulls (±28.50 mm faces with a rim-anchored micro-crown giving
  a 22.45 mm flat resting support half-span, `condim="4"` torsional pinch
  friction on the 6 center caps, and `priority="0"` so downstream hands and
  floors retain their own contact settings).
* **Internal drive, detents & seam stops:** Group 4 holds the core hub plus 131
  internal contact primitives (`contype="0"`, `conaffinity="0"`, and
  `priority="0"` on all 184 geoms so every cubelet body has a single colliding
  geom for fast broadphase), wired through 1,054 explicit `<pair>` entries: 360
  frictionless core-to-corner 90-degree detent pairs (`detent_cam_pair` and
  `detent_vseat`), 384 frictionless sibling internal drive pairs
  (`internal_drive_pin_pair`, `internal_drive_wing_pair`, and
  `center_skirt_pair`), and 310 frictional outer seam pairs (`seam_glide` with
  `mu = 0.1525` across 190 edge–edge, edge–corner, and corner–corner pairs;
  `seam_glide_ce` with `mu = 0.0885` across 120 center–edge and center–corner
  pairs), plus 12 non-opposite center `<exclude>` entries.
* **Turning feel & solver defaults:** Produces ~0.17 N·m breakaway torque,
  ~0.10 N·m kinetic turning torque, passive 90-degree detent capture across a
  ±10° fixed-core basin (±8° free-core in zero gravity), clean corner cutting up
  to ~11°–12° forward and ~7°–8° reverse, and hard-locking at 35°–45°
  misalignment. Standalone defaults use `timestep="0.002"`,
  `integrator="discrete"`, `cone="elliptic"`, and `ctrlrange="-0.45 0.45"` N·m
  on the 6 face motors (`red`, `orange`, `blue`, `green`, `white`, `yellow`;
  motor commands must exceed the ~0.17 N·m breakaway torque). Layer rotational
  inertia (`~1.29e-3 kg·m²`, dominated by joint `armature`) and viscous damping
  are tuned slightly above an un-damped speedcube for passivity on coarse
  timesteps.

## Compatibility Notes

* **`<include>` and MuJoCo version:** Place any `<option>` override after
  `<include file="cube_3x3x3.xml"/>`. Requires MuJoCo 3.17+ (for `<texture>`
  default classes; `integrator="discrete"` was added in 3.13).
* **10 ms planning & `mujoco_warp`:** For 10 ms `implicitfast` planning and
  control, see the accompanying patches in
  [`mujoco_mpc/mjpc/tasks/rubik`](https://github.com/google-deepmind/mujoco_mpc/tree/main/mjpc/tasks/rubik).
  On `mujoco_warp`, budget `nconmax >= 160`.

Click the video below to see a user interacting with the cube:

[![3x3x3 cube example model](https://img.youtube.com/vi/ZppeDArq6AU/0.jpg)](https://www.youtube.com/watch?v=ZppeDArq6AU)

## Changelog

* 28-11-2026: Upgraded with calibrated mass and inertia, flush outer collision
  hulls, and internal drive and 90-degree detent mechanics.
