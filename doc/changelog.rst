=========
Changelog
=========

Upcoming Version (not yet released)
-----------------------------------

Actuation
^^^^^^^^^
- Added load-dependent transmission friction to MuJoCo, MJX and MuJoCo Warp. Set
  :ref:`efficiency<actuator-general-efficiency>` on an actuator driving a hinge, slide or tendon. A single value sets
  the efficiency in both directions; two values specify forward and backdrive efficiency separately.
  Thanks to :github:user:`andyabateagility` and :github:user:`qiayuanl` for helping design this model
  (:issue:`3528`).
- Added :ref:`ironsat<actuator-dcmotor-ironsat>` to :ref:`dcmotor<actuator-dcmotor>` in MuJoCo and MuJoCo Warp.
  Magnetic saturation reduces torque per ampere at high current without reducing the current used to compute
  winding heat. See the `DC motor technical note <_static/dcmotor.pdf>`__ for both models and how to set their
  parameters from a datasheet.
- Added :ref:`actuator/gravcomp<actuator-general-gravcomp>` for active :ref:`gravity compensation<CGravcomp>` on
  hinge and slide joints in MuJoCo, MJX and MuJoCo Warp. Unlike passive buoyancy, the holding force counts toward
  actuator :ref:`force limits<actuator-general-forcerange>`, appears in :ref:`actuatorfrc<sensor-actuatorfrc>` and
  contributes to :ref:`dcmotor<actuator-dcmotor>` voltage, current and winding heat.

  - For direct joint drives, prefer the new attribute over :ref:`joint/actuatorgravcomp<body-joint-actuatorgravcomp>`.
    The latter remains supported for cross-joint transmissions, but the compiler now warns if the joint has an
    eligible direct actuator.

.. admonition:: Breaking API changes
   :class: attention

   - Added a final ``double ironsat`` argument to :ref:`mjs_setToDCMotor`.

     **Migration:** In C and C++, pass the saturation torque or ``0`` to disable magnetic saturation. In Python,
     ``MjsActuator.set_to_dcmotor`` defaults to ``ironsat=0.0``, so existing calls need no change.

Engine
^^^^^^
- Added support for 0D particle flexes (``dim="0"`` on :ref:`flexcomp<body-flexcomp>` and :ref:`flex<deformable-flex>`),
  providing sphere-cloud collision with primitives, meshes, SDFs, and other flexes, :math:`O(N)` spatial-hash self- and
  cross-flex collision (honoring :ref:`margin<flex-contact-margin>` and :ref:`gap<flex-contact-gap>` in 0D
  self-collision), Mohr--Coulomb contact adhesion via :ref:`adhesion<flex-contact-adhesion>` (in :math:`\text{N/m}^2`,
  scaled by :math:`\pi r^2` per particle), sphere rendering in classic OpenGL and Filament, MJWarp parity, and the
  `pour.xml <https://github.com/google-deepmind/mujoco/blob/main/model/flex/pour.xml>`__ and
  `sand_castle.xml <https://github.com/google-deepmind/mujoco/blob/main/model/flex/sand_castle.xml>`__ example models.
- Added :ref:`mj_wake` to wake sleeping trees associated with an object (or ``mjOBJ_MODEL``) on the next timestep, or
  reset their sleep countdown if already awake.
- Updated the :ref:`PGS solver<soPGS>` to take one plain sweep (:math:`\beta = 0`) after an adaptive Nesterov restart
  instead of two (previously, resetting the counter to 0 skipped extrapolation for two sweeps), speeding up benchmarked
  PGS scenes by ~1.8-2.5% in double precision; existing PGS trajectories can change slightly. Also documented PGS
  Nesterov acceleration and cited `Mazhar et al. (2015) <https://doi.org/10.1145/2735627>`__ (APGD) as related work.
- Sped up the ``implicit`` :ref:`integrator<option-integrator>` (:ref:`mj_implicit`):

  - Replaced the RNE velocity derivative (``mjd_rne_vel``) with the :math:`O(N)`-scratch IDSVA algorithm
    (`Singh, Russell, and Wensing, 2022 <https://arxiv.org/abs/2105.05102>`__), reusing ``mjData.crb`` and
    ``mjData.cdof_dot`` (with MuJoCo Warp parity, removing float atomics so the Warp path is deterministic).
    ``mjd_rne_vel`` is ~3.7--20x faster on x86-64 (~2.9--14x on ARM64), speeding up full ``implicit`` steps by
    ~1.8--2.9x on tested CPU scenes (~1.3--1.7x on humanoid GPU scenes at large batch size); changed floating-point
    summation order shifts ``implicit`` outputs slightly (~1e-11 on the ``Implicit`` golden).
  - Optimized tree-sparse LU factorization (``mju_factorLUSparse``) with direct symmetric-ancestor walks, a 2-pivot
    SIMD dense-chain update, and DFS-contiguous upper-slice updates (bit-exact; ~2.4--11x faster on x86-64,
    ~2.2--8.9x on ARM64, speeding up standalone :ref:`mj_implicit` by ~1.1--1.5x on x86-64).

.. admonition:: Breaking API changes
   :class: attention

   - Fixed :ref:`mjd_quatIntegrate` to return :math:`\partial q / \partial v` in ``Dvel`` as documented (and ``0``
     when ``scale`` is ``0``). Previously, ``Dvel`` returned the derivative with respect to the scaled velocity
     :math:`s = h v` (omitting the ``scale`` factor), inconsistent with the API reference and ``Dscale``.

     **Migration:** Remove any manual multiplication of ``Dvel`` by ``scale``. To recover the derivative with respect
     to :math:`s`, pass ``scale * vel`` with ``scale = 1`` (note that this also scales ``Dscale`` by ``scale``, so pass
     ``NULL`` for ``Dscale`` and compute it separately if needed).

Compiler
^^^^^^^^
- Added twelve procedural :ref:`texture builtins<asset-texture-builtin>` (``perlin``, ``waves``, ``pyramid``, ``ramp``,
  ``dome``, ``voronoi``, ``voronoiedge``, ``voronoicell``, ``dunes``, ``brick``, ``craters``, ``uniform``) and shared
  pattern controls (:ref:`frequency<asset-texture-frequency>`, :ref:`seed<asset-texture-seed>`,
  :ref:`warp<asset-texture-warp>`, :ref:`clip<asset-texture-clip>`, :ref:`power<asset-texture-power>`,
  :ref:`levels<asset-texture-levels>`, :ref:`softness<asset-texture-softness>`, :ref:`invert<asset-texture-invert>`,
  :ref:`params<asset-texture-params>`) on ``mjsTexture``; ``warp``, ``clip``, ``power``, ``levels``, ``softness``, and
  ``invert`` also apply to existing ``gradient``, ``checker``, and ``flat`` builtins. See
  `model/texture/ <https://github.com/google-deepmind/mujoco/tree/main/model/texture/>`__ for example models
  (:commit:`c2adf116c`).

  .. image:: https://www.gstatic.com/mujoco/model/texture/procedural_builtins_light.png
     :width: 98%
     :align: center
     :class: only-light
     :target: https://github.com/google-deepmind/mujoco/blob/main/model/texture/procedural_builtins.xml

  .. image:: https://www.gstatic.com/mujoco/model/texture/procedural_builtins_dark.png
     :width: 98%
     :align: center
     :class: only-dark
     :target: https://github.com/google-deepmind/mujoco/blob/main/model/texture/procedural_builtins.xml
- Added :ref:`colors<asset-texture-colors>` and :ref:`stops<asset-texture-stops>` (interpolated in Oklab) plus
  ``mark="contour"`` (:ref:`mjMARK_CONTOUR<mjtMark>`) to procedural :ref:`textures<asset-texture>`
  (``mjsTexture.colors``, ``mjsTexture.stops``), supporting multi-stop color ramps and iso-value contour lines across
  2D, cube, and skybox builtins. See
  `model/texture/ <https://github.com/google-deepmind/mujoco/tree/main/model/texture/>`__ for example models.

  .. image:: https://www.gstatic.com/mujoco/model/texture/cube_ramps.png
     :align: left
     :width: 45%
     :target: https://github.com/google-deepmind/mujoco/blob/main/model/texture/cube_ramps.xml

  .. image:: https://www.gstatic.com/mujoco/model/texture/skybox_sunset.png
     :align: right
     :width: 45%
     :target: https://github.com/google-deepmind/mujoco/blob/main/model/texture/skybox_sunset.xml

  .. container:: custom-clear

     .. raw:: html

        <div style="clear: both;"></div>
- Added :ref:`texture<asset-hfield-texture>` to :ref:`hfield<asset-hfield>` (``mjsHField.texture``), allowing height
  fields to source float32 elevation data directly from 2D :ref:`builtin textures<asset-texture>` before RGB
  colorization and marks, with optional :ref:`nrow<asset-hfield-nrow>` and :ref:`ncol<asset-hfield-ncol>` overrides
  (both at least 2) to evaluate the scalar field directly at a different resolution from the visual texture.

Plugins
^^^^^^^
- Added the ``mujoco.string`` first-party plugin, a vibrating string for musical instruments: a stiff, lossy string with
  two transverse polarizations and tension modulation, solved as a finite-difference PDE inside the plugin. Each
  instance is one string between two sites; it is fretted at runtime by an actuator or by finger geoms that press it
  onto a fret, plucked by a sphere or capsule geom, applies its tension to its anchor bodies and to the fingers, and
  reports speaking length, tension, pitch, deflection and bridge force as sensor values. Tuner joints stretch the string
  to tune it, and bridge joints model a resonating body. Open and fretted pitch are within 0.04 cents of the analytic
  string. See the
  `documentation <https://github.com/google-deepmind/mujoco/blob/main/plugin/string/README.md>`__ and the
  `string.xml <https://github.com/google-deepmind/mujoco/blob/main/model/plugin/string/string.xml>`__,
  `guitar.xml <https://github.com/google-deepmind/mujoco/blob/main/model/plugin/string/guitar.xml>`__ and
  `acoustic.xml <https://github.com/google-deepmind/mujoco/blob/main/model/plugin/string/acoustic.xml>`__ example models.

Rendering
^^^^^^^^^

.. image:: https://www.gstatic.com/mujoco/doc/images/changelog/wireframe_overlay.webp
   :align: right
   :width: 40%
   :alt: Translucent wireframe overlay rendered over shaded geometry in Filament

- Added :ref:`mjRND_WIREFRAME_OVERLAY<mjtRndFlag>` (``Wire Overlay``) to draw translucent wireframe edges over
  shaded geometry in classic OpenGL and Filament (skipped on infinite planes, reflections, and wireframe, depth, or
  segmentation passes), exposed via ``mjrfRenderOpts.wireframe.mode`` (:ref:`mjrWireframeMode`).
- Added :ref:`mjEMBED_RAW<mjtEmbed>` (``embed="raw"``) and ``mjModel.tex_datanum`` to embed verbatim file bytes in
  ``mjModel.tex_data`` with ``tex_width == tex_height == 0``. Classic OpenGL :ref:`mjr_uploadTexture`, Filament,
  MuJoCo Warp, and :ref:`mj_loadTexture` decode supported raw embedded textures on demand (and return raw KTX bytes
  directly).
- Added ``pbr_cube``, ``pbr_cube_transparent``, and ``pbr_cube_reflect`` Filament materials so scalar PBR
  (:ref:`metallic<asset-material-metallic>`, :ref:`roughness<asset-material-roughness>`) works with ``type="cube"``
  base-color textures instead of silently dropping the cubemap texture.

.. container:: custom-clear

   .. raw:: html

      <div style="clear: both;"></div>

.. admonition:: Breaking API changes
   :class: attention

   - :ref:`mj_loadTexture` now takes a nullable ``mjtSize* nbytes`` out-parameter and returns embedded/by-reference
     KTX textures with ``width = height = 0`` (a 1D ``(nbytes,)`` NumPy array in Python) rather than packing bytes into
     ``width = size, height = 1, nchannel = 1``. Embedded KTX textures in :ref:`mjModel` now use the same raw
     representation, and ``embed="true"`` on KTX textures is now deprecated (it embeds raw bytes with a compile warning
     and will become an error in a future release; :commit:`9e54ffc9a`, :commit:`4aec0ba4d`).

     **Migration:** Pass a ``mjtSize*`` (or ``NULL``) argument to :ref:`mj_loadTexture` after ``data``. For raw
     embedded or KTX textures (``tex_width == tex_height == 0``), read byte counts from ``mjModel.tex_datanum`` (or
     ``nbytes``) instead of ``tex_width * tex_height * tex_nchannel``. Replace ``embed="true"`` on KTX textures with
     ``embed="raw"`` or ``embed="auto"``.

   - Replaced the individual rendering options on :ref:`mjrfRenderRequest` (``post_processing``, ``reflections``,
     ``shadows``, ``skybox``, ``haze``, ``headlight``, ``headlight_color``, and ``headlight_intensity``) with an
     embedded :ref:`mjrfRenderOpts` struct (``mjrf.RenderRequest.render_opts`` / ``mjrf.RenderOpts`` in Python). This
     also removes ``mjrf_configureSceneFromModel`` (``Scene.configure_from_model``) and ``mjrf_setSceneMsaa``
     (``Scene.set_msaa``), as all rendering options are now configured per-request rather than per-scene.

     **Migration:** Replace ``mjrf_configureSceneFromModel`` with :ref:`mjrf_modelRenderOpts`
     (``mjrf.model_render_opts`` in Python) to initialize ``request.render_opts`` on each :ref:`mjrfRenderRequest`
     (``mjrf.RenderRequest``). Move per-request option overrides and MSAA settings previously passed to
     ``mjrf_setSceneMsaa`` onto the corresponding fields of :ref:`mjrfRenderOpts` (for example
     ``render_opts.antialiasing.msaa_samples``, ``render_opts.shadow.type``, ``render_opts.headlight.enable``, and
     ``render_opts.headlight.intensity``).

   - Renamed the unused ``mjVIS_SDFITER`` flag to :ref:`mjVIS_SDF<mjtVisFlag>` (hidden in Simulate) and its
     :ref:`mjVISSTRING` label from ``"SDF iters"`` to ``"SDF"`` (:commit:`e4bc3329e`).

Studio
^^^^^^
- Replaced the top toolbar and Simulation panel transport controls with a bottom playbar (``View > Playbar``).
- Added a top-left viewport overlay with camera selection, align, and visualization toggles.
- Added textured SDF cross-section visualization to Studio (toggled via ``SDF`` in Visualization Flags, with axis,
  plane position, and opacity controls in the Visualization panel), supporting both ``mjGEOM_SDF`` geoms and
  octree-compiled meshes, and added ``sdf_axis``, ``sdf_position``, and ``sdf_opacity`` to :ref:`mjvOption`.
- Added :ref:`viewer screenshot capture <StudioScreenshots>` (``Viewer.request_screenshot``, ``plugin.Screenshot``,
  ``plugin.ScreenshotEvent``, and ``plugin.ScreenshotErrorCode``) in both ``NativeViewer`` and ``WebViewer``
  (:commit:`c147d6606`, :commit:`3a05dd6f3`).
- Added the opt-in :ref:`PromptComposerPlugin <StudioPromptComposer>` for capturing, cropping, and annotating
  screenshot sequences (``F8`` / ``Shift+F8``) with persistent sequence-wide note numbering and PNG/prompt export,
  backed by the UI-free ``mujoco.studio.prompt_composer`` module.
- Unified INI settings persistence across C++ Studio and Python ``studio_app``, adding ``--ini_path`` and
  ``--default_ini_path`` CLI flags (and matching ``App::Config``, ``LauncherConfig``, and ``studio_app.Config`` fields)
  and renaming the default user config file from ``~/.mujoco.ini`` to ``~/.mujoco_studio.ini`` (:commit:`c59c020a2`).

  **Migration:** Move ``~/.mujoco.ini`` to ``~/.mujoco_studio.ini`` to carry over an existing saved Studio layout and
  theme.

Python bindings
^^^^^^^^^^^^^^^
- **Performance, buffer protocol, and free-threaded scaling:** Reduced call overhead, binary size, copies, and lock
  contention across the Python bindings:

  - **Faster calls and smaller imports:** Removed temporary array conversion overhead for fixed (:commit:`f91a5fb6c`)
    and dynamic or optional (:commit:`b7bb806a4`) NumPy inputs, and skipped GIL release and error checks on 43
    infallible math helpers (:commit:`155326ef5`). ``mju_*`` calls are ~3--8x faster (with the fast path) and
    array-taking ``mj_*`` calls (such as :ref:`mj_getState`, :ref:`mj_setState`, :ref:`mj_jacBody`, and :ref:`mj_mulM`)
    are ~2--3.5x faster. Shared enum bindings (:commit:`205a1f09b`) shrink the stripped ``_enums`` module by ~90%,
    speeding up cold ``import mujoco._enums`` by ~4x and ``import mujoco`` by ~15%.
  - **Buffer protocol and zero-copy inputs:** ``MjVfs``, ``MjModel`` and ``MjSpec`` asset/include dicts
    (:commit:`45f1a9f93`), ``mjsTexture.data`` (:commit:`831d9be34`), and Filament ``TextureData`` / ``MeshData``
    setters (:commit:`22e364d8b`) now accept any C-contiguous buffer (such as NumPy arrays or ``memoryview``) without
    ``.tobytes()``, raising ``ValueError`` for non-contiguous buffers. ``MjVfs`` keeps ``bytes`` by reference (copying
    mutable buffers to preserve snapshots), scoped asset mounts borrow buffers, and VFS unmount callbacks now wait until
    open resources close (:commit:`4b83cc496`). Setting ``mjsTexture.data`` is ~50--60x faster, and Filament uploads are
    ~2x faster.
  - **Faster pickling** (:commit:`d7d409e6c`): ``MjModel`` and ``MjData`` pickling now writes directly into ``bytes``
    and reads via :ref:`mj_loadModelBuffer` with the GIL released, avoiding intermediate stream and VFS copies (~2--55x
    faster depending on model and direction, including ~20x faster ``aloha`` ``MjModel`` dumps). Pickling now also
    preserves freshly initialized plugin entries on unpickle.
  - **Free-threaded scaling and lifetime:** Added lazy struct lists and in-place ``MjData`` creation
    (:commit:`320b53450`), lock-free cached indexed views (:commit:`d63613ccc`), lower-contention Python callback
    dispatch (:commit:`0c87e385e`), and an atomic exception-type cache (:commit:`a4d418645`). Under ``PYTHON_GIL=0``,
    single-threaded ``MjData`` creation is ~8x faster, ``d.contact`` ~2--4x, and grouped views ~1.5--3.5x, with
    substantially better multi-threaded scaling across those paths and Python callbacks. Cached ``d.contact``,
    struct-list items, and grouped views now keep the underlying C struct alive directly rather than its Python wrapper
    (matching ``d.qpos``), so ``weakref.ref`` on ``MjModel`` or ``MjData`` returns ``None`` once the wrapper is deleted
    while the backing memory stays alive.

System Identification
^^^^^^^^^^^^^^^^^^^^^

.. admonition:: Breaking API changes
   :class: attention

   - ``mujoco.sysid`` body-inertia helpers now raise ``ValueError`` when
     :ref:`inertiafromgeom<compiler-inertiafromgeom>` is ``"true"`` instead of silently switching the caller's spec
     to ``"auto"``, and ``body_inertia_param`` raises ``ValueError`` when applying its nominal parameter does not match
     the compiled model (for example, scaled frames or posed ``<inertial>`` frames with ``InertiaType.Pseudo``).

     **Migration:** Set ``inertiafromgeom="auto"`` (or ``"false"`` with an explicit ``<inertial>``) when identifying
     body inertia.

   - Changed the default ``target`` in ``mujoco.sysid.SignalTransform.gain`` and ``mujoco.sysid.SignalTransform.bias``
     from ``"both"`` to ``"predicted"``.

     **Migration:** Pass ``target="both"`` explicitly to preserve the previous behavior.

- Added ``mujoco.sysid.paired_error_test`` and ``mujoco.sysid.PairedErrorTest`` for paired model comparison on
  held-out tracking errors, using whole-sequence paired Student-t clustering for at least ``min_clusters``
  trajectories and fixed-b Bartlett Diebold-Mariano fallback (Kiefer and Vogelsang, 2005) with correlation
  diagnostics for fewer trajectories.
- Added ``mujoco.sysid.calculate_robust_intervals`` and ``mujoco.sysid.RobustIntervals`` for correlation-aware
  cluster-jackknife (CR3) confidence intervals on autocorrelated tracking residuals, with proportional sub-window
  fallback for fewer than ``min_clusters`` sequences and reliability diagnostics (``warnings`` and ``is_reliable``).
- Fixed a one-timestep lag in ``mujoco.sysid`` simulated sensor timestamps: ``arrays2traj`` now stamps ``sensordata``
  with exact pre-step simulation times (matching when :ref:`mj_step` evaluates sensors), ``timeseries2array`` rolls out
  all control steps instead of dropping the last control, and ``model_residual`` aligns pre-step states and
  ``resample_true=False`` measured slices accordingly. Existing saved trajectories built with ``times = state[:, 0]`` or
  previously fitted delay parameters that absorbed this one-step shift will shift by one timestep.
- Fixed several bugs in ``mujoco.sysid``:

  - ``apply_param_modifiers_spec`` no longer mutates the caller's ``MjSpec`` in place, and ``save_results`` now writes
    the identified parameters instead of the initial spec (:commit:`750d68e80`).
  - ``SignalTransform`` now aligns signals and ``sensor_weights`` by sensor name instead of index
    (:commit:`7ee58d96a`, :commit:`ebce2c735`).
  - ``calculate_intervals`` now handles ill-conditioned, rank-deficient, zero-residual, and low-DOF problems without
    returning negative covariance or ``NaN`` intervals (:commit:`28185875f`).
  - ``optimize`` now honors ``verbose``, stops falsely warning on infinite bounds, raises ``ValueError`` on non-finite
    initial residuals, and returns ``fun`` plus a 1-D ``grad`` for ``optimizer="mujoco"`` (:commit:`501197cf2`).

General
^^^^^^^
- Enabled Clang IR profile-guided optimization (PGO) for pre-built Windows releases (~6% faster simulation, ~8%
  smaller ``mujoco.dll``).
- ``cmake --install`` now installs bundled shared plugins (``actuator``, ``package_uri``, ``sdf_plugin``, ``sensor``,
  and ``usd_decoder_plugin`` when ``MUJOCO_WITH_USD`` is enabled) to ``MUJOCO_INSTALL_PLUGIN_DIR`` (defaulting to
  ``bin/mujoco_plugin``) with relative ``INSTALL_RPATH`` entries, and ``package_uri`` is now included in pre-built
  release archives, Python wheels, and Bazel builds.
- Removed ``sample/`` and ``simulate/`` source directories from pre-built binary release archives (standalone
  ``sample/`` and ``simulate/`` now build out-of-tree from the repository against an extracted archive via
  ``find_package(mujoco)``), exposed precompiled macOS sample binaries via top-level ``bin/`` symlinks in
  ``MuJoCo.dmg``, and documented archive layouts and CMake usage (:issue:`1902`).

Models
^^^^^^

.. youtube:: b0QiW1EuLsI
   :align: right
   :width: 40%

- Added six closed-loop mechanism examples in
  `model/mechanisms <https://github.com/google-deepmind/mujoco/tree/main/model/mechanisms>`__ (``stewart.xml``,
  ``delta.xml``, ``scissor_lift.xml``, ``hoberman_sphere.xml``, ``strandbeest.xml``, and ``buggy.xml``) built from
  primitive geoms and site-based ``<connect>`` equalities. Inspired by Skild AI's
  `Loops of Steel <https://skild.ai/blogs/loops-of-steel>`__ blog post.

.. container:: custom-clear

   .. raw:: html

      <div style="clear: both;"></div>

Bug fixes
^^^^^^^^^
- Fixed :math:`\dot{J}v` scaling for :ref:`connect<equality-connect>` and :ref:`weld<equality-weld>` constraints under
  the ``discrete`` :ref:`integrator<option-integrator>` in :ref:`mj_referenceConstraint` and MuJoCo Warp. Previously,
  both backends divided :math:`\dot{J}v` by the full implicit row factor :math:`f = 1 + hB + h^2 KI`, which suppressed
  it on stiff rows and increased loop-closure drift; they now apply the chord-consistent midpoint factor
  :math:`(1 + 1/f)/2`. Existing ``discrete`` models with these constraints can change trajectories.
- Fixed solver :ref:`warmstart<option-flag-warmstart>` selection in C (primal and PGS) to compare costs independently
  per constraint :ref:`island<option-flag-island>` and exclude unconstrained and sleeping DOFs from the Gauss term.
  Previously, one global cost picked a single starting point for the whole model, so a settled or sleeping island could
  flip an independent awake island's initialization; existing multi-island trajectories can change slightly.
- Fixed :ref:`dcmotor<actuator-dcmotor>` :ref:`thermal<actuator-dcmotor-thermal>` dissipation using unclamped current
  when the actuator is force-limited in MuJoCo and MuJoCo Warp. Previously, :math:`i^2 R(T)` ignored ``forcerange``; it
  now clamps the current used for Joule heating to the range implied by ``forcerange`` (via
  :math:`\operatorname{atanh}` when :ref:`ironsat<actuator-dcmotor-ironsat>` is active), so existing force-limited
  thermal models can heat more slowly.
- Fixed :ref:`dcmotor<actuator-dcmotor>` current and thermal dynamics in MuJoCo and MuJoCo Warp to floor winding
  resistance at ``mjMINVAL`` after any temperature adjustment. Previously, only the force computation applied this floor.
- Fixed disabled :ref:`dcmotor<actuator-dcmotor>` actuators advancing their :ref:`LuGre<actuator-dcmotor-lugre>` bristle
  state in MuJoCo and MuJoCo Warp. Previously, the bristle update read ``mjData.actuator_velocity`` directly and ignored
  that the actuator was disabled.
- Fixed precision loss in capsule--capsule and sphere--capsule collisions under large common translations in MuJoCo
  (especially ``mjUSESINGLE``) and MuJoCo Warp. Previously, closest points and segment endpoints were constructed in
  world coordinates, which could round away small gaps or overlaps and flip contact detection; closest points are now
  solved in centered local coordinates (`mujoco_warp#2169 <https://github.com/google-deepmind/mujoco_warp/pull/2169>`__,
  thanks to :github:user:`M-Colley`).
- Fixed an ``ImportError`` when importing ``mujoco.rendering.filament.renderer`` on Python 3.11. Previously, the module
  imported ``collections.abc.Buffer``, which only exists in Python 3.12 and later (:issue:`3726`, reported by
  :github:user:`wpumacay`). Based on a fix by :github:user:`guptaishaan`.
- Fixed constraint row counts for flex equalities. With dense Jacobians, dropping zero rows from edge or strain
  constraints could give subsequent rows the wrong ``mjData.efc_diagA``. Dropped edge rows could also give bodies in
  later :ref:`connect<equality-connect>` and :ref:`weld<equality-weld>` constraints the wrong ``mjData.cfrc_ext``.
  With sparse Jacobians, a flex with both a moving edge and an edge between a static and a mocap body could fail to
  load with a ``ne mis-allocation`` error. MuJoCo Warp now also skips edges with no DOFs.
- When converting MJCF to USD, ``UsdGeomCamera`` ``clippingRange`` now correctly exports in stage units (previously
  exported 100x too large; :issue:`3990`, reported by :github:user:`code3hr`). Contribution by
  :github:user:`sylvesterkaczmarek` (:pr:`4000`).
- Stopped mapping ``newton:contactAdhesion`` (a distance) to and from :ref:`geom/adhesion<body-geom-adhesion>` (a
  force) in the OpenUSD decoder and exporter; previously, authored values were copied directly despite incompatible
  units (:issue:`3472`, reported by :github:user:`andrewkaufman`).
- Fixed :ref:`mj_camlight` freezing ``trackcom`` and ``targetbodycom`` cameras and lights on or targeting static bodies
  when sleep is enabled (and updated their sleep state tracking, also in MuJoCo Warp).
- Fixed CCD collision for 1D flex rods with ``section="box"`` in MuJoCo and MuJoCo Warp to use the oriented box from
  :ref:`sectionsize<flexcomp-elasticity-sectionsize>` instead of a capsule of the minor half-size. Previously,
  cylinders, ellipsoids, meshes, and (in C) height fields could pass through the wide face of a flat rod; existing
  trajectories with box-section rods can change.
- Fixed contact subsampling for heightfield and flex pairs exceeding 50 contacts (``mjMAXCONPAIR``). Previously,
  floating-point rounding noise on flat contact patches could flip selected contacts under sub-nanometer perturbations.
- Fixed ellipsoid fluid velocity derivatives to scale by ``mjModel.geom_fluid[12*i]`` (also in MuJoCo Warp).
  Previously, non-unit interaction coefficients set programmatically (MJCF writes only ``0`` or ``1``) scaled
  ellipsoid fluid forces without scaling their derivatives.

.. mujoco-recent-releases::

Older Releases
--------------

.. mujoco-archived-releases::
