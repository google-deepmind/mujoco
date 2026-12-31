========
Modeling
========

Introduction
------------

MuJoCo's native model format is **MJCF**, an XML-based language designed to describe complex dynamical systems. This
chapter is the primary MJCF modeling guide. The complete element and attribute reference manual is available in the
:doc:`XMLreference` chapter. MuJoCo also supports loading models from other formats such as URDF (see :ref:`URDF
extensions <CURDF>`), MJZ Zip archives (see :ref:`MJZ Archives <MJZArchives>`), and OpenUSD (see :doc:`OpenUSD/index`).

MJCF models can represent complex dynamical systems with a wide range of features and model elements. Accessing all
these features requires a rich modeling format, which can become cumbersome if it is not designed with usability in
mind. Therefore we have made an effort to design MJCF as a scalable format, allowing users to start small and build
more detailed models later. Particularly helpful in this regard is the extensive :ref:`default setting <CDefault>`
mechanism inspired by the idea of Cascading Style Sheets (CSS) inlined in HTML. It enables users to rapidly create new
models and experiment with them. Experimentation is further aided by numerous :ref:`options <option>` which can be used
to reconfigure the simulation pipeline, and by quick re-loading that makes model editing an interactive process.

One can think of MJCF as a hybrid between a modeling format and a programming language. There is a built-in compiler,
which is a concept normally associated with programming languages. While MJCF does not have the power of a
general-purpose programming language, a number of sophisticated compile-time computations are invoked automatically
depending on how the model is designed.

.. _ProceduralModeling:

Procedural Modeling
~~~~~~~~~~~~~~~~~~~~~

This chapter covers high-level model design. For detailed documentation on programmatic modeling via the :ref:`mjSpec`
API—including loading, editing, compiling, and saving models in C/C++ or Python—see the
:doc:`Model Editing <programming/modeledit>` chapter.


.. _Mechanisms:

MJCF Mechanisms
---------------

MJCF uses several mechanisms for model creation which span multiple model elements. To avoid repetition we describe them
in detail only once in this section. These mechanisms do not correspond to new simulation concepts beyond those
introduced in the Computation chapter. Their role is to simplify the creation of MJCF models, and to enable the use of
different data formats without need for manual conversion to a canonical format.

.. _CTree:

Kinematic tree
~~~~~~~~~~~~~~

The main part of the MJCF file is an XML tree created by nested :ref:`body <body>` elements. The top-level body is
special and is called :el:`worldbody`. This tree organization is in contrast with URDF where one creates a collection of
links and then connects them with joints that specify a child and a parent link. In MJCF the child body is literally a
child of the parent body, in the sense of XML.

When a :ref:`joint <body-joint>` is defined inside a body, its function is not to connect the parent and child but
rather to create motion degrees of freedom between them. If no joints are defined within a given body, that body is
welded to its parent. A body in MJCF can contain multiple joints, thus there is no need to introduce dummy bodies for
creating composite joints. Instead simply define all the primitive joints that form the desired composite joint within
the same body. For example, two sliders and one hinge can be used to model a body moving in a plane.

Other MJCF elements can be defined within the tree created by nested body elements, in particular
:ref:`joint <body-joint>`, :ref:`geom <body-geom>`, :ref:`site <body-site>`, :ref:`camera <body-camera>`, :ref:`light
<body-light>`. When an element is defined within a body, it is fixed to the local frame of that body and always moves
with it. Elements that refer to multiple bodies, or do not refer to bodies at all, are defined in separate sections
outside the kinematic tree.

.. _CDefault:

Default settings
~~~~~~~~~~~~~~~~

MJCF has an elaborate mechanism for setting default attribute values. This allows us to have a large number of elements
and attributes needed to expose the rich functionality of the software, and at the same time write short and readable
model files. This mechanism further enables the user to introduce a change in one place and have it propagate throughout
the model. We start with an example.

.. code-block:: xml

   <mujoco>
     <default class="main">
       <geom rgba="1 0 0 1"/>
       <default class="sub">
         <geom rgba="0 1 0 1"/>
       </default>
     </default>

     <worldbody>
       <geom type="box"/>
       <body childclass="sub">
         <geom type="ellipsoid"/>
         <geom type="sphere" rgba="0 0 1 1"/>
         <geom type="cylinder" class="main"/>
       </body>
     </worldbody>
   </mujoco>

This example will not actually compile because some required information is missing, but here we are only interested
in the setting of geom rgba values. The four geoms created above will end up with the following rgba values as a
result of the default setting mechanism:

========= =========
geom type geom rgba
========= =========
box       1 0 0 1
ellipsoid 0 1 0 1
sphere    0 0 1 1
cylinder  1 0 0 1
========= =========


The box uses the top-level defaults class "main" to set the values of its undefined attributes, because no other class
was specified. The body specifies childclass "sub", causing all children of this body (and all their children etc.) to
use class "sub" unless specified otherwise. So the ellipsoid uses class "sub". The sphere has explicitly defined rgba
which overrides the default settings. The cylinder specifies defaults class "main", and so it uses "main" instead of
"sub", even though the latter was specified in the childclass attribute of the body containing the geom.

Now we describe the general rules. MuJoCo supports unlimited number of defaults classes, created by possibly nested
:ref:`default <default>` elements in the XML. Each class has a unique name -- which is a required
attribute except for the top-level class whose name is "main" if left undefined. Each class also has a complete
collection of dummy model elements, with their attributes set as follows. When a defaults class is defined within
another defaults class, the child automatically inherits all attribute values from the parent. It can then override
some or all of them by defining the corresponding attributes. The top-level defaults class does not have a parent, and
so its attributes are initialized to internal defaults which are shown in the :doc:`Reference chapter<XMLreference>`.

The dummy elements contained in the defaults classes are not part of the model; they are only used to initialize the
attribute values of the actual model elements. When an actual element is first created, all its attributes are copied
from the corresponding dummy element in the defaults class that is currently active. There is always an active
defaults class, which can be determined in one of three ways. If no class is specified in the present element or any
of its ancestor bodies, the top-level class is used (regardless of whether it is called "main" or something else). If
no class is specified in the present element but one or more of its ancestor bodies specify a childclass, then the
childclass from the nearest ancestor body is used. If the present element specifies a class, that class is used
regardless of any childclass attributes in its ancestor bodies.

Some attributes, such as body inertia, can be in a special undefined state. This instructs the compiler to infer the
corresponding value from other information, in this case the inertias of the geoms attached to the body. The undefined
state cannot be entered in the XML file. Therefore once an attribute is defined in a given class, it cannot be undefined
in that class or in any of its child classes. So if the goal is to leave a certain attribute undefined in a given model
element, it must be undefined in the active defaults class.

A final twist here is actuators. They are different because some of the actuator-related elements are actually
shortcuts, and shortcuts interact with the defaults setting mechanism in a non-obvious way. This is explained in the
:ref:`Actuator shortcuts <CActShortcuts>` section below.

.. _CFrame:

Coordinate frames
~~~~~~~~~~~~~~~~~

The positions and orientations of all elements defined in the kinematic tree are expressed in local coordinates,
relative to the parent body for bodies, and relative to the body that contains the element for geoms, joints, sites,
cameras and lights.

A related attribute is :ref:`compiler/angle<compiler-angle>`. It specifies whether angles in the MJCF file are expressed
in degrees or radians (after compilation, angles are always expressed in radians).

Positions are specified using

:at:`pos`: :at-val:`real(3), "0 0 0"`
   Position relative to parent.

.. _COrientation:

Frame orientations
^^^^^^^^^^^^^^^^^^

Several model elements have right-handed spatial frames associated with them. These are all the elements defined in the
kinematic tree except for joints. A spatial frame is defined by its position and orientation. Specifying 3D positions is
straightforward, but specifying 3D orientations can be challenging. This is why MJCF provides several alternative
mechanisms. No matter which mechanism the user chooses, the frame orientation is always converted internally to a unit
quaternion. Recall that a 3D rotation by angle :math:`a` around axis given by the unit vector :math:`(x, y, z)`
corresponds to the quaternion :math:`(\cos(a/2), \: \sin(a/2) \cdot (x, y, z))`. Also recall that every 3D orientation
can be uniquely specified by a single 3D rotation by some angle around some axis.

All MJCF elements that have spatial frames allow the five attributes listed below. The frame orientation is specified
using at most one of these attributes. The :at:`quat` attribute has a default value corresponding to the null
rotation, while the others are initialized in the special undefined state. Thus if none of these attributes are
specified by the user, the frame is not rotated.

:at:`quat`: :at-val:`real(4), "1 0 0 0"`
   If the quaternion is known, this is the preferred was to specify the frame orientation because it does not involve
   conversions. Instead it is normalized to unit length and copied into mjModel during compilation. When a model is
   saved as MJCF in the canonical notation (:ref:`savecanonical<compiler-savecanonical>`), or with the values which
   compilation made (:ref:`savecompiled<compiler-savecompiled>`), all frame orientations are expressed as quaternions
   using this attribute; otherwise each is saved as it was written.
:at:`axisangle`: :at-val:`real(4), optional`
   These are the quantities :math:`(x, y, z, a)` mentioned above. The last number is the angle of rotation, in degrees
   or radians as specified by the :at:`angle` attribute of :ref:`compiler <compiler>`. The first three numbers determine
   a 3D vector which is the rotation axis. This vector is normalized to unit length during compilation, so the user can
   specify a vector of any non-zero length. Keep in mind that the rotation is right-handed; if the direction of the
   vector :math:`(x, y, z)` is reversed this will result in the opposite rotation. Changing the sign of :math:`a` can
   also be used to specify the opposite rotation.
:at:`euler`: :at-val:`real(3), optional`
   Rotation angles around three coordinate axes. The sequence of axes around which these rotations are applied is
   determined by the :at:`eulerseq` attribute of :ref:`compiler <compiler>` and is the same for the
   entire model.
:at:`xyaxes`: :at-val:`real(6), optional`
   The first 3 numbers are the X axis of the frame. The next 3 numbers are the Y axis of the frame, which is
   automatically made orthogonal to the X axis. The Z axis is then defined as the cross-product of the X and Y axes.
:at:`zaxis`: :at-val:`real(3), optional`
   The Z axis of the frame. The compiler finds the minimal rotation that maps the vector :math:`(0, 0, 1)` into the
   vector specified here. This determines the X and Y axes of the frame implicitly. This is useful for geoms with
   rotational symmetry around the Z axis, as well as lights -- which are oriented along the Z axis of their frame.

.. _CSolver:

Solver parameters
~~~~~~~~~~~~~~~~~

The constraint solver finds forces that satisfy soft constraints, parameterized by three quantities: the *impedance*
:math:`d` (how strongly to enforce the constraint), *stiffness* :math:`k`, and *damping* :math:`b` (how to respond to
violations). These are described mathematically in the :ref:`Parameters <soParameters>` section of the Computation
chapter. Here we explain how to set them. Setting is done indirectly, through the attributes :at:`solref` and
:at:`solimp` which are available in all MJCF elements involving constraints. These parameters can be adjusted per
constraint, or per defaults class, or left undefined -- in which case MuJoCo uses the internal defaults shown below.
Note also the override mechanism available in :ref:`option <option>`; it can be used to change all contact-related
solver parameters at runtime, so as to experiment interactively with parameter settings or implement continuation
methods for numerical optimization.

Here we focus on a single scalar constraint. Using slightly different notation from the Computation chapter, let
:math:`\ac` denote the acceleration, :math:`v` the velocity, :math:`r` the position or residual (defined as 0 in
friction dimensions), :math:`k` and :math:`b` the stiffness and damping of the virtual spring used to define the
reference acceleration :math:`\ar = -b v - k r` (see :eq:`eq:aref`).
Let :math:`d` be the constraint impedance, and :math:`\au` the
acceleration in the absence of constraint force. Our earlier analysis revealed that the dynamics in constraint space are
approximately

.. math::
   \ac + d \cdot (b v + k r) = (1 - d)\cdot \au
   :label: eq:constraint

Again, the parameters that are under the user's control are :math:`d, b, k`. The remaining quantities are functions of
the system state and are computed automatically at each time step.

.. _CSolverImpedance:

Impedance
^^^^^^^^^

We begin by explaining the constraint impedance :math:`d`.

.. admonition:: Intuitive description of the **impedance**

   The *impedance* :math:`d \in (0, 1)` corresponds to a constraint's **ability to generate force**.
   Small values of :math:`d` correspond to weak constraints while large values of :math:`d`
   correspond to strong constraints. The impedance affects the constraint at all times, in particular when the system is
   at rest. Impedance is set using the :at:`solimp` attribute.

Recall that :math:`d` must lie between 0 and 1; internally MuJoCo clamps it to the range [:ref:`mjMINIMP mjMAXIMP
<glNumericEngine>`] which is currently set to [0.0001 0.9999]. It causes the solver to interpolate between the unforced
acceleration :math:`\au` and reference acceleration :math:`\ar`. The user can set :math:`d` to a constant, or
take advantage of its interpolating property and make it position-dependent, i.e., a function of the constraint
violation :math:`r`. Position-dependent impedance can be used to model soft contact layers around objects, or define
equality constraints that become stronger with larger violation (so as to approximate backlash, for example). The shape
of the function :math:`d(r)` is determined by the element-specific parameter vector :at:`solimp`.

**solimp :** real(5), "0.9 0.95 0.001 0.5 2"
   The five numbers (:math:`d_0`, :math:`d_\mathrm{w}`, :math:`\text{width}`, :math:`\text{midpoint}`,
   :math:`\text{power}`) parameterize :math:`d(r)` -- the impedance :math:`d` as a function of the constraint
   violation :math:`r`.

   The first 3 values indicate that the impedance will vary smoothly as :math:`r` varies from
   :math:`0` to :math:`\text{width}`:

   .. math::
      d(0) = d_0, \quad d(\text{width}) = d_\mathrm{w}

   The 4th and 5th values, :math:`\text{midpoint}` and :math:`\text{power}`, control the shape of the sigmoidal
   function that interpolates between :math:`d_0` and :math:`d_\mathrm{w}`, as shown in the plots below.
   The plots show two reflected sigmoids, because the impedance :math:`d(r)` depends on the absolute
   value of :math:`r`. The :math:`\text{power}` (of the polynomial spline used to generate the function) must be 1 or
   greater. The :math:`\text{midpoint}` (specifying the inflection point) must be between 0 and 1, and is expressed in
   units of :math:`\text{width}`. Note that when :math:`\text{power}` is 1, the function is linear regardless of the
   :math:`\text{midpoint}`.

   .. image:: images/modeling/impedance.svg
      :alt: Impedance curves with midpoint 0.2, 0.5 and 0.8 by row and power 1, 2 and 6 by column.
            The negative-residual half is shaded; dotted lines mark midpoint times width.
      :width: 99%
      :align: center
      :class: only-light

   .. image:: images/modeling/impedance_dark.svg
      :alt: Impedance curves with midpoint 0.2, 0.5 and 0.8 by row and power 1, 2 and 6 by column.
            The negative-residual half is shaded; dotted lines mark midpoint times width.
      :width: 99%
      :align: center
      :class: only-dark

   These plots show the impedance :math:`d(r)` as a function of the constraint violation :math:`r`. For equality
   constraints, :math:`r` is the constraint violation itself. For limits, normal directions of elliptic cones and all
   directions of pyramidal cones, :math:`r` is the distance minus the margin at which the constraint becomes active
   (the :ref:`margin<body-geom-margin>` attribute for contacts). These unilateral constraints are active only when
   :math:`r<0`, shown by the shaded region.

   For frictional constraints, see :ref:`Friction<CSolverFriction>`.

   .. _solimp0:

   .. admonition:: Smoothness and differentiability
      :class: tip

      For completely smooth (differentiable) dynamics, limits and contacts should have :math:`d_0=0` (``solimp[0]=0``).
      Specifically for contacts, note that the legacy default ``option/solmix="average"`` averages :math:`d_0=0` with a
      default geom's ``0.9`` to ``0.45``, introducing a force jump at contact onset; setting
      :ref:`option/solmix <option-solmix>` to ``"series"`` preserves :math:`d_0=0` (even against flat-impedance geoms
      with ``width="0"``). See :ref:`mixing rules<solmixing>`, the discussion of derivatives in the
      :ref:`Computation chapter<derivatives>`, and the :ref:`mjd_transitionFD` documentation.

.. _CSolverReference:

Reference
^^^^^^^^^

Next we explain the setting of the stiffness :math:`k` and damping :math:`b` which control the reference acceleration
:math:`\ar`.

.. admonition:: Intuitive description of the **reference acceleration**

   The *reference acceleration* :math:`\ar` determines the **motion that constraint is trying to achieve** in order to
   rectify violation. Imagine a body dropped onto the plane. Upon impact the constraint will generate a normal force
   which attempts to rectify the penetration using a particular motion; this motion is the reference acceleration.

   Another way of understanding the reference acceleration is to think of the unmodeled deformation variables
   described in the :ref:`Computation chapter<soPrimal>`. Imagine two bodies pressed together, leading to deformation at
   the contact. Now pull the bodies apart very quickly; the motion of the deformation as it settles into its undeformed
   state is the reference acceleration.

   This acceleration is defined by two numbers, a stiffness :math:`k` and damping :math:`b` which can be set directly or
   re-parameterized as the time-constant and damping ratio of a mass-spring-damper system (a `harmonic oscillator
   <https://en.wikipedia.org/wiki/Harmonic_oscillator>`__). The reference acceleration is controlled by the :at:`solref`
   attribute.

There are two formats for this attribute, determined by the sign of the numbers. If both numbers are positive the
specification is considered to be in the :math:`(\text{timeconst}, \text{dampratio})` format. If negative it is in the
"direct" :math:`(-\text{stiffness}, -\text{damping})` format.

For frictional constraints, the mass-spring-damper analysis below does not directly apply;
see :ref:`Friction<CSolverFriction>`.

**solref :** real(2), "0.02 1"
   We first describe the default, positive-value format where the two numbers are
   :math:`(\text{timeconst}, \text{dampratio})`.

   .. _soRefScaling:

   The idea here is to re-parameterize the model in terms of the time constant and damping ratio of a mass-spring-damper
   system. By "time constant" we mean the inverse of the natural frequency times the damping ratio. Now recall that the
   products :math:`d \cdot k` and :math:`d \cdot b` in :eq:`eq:constraint` are the effective stiffness and damping in
   constraint space. Because the impedance :math:`d(r)` varies with the
   position residual :math:`r`, we cannot achieve constant mass-spring-damper properties; completely undoing the scaling
   by :math:`d` is undesirable because the limit :math:`d = 0` would no longer disable the constraint. Instead, we
   absorb one factor of :math:`d(r)` into :math:`k` (but not into :math:`b`), so that the damping ratio remains constant
   while the time constant scales with :math:`d(r)`. The formulas are

   .. math::
      :label: eq:solref_standard

      \begin{aligned}
      b &= 2 / (d_\mathrm{w}\cdot \text{timeconst}) \\
      k &= d(r) / (d_\mathrm{w}^2 \cdot \text{timeconst}^2 \cdot \text{dampratio}^2) \\
      \end{aligned}

   The timeconst parameter should be at least two times larger than the simulation time step, otherwise the system can
   become too stiff relative to the numerical integrator (especially when Euler integration is used) and the simulation
   can go unstable. This is enforced internally, unless the :ref:`refsafe<option-flag-refsafe>` attribute of :ref:`flag
   <option-flag>` is set to false. The :math:`\text{dampratio}` parameter would normally be set to 1, corresponding to
   critical damping. Smaller values result in under-damped or bouncy constraints, while larger values result in
   over-damped constraints. Combining :eq:`eq:solref_standard` with :eq:`eq:constraint`, we can derive the following
   If the reference acceleration is given using the positive number format and the impedance is constant
   :math:`d = d_0 = d_\mathrm{w}`, then the penetration depth at rest is

   .. math::
      r = \au \cdot (1 - d) \cdot \text{timeconst}^2 \cdot \text{dampratio}^2

   Next we describe the direct format where the two numbers are :math:`(-\text{stiffness}, -\text{damping})`. This
   allows direct control over restitution in particular. We still apply some scaling so that the same numbers can be
   used with different impedances, but the scaling no longer depends on :math:`r` and the two numbers no longer
   interact. The scaling formulas are

   .. math::
      :label: eq:solref_direct

      \begin{aligned}
      b &= \text{damping} / d_\mathrm{w} \\
      k &= \text{stiffness} \cdot d(r) / d_\mathrm{w}^2 \\
      \end{aligned}

   Similarly to the derivation following :eq:`eq:solref_standard`, if the reference acceleration is given using the
   impedance is constant, then the penetration depth at rest is

   .. math::
      r = \frac{\au (1 - d)}{\text{stiffness}}

.. tip::
   In the positive-value default format, the :math:`\text{timeconst}` parameter controls constraint **softness**.
   It is specified in units of time and means "how quickly is the constraint trying to resolve the violation". Larger
   values correspond to softer constraints.

   The negative-value "direct" format is more flexible, for example allowing for perfectly elastic collisions
   (:math:`\text{damping} = 0`). It is the recommended format for system identification.

   A :math:`\text{dampratio}` of 1 in the positive-value format is equivalent to
   :math:`\text{damping} = 2 \sqrt{ \text{stiffness} }` in the direct format.

.. _CSolverFriction:

Friction
^^^^^^^^

Friction loss constraints (in joints and tendons) and friction dimensions of elliptic contact cones have zero position
violation: :math:`r \equiv 0`. This simplifies the constraint model (see also :ref:`soParameters`):

- The **impedance** is always :math:`d_0` (:at:`solimp[0]`), since :math:`d(r)` is evaluated at :math:`r=0`.
  The sigmoid shape parameters (:math:`\text{width}`, :math:`\text{midpoint}`, :math:`\text{power}`) have no effect.
- The dynamics are **first-order** (exponential decay of constraint velocity, no spring): the stiffness :math:`k` is
  always 0.
- In the standard :at:`solref` format, the time constant controls exponential velocity decay. The damping ratio is
  ignored (it only appears in the :math:`k` formula).
- In the direct :at:`solref` format, the damping (second value) is used but the stiffness (first value) is ignored.
- :math:`d_\mathrm{w}` (:at:`solimp[1]`) still affects the damping :math:`b` as a scaling denominator
  (:eq:`eq:solref_standard`, :eq:`eq:solref_direct`), even though it does not affect the impedance.

See :ref:`slow slippage<CSlowSlippage>` for the implications of this model for exact sticking and practical guidance.

.. _CContact:

Contact parameters
~~~~~~~~~~~~~~~~~~

The parameters of each contact were described in the :ref:`Contact <coContact>` section of the Computation
chapter. Here we explain how these parameters are set. If the geom pair is explicitly defined with the XML element
:ref:`pair <contact-pair>`, it has attributes specifying all contact parameters directly. In that case the
parameters of the individual geoms are ignored. If on the other hand the contact is generated by the dynamic mechanism,
its parameters need to be inferred from the two geoms in the contact pair. If the two geoms have identical parameters
there is nothing to do, but what if their parameters are different? In that case we use the geom attribute
:at:`priority`, along with the global :ref:`option/fricmix <option-fricmix>` and :ref:`option/solmix <option-solmix>`
rules, to decide how to combine them. The
combination rules for each contact parameter are as follows:

**condim**
   If one of the two geoms has higher priority, its condim is used. If both geoms have the same priority, the maximum of
   the two condims is used. In this way a frictionless geom and a frictional geom form a frictional contact, unless the
   frictionless geom has higher priority. The latter is desirable in particle systems for example, where we may not want
   the particles to stick to any objects.
**friction**
   Recall that contacts can have up to 5 friction coefficients: two tangential, one torsional, two rolling. Each contact
   in mjData.contact actually has all 5 of them, even if condim is less than 6 and not all coefficients are used. In
   contrast, geoms have only 3 friction coefficients: tangential (same for both axes), torsional, rolling (same for both
   axes). Each of these 3D vectors of friction coefficients is expanded into a 5D vector of friction coefficients by
   replicating the tangential and rolling components. See the :ref:`Contact<coContact>` section in the Computation
   chapter for an intuitive description of the semantics of tangential, torsional and rolling coefficients.

   The contact friction coefficients are then computed according to the following rule: if one of the two geoms has
   higher priority, its friction coefficients are used. Otherwise, the friction coefficients of the two geoms are
   combined element-wise according to :ref:`option/fricmix <option-fricmix>`: maximum (:at-val:`max`, the default),
   geometric mean (:at-val:`geometric`), or minimum (:at-val:`min`).

   The reason for having 5 coefficients per contact and only 3 per geom is as follows. For a contact pair, we want to
   allow the most flexible model our solver can handle. As mentioned earlier, anisotropic friction can be exploited to
   model effects such as skating. This however requires knowing how the two axes of the contact tangent plane are
   oriented. For a predefined contact pair we know the two geom types in advance, and the corresponding collision
   function always generates contact frames oriented in the same way -- which we do not describe here but it can be seen
   in the visualizer. For individual geoms however, we do not know which other geoms they might collide with and what
   their geom types might be, so there is no way to know how the contact tangent plane will be oriented when specifying
   an individual geom. This is why MuJoCo does not allow anisotropic friction in the individual geom specifications, but
   only in the explicit contact pair specifications.
**margin**, **gap**
   The sum of the two geom margins (or gaps respectively) is used. The geom priority is ignored here, because the
   margin and gap are distance properties and a one-sided specification makes little sense.
   See :ref:`margin and gap<coMarginGap>`.

.. _solmixing:

**solref**, **solimp**
   If one of the two geoms has higher :ref:`priority<body-geom-priority>`, its :at:`solref` and :at:`solimp` parameters
   are used. If both geoms have the same priority, the parameters are combined according to the global
   :ref:`option/solmix <option-solmix>` rule (:ref:`mjtSolMix`). Both modes are symmetric and idempotent (two identical
   geoms reproduce their own parameters).

   - :at-val:`average` *(default, legacy)*:
     For :at:`solref`, uses the element-wise arithmetic average when both geoms use the standard format
     (``solref[0] > 0``); if either uses the direct format (non-positive), uses the element-wise minimum (for two direct
     values this selects the larger stiffness and larger damping; for mixed formats it selects the direct value). For
     :at:`solimp`, uses the element-wise arithmetic average of all five components.

   - :at-val:`series` *(viscoelastic compliance in series; softer surface dominates)*:
     Models two compliant surfaces in series under a complex modulus :math:`E^* = E(1 + 2 i \zeta)` (normalized so
     identical surfaces preserve their parameters). First, :at:`solref` is converted to acceleration-space stiffness and
     damping :math:`(k, b)` (prior to the :math:`d_\mathrm{w}` scaling applied in :eq:`eq:solref_standard` and
     :eq:`eq:solref_direct`), unifying the standard and direct formats:

     .. math::
        \begin{aligned}
        k_i &= \begin{cases} (\tau_i \zeta_i)^{-2} & \text{standard } (\tau_i, \zeta_i) > 0 \\ -\text{solref}_i[0] & \text{direct } \le 0 \end{cases} \\
        b_i &= \begin{cases} 2 / \tau_i & \text{standard } (\tau_i, \zeta_i) > 0 \\ -\text{solref}_i[1] & \text{direct } \le 0 \end{cases}
        \end{aligned}

     The combined parameters are then:

     .. math::
        k = \frac{2 k_1 k_2}{k_1 + k_2},
        \qquad
        \zeta = \frac{k_2 \zeta_1 + k_1 \zeta_2}{k_1 + k_2},
        \qquad
        b = 2 \sqrt{k}\,\zeta

     where :math:`\zeta_i = b_i / (2\sqrt{k_i})`. The combined :math:`(k, b)` is converted back to standard format
     :math:`(\tau, \zeta) = (2/b,\; b / (2\sqrt{k}))` when both inputs are in standard format (preserving
     :ref:`refsafe <option-flag-refsafe>`), and written in direct format :math:`(-k, -b)` when either input is direct
     or when :math:`k = 0` or :math:`b = 0`. When both surfaces are critically damped (:math:`\zeta_1 = \zeta_2 = 1`),
     this preserves :math:`\zeta = 1` and reduces to the RMS time constant :math:`\tau = \sqrt{(\tau_1^2 + \tau_2^2)/2}`.
     Weighting :math:`\zeta` by each surface's share of elastic strain energy (:math:`k_2 / (k_1 + k_2)` for surface 1)
     means a bouncy object rebounds off a rigid damped floor (which barely deforms) while coming to rest on a soft
     damped cushion (which absorbs the deformation). Pure-damper edge case: if one surface has :math:`k_i = 0`, the
     contact has :math:`k = 0` and takes that surface's damping; if both have :math:`k = 0`, :math:`b` uses the harmonic
     mean.

     For :at:`solimp`, in MuJoCo's primal formulation (:eq:`eq:impedance_R`) the regularizer
     :math:`R = \frac{1 - d}{d}\hat{A}` is the inverse deformation inertia. Averaging two series compliances
     :math:`R = \frac{1}{2}(R_1 + R_2)` simplifies identically to the **harmonic mean of impedance** for :math:`d_0` and
     :math:`d_\mathrm{w}`:

     .. math::
        d = \frac{2 d_1 d_2}{d_1 + d_2} \quad (d = 0 \text{ if either } d_i = 0)

     (Impedance is clamped to ``[mjMINIMP, mjMAXIMP]`` after mixing.) The sigmoid shape parameters (:math:`\text{width}`,
     :math:`\text{midpoint}`, :math:`\text{power}`) use the arithmetic average so that a flat rigid geom
     (:math:`\text{width} = 0`) does not collapse a soft or differentiable ramp and :math:`\text{midpoint}` remains
     symmetric around ``0.5``.

   **Contact differentiability**:
   Under :at-val:`series`, smooth contact onset is preserved: if either geom has :math:`d_0 = 0` (with positive
   :math:`\text{width}`), the combined contact has :math:`d_0 = 0` and positive :math:`\text{width}` even against
   default (``d_0 = 0.9``) or flat-impedance (``width = 0``) geoms. Under the legacy :at-val:`average` mode, ``0`` and
   ``0.9`` average to ``0.45``, introducing a force discontinuity at contact onset. See
   :ref:`Smoothness and differentiability <solimp0>` and the :ref:`Derivatives <derivatives>` section of the
   Computation chapter.

.. _COverride:

Contact override
~~~~~~~~~~~~~~~~

MuJoCo uses an elaborate as well as novel :ref:`Constraint model <Constraint>` described in the
Computation chapter. Gaining an intuition for how this model works requires some experimentation. In order to
facilitate this process, we provide a mechanism to override some of the solver parameters, without making changes to
the actual model. Once the override is disabled, the simulation reverts to the parameters specified in the model. This
mechanism can also be used to implement continuation methods in the context of numerical optimization (such as optimal
control or state estimation). This is done by allowing contacts to act from a distance in the early phases of
optimization---so as to help the optimizer find a gradient and get close to a good solution---and reducing this effect
later to make the final solution physically realistic.

The relevant settings here are the :at:`override` attribute of :ref:`flag <option-flag>` which
enables and disables this mechanism, and the :at:`o_margin`, :at:`o_solref`, :at:`o_solimp` attributes of
:ref:`option <option>` which specify the new solver parameters. Note that the override applies only to
contacts, and not to other types of constraints. In principle there are many real-valued parameters in a MuJoCo model
that could benefit from a similar override mechanism. However we had to draw a line somewhere, and contacts are the
natural choice because they give rise to the richest yet most difficult-to-tune behavior. Furthermore, contact
dynamics often present a challenge in terms of numerical optimization, and experience has shown that continuation over
contact parameters can help avoid local minima.

.. _CUser:

User parameters
~~~~~~~~~~~~~~~

A number of MJCF elements have the optional attribute :at:`user`, which defines a custom element-specific parameter
array. This interacts with the corresponding "nuser_XXX" attribute of the :ref:`size <size>` element. If for example we
set :at:`nuser_geom` to 5, then every geom in mjModel will have a custom array of 5 real-valued parameters. These geom-
specific parameters are either defined in the MJCF file via the :at:`user` attribute of :ref:`geom <body-geom>`, or set
to 0 by the compiler if this attribute is omitted. The default value of all "nuser_XXX" attributes is -1, which
instructs the compiler to automatically set this value to the length of the maximum associated :at:`user` attribute
defined in the model. MuJoCo does not use these parameters in any internal computations; instead they are available for
custom computations. The parser allows arrays of arbitrary length in the XML, and the compiler later resizes them to
length nuser_XXX.

Some element-specific parameters that are normally used in internal computations can also be used in custom
computations. This is done by installing user callbacks which override parts of the simulation pipeline. For example,
the :ref:`general <actuator-general>` actuator element has attributes :at:`dyntype` and :at:`dynprm`. If
:at:`dyntype` is set to "user", then MuJoCo will call :ref:`mjcb_act_dyn` to compute
the actuator dynamics instead of calling its internal function. The user function pointed to by
:ref:`mjcb_act_dyn` can interpret the parameters defined in :at:`dynprm` however it
wishes. However the length of this parameter array cannot be changed (unlike the custom arrays described earlier whose
length is defined in the MJCF file). The same applies to other callbacks.

In addition to the element-specific user parameters described above, one can include global data in the model via
:ref:`custom <custom>` elements. For data that change in the course of the simulation, there is also
the array mjData.userdata whose size is determined by the :at:`nuserdata` attribute of the
:ref:`size <size>` element.

.. _CAlgorithms:

Solver settings
~~~~~~~~~~~~~~~

The computation of constraint forces and constrained accelerations involves solving an optimization problem
numerically. MuJoCo has three algorithms for solving this optimization problem: Newton, CG, PGS. Each of them can be
applied to a pyramidal or elliptic model of the friction cones, and with dense or sparse constraint Jacobians. In
addition, the user can specify the maximum number of iterations, and tolerance level which controls early termination.
There is also a NoSlip solver, which is a post-processing step enabled by specifying a positive number of NoSlip
iterations. All these algorithm settings can be specified in the :ref:`option <option>` element.

The default settings work well for most models, but in some cases it is necessary to tune the algorithm. The best way to
do this is to experiment with the relevant settings and use the visual profiler in :ref:`simulate.cc <saSimulate>`,
which shows the timing of different computations as well as solver statistics per iteration. We can offer the following
general guidelines and observations:

-  The constraint Jacobian should be dense for small models and sparse for large models. The default setting is 'auto';
   it resolves to dense when the number of degrees of freedom is up to 60, and sparse over 60. Note however that the
   threshold is better defined in terms of number of active constraints, which is model and behavior dependent.
-  The choice between pyramidal and elliptic friction cones is a modeling choice rather than an algorithmic choice,
   i.e., it leads to a different optimization problem solved with the same algorithms. Elliptic cones correspond more
   closely to physical reality. However pyramidal cones can improve the performance of the algorithms -- but not
   necessarily. While the default is pyramidal, we recommend trying the elliptic cones. When contact slip is a problem,
   the best way to suppress it is to use elliptic cones, large impratio, and the Newton algorithm with very small
   tolerance. If that is not sufficient, enable the Noslip solver.
-  The Newton algorithm is the best choice for most models. It has quadratic convergence near the global minimum and
   gets there in surprisingly few iterations -- usually around 5, and rarely more than 20. It should be used with
   aggressive tolerance values, say 1e-10, because it is capable of achieving high accuracy without added delay (due to
   quadratic convergence at the end). Sparse Newton folds elliptic friction cones into the Hessian, batches Cholesky
   updates, and automatically reorders :el:`flex` DOFs, so slowdowns mainly occur in very large scenes where sparse
   Cholesky fill-in still dominates (for instance, un-reordered rigid hub bodies; see
   :ref:`Body ordering and fill-in <CBodyOrdering>` below) or under heavy active-set churn across many slipping
   contacts. Note that the number of non-zeros in the factorized Hessian can be monitored in the profiler.
-  The CG algorithm can be faster in those very large or high-fill-in regimes. In general CG shows linear convergence
   with a good rate, though it requires many more iterations than Newton, especially when high accuracy is desired.
   However each iteration is cheap and unaffected by Cholesky fill-in or elliptic-cone Hessian updates, making CG a
   useful alternative when Hessian factorization dominates step time.
-  The PGS solver is best when the number of degrees of freedom is larger than the number of constraints. PGS solves a
   constrained optimization problem and has sub-linear convergence in our experience, however it usually makes rapid
   progress on the first few iterations. So it is a good choice when inaccurate solutions can be tolerated. For systems
   with large mass ratios or other model properties causing poor conditioning, PGS convergence tends to be rather slow.
   Keep in mind that PGS performs sequential updates, and therefore breaks symmetry in systems where the physics should
   be symmetric. In contrast, CG and Newton perform parallel updates and preserve symmetry.
-  The default NoSlip solver is a modified PGS solver executed as a post-processing step after the main solver (Newton,
   CG, or PGS). It updates only the constraint forces in friction dimensions with regularization disabled, which
   suppresses soft-constraint drift but is an ad-hoc cascade that can occasionally cause instabilities in complex
   multi-contact models. With Newton or CG, the :ref:`primalnoslip<option-flag-primalnoslip>` flag runs NoSlip inside
   the main solver instead, which is faster on contact-rich models; see :ref:`NoSlip<soNoSlip>` for its mechanics and
   for when to keep the default.
-  PGS has a setup cost (in terms of CPU time) for computing the inverse inertia in constraint space. Similarly, Newton
   has a setup cost for the initial factorization of the Hessian, and incurs additional factorization costs depending on
   how many factorization updates are needed later. CG does not have any setup cost. Since the default NoSlip solver is
   also a PGS solver, the PGS setup cost is paid whenever NoSlip is enabled unless
   :ref:`primalnoslip<option-flag-primalnoslip>` is set with Newton or CG; when both PGS and dual NoSlip are enabled,
   the setup operation is shared and paid once.

.. _CBodyOrdering:

Body ordering and fill-in
^^^^^^^^^^^^^^^^^^^^^^^^^

.. tip::
   Declare moving bodies with many contacts *before* the objects they interact with in :el:`worldbody`, so they receive
   lower DOF indices and avoid dense Cholesky fill-in.

In sparse mode, the Newton solver factorizes the Hessian :math:`H = \widehat{M} + J^T D J` using reverse-order Cholesky,
eliminating degrees of freedom from last to first (:math:`\nv - 1` down to :math:`0`, i.e., from leaves to root). For
the tree-structured matrix :math:`\widehat{M}` alone, this elimination order is `optimal and produces zero fill-in
<https://link.springer.com/book/10.1007/978-1-4899-7560-7>`_. Contacts, tendons, and equality constraints add off-tree
couplings in :math:`J^T D J`: when DOF :math:`r` is eliminated, it creates fill-in between **all lower-indexed DOFs**
(:math:`c < r`) currently coupled to :math:`r`, forming a dense clique among them.

Consequently, the declaration order of bodies in :el:`worldbody` can strongly affect solver speed without changing the
physics. A moving "hub" body that simultaneously contacts many other bodies -- such as an actuated tray, sieve,
container, or platform -- should be declared *before* the objects resting on or inside it. If a moving tray is declared
first (low DOFs) and :math:`N` free bodies are declared after it (high DOFs), the free bodies are eliminated first and
only fill into the tray's DOFs, giving an arrowhead sparsity pattern with zero fill-in and :math:`O(N)` factorization
cost. If the tray is declared *last*, it is eliminated first and couples all :math:`N` bodies into a single dense block
with :math:`O(N^3)` cost. Static geoms attached directly to :el:`worldbody` or to welded bodies have no DOFs and are
unaffected by ordering. When a model contains :el:`flex` elements, sparse ``Newton`` automatically computes a
minimum-degree DOF permutation whenever it lowers factorization cost enough to amortize the reordering overhead, so
manual XML ordering of flex bodies or vertices is unnecessary.

.. _CActuators:

Actuators
~~~~~~~~~

This section describes various aspects of using actuators in MuJoCo. See the :ref:`Actuation model <geActuation>`
regarding the computational model.

.. _CActDisable:

Group disable
^^^^^^^^^^^^^

The :ref:`actuatorgroupdisable<option-actuatorgroupdisable>` attribute, which can be changed at runtime by setting the
:ref:`mjOption.disableactuator<mjOption>` integer bitfield, allows the user to disable sets of actuators according to
their :ref:`group<actuator-general-group>`. This feature is convenient when one would like to use multiple types of
actuators for the same kinematic tree. For example consider a robot with firmware that supports multiple control modes
e.g., torque-control and position-control. In this case, one can define both types of actuators in the same MJCF
model, assigning one type of actuator to group 0 and the other to group 1.

.. youtube:: H9qG9Zf2W44
   :aspect: 2:1
   :align: right
   :width: 40%

The :ref:`actuatorgroupdisable<option-actuatorgroupdisable>` MJCF attribute selects which groups are disabled by
default, and :ref:`mjOption.disableactuator<mjOption>` can be set at runtime to switch the active set. Note that the
total number of actuators ``mjModel.nu`` remains unchanged, as do the actuator indices, so it is up to the user to know
that the respective ``mjData.ctrl`` values of disabled actuators will be ignored and produce no force. `This example
model <https://github.com/google-deepmind/mujoco/blob/main/test/engine/testdata/actuation/actuator_group_disable.xml>`__
has three actuator groups which can be toggled at runtime in the :ref:`simulate<saSimulate>` interactive viewer.
See `example model
<https://github.com/google-deepmind/mujoco/blob/main/test/engine/testdata/actuation/actuator_group_disable.xml>`__
and associated screen-capture on the right.

.. _CActShortcuts:

Shortcuts
^^^^^^^^^

As explained in the :ref:`Actuation model <geActuation>` section of the Computation chapter, MuJoCo offers a flexible
actuator model with transmission, activation dynamics and force generation components that can be specified
independently. The full functionality can be accessed via the XML element :ref:`general <actuator-general>` which allows
the user to create a variety of custom actuators. In addition, MJCF provides shortcuts for configuring common actuators.
This is done via the XML elements :ref:`motor <actuator-motor>`, :ref:`position <actuator-position>`, :ref:`velocity
<actuator-velocity>`, :ref:`intvelocity <actuator-intvelocity>`, :ref:`orientation<actuator-orientation>`,
:ref:`pid<actuator-pid>`, :ref:`damper<actuator-damper>`, :ref:`cylinder<actuator-cylinder>`,
:ref:`muscle <actuator-muscle>`, :ref:`adhesion <actuator-adhesion>`, and :ref:`dcmotor<actuator-dcmotor>`. These are
*not* separate model elements. Internally MuJoCo supports only one actuator type. Shortcuts create general actuators
implicitly, set their attributes to suitable values, and expose a subset of attributes with possibly different names.
When a model is saved in the notation it was written in, an actuator is written with its shortcut if reading the
shortcut back gives the same actuator, and as :el:`general` otherwise; in the canonical notation every actuator is
:el:`general`. For example, :el:`position` creates a
position servo with attribute :at:`kp` which is the servo gain. However :el:`general` does not have an attribute
:at:`kp`. Instead the parser adjusts the gain and bias parameters of the general actuator in a coordinated way so as to
mimic a position servo. The same effect could have been achieved by using :el:`general` directly, and setting its
attributes to certain values as described below.

Actuator shortcuts also interact with defaults. Recall that the :ref:`default setting <CDefault>` mechanism involves
classes, each of which has a complete collection of dummy elements (one of each element type) used to initialize the
attributes of the actual model elements. In particular, each defaults class has a single actuator default, written with
:el:`general` or with one of the shortcuts. An actuator inherits all of its class's actuator defaults, including
mechanical attributes like :at:`ctrlrange` and :at:`gear`. Shortcut parameters (:at:`kp`, :at:`kv`, :at:`area`, ...) are
inherited from a default written with the same shortcut, or from a :el:`general` default with the shortcut's gain type,
whose raw gain and bias parameters are read as the shortcut's; they are not inherited from a default written with
another shortcut. In that case the nearest ancestor class whose default the shortcut can inherit from is used, and if
there is none, the shortcut's own documented defaults apply. So a :el:`motor` in a class whose default is
:el:`position` is a plain motor with the class's :at:`ctrlrange`, not a position servo; a :el:`position` in a class
whose default is :el:`general` with :at:`gainprm` "400" has :at:`kp` 400; and a :el:`position` in a child class whose
default is :el:`velocity` has the :at:`kp` of the parent class's :el:`position` default. :el:`general` itself inherits
the raw gain, bias and dynamics parameters of any default, so a :el:`general` which omits these attributes in a class
with a :el:`position` default is a position servo. If several actuator elements are given in one class they are
processed in order: each shortcut resets the gain, bias and dynamics parameters and the activation layout, while
:el:`general` sets only the attributes given explicitly.

.. _CForceRange:

Force limits
^^^^^^^^^^^^

Actuator forces are usually limited between lower and upper bounds. These limits can be enforced in three ways:

Control clamping with :ref:`ctrlrange<actuator-general-ctrlrange>`:
  If this actuator attribute is set, the input control value will be clamped. For simple :ref:`motors<actuator-motor>`,
  clamping the control input is equivalent to clamping the force output.

Force clamping at actuator output with :ref:`forcerange<actuator-general-forcerange>`:
  If this actuator attribute is set, the actuator's output force will be clamped. This attribute is useful for e.g.
  :ref:`position actuators<actuator-position>`, to keep the forces within bounds. Note that position actuators
  usually also require control range clamping to avoid hitting joint limits.

Force clamping at joint input with :ref:`joint/actuatorfrcrange<body-joint-actuatorfrcrange>`:
  This joint attribute clamps the total force from all actuators acting on the joint, after passing through the
  :ref:`transmission<geTransmission>`. It dates from when every actuator had a single input, so that modeling one
  physical actuator with several commands (e.g., a position servo plus a velocity servo, or a motor plus velocity
  feedback) required stacking actuators on the joint and clamping their sum. Prefer a single multi-input actuator
  instead: a :ref:`pid<actuator-pid>` or :ref:`dcmotor<actuator-dcmotor>` with the required subset of ``pos``, ``vel``
  and ``ff`` :ref:`inputs<actuator-pid-input>`, its output bounded by :ref:`forcerange<actuator-general-forcerange>`.
  This keeps the limit on the actuator that produces the force, and the :ref:`actuatorfrc<sensor-actuatorfrc>` sensor
  reports the force actually applied.

  A direct joint actuator with :ref:`efficiency<actuator-general-efficiency>` below 1 cannot use a joint-level limit.
  The limit clamps the sum, but friction depends on each motor's torque, even when the torques cancel. Use
  :at:`forcerange` instead, in actuator units. For example, with ``gear="2"``, use ``forcerange="-12.5 12.5"`` to
  limit the torque before losses to ±25 N·m. To include gravity compensation in both the force limit and friction, set
  :ref:`actuator/gravcomp<actuator-general-gravcomp>` to "true" (see :ref:`Gravity compensation <CGravcomp>`).

  Joint clamping remains useful when the transmission combines actuator forces across joints, yet each joint is
  driven by a single torque-limited motor:

  - In `this example model <https://github.com/google-deepmind/mujoco/blob/main/model/car/car.xml>`__ (similar to a "Dubin's
    Car"), two actuators act on two wheels via a :ref:`fixed tendon<tendon-fixed>` transmission in order to apply
    symmetric (roll forward/back) and antisymmetric (turn right/left) torques.
  - In `this example model <https://github.com/google-deepmind/mujoco/tree/main/test/engine/testdata/actuation/refsite.xml>`__,
    a :ref:`site transmission<actuator-general-refsite>` implements a Cartesian controller of an arm end-effector.
    In order for the computed torques to be realisable by individual, torque-limited joint motors, they need to be
    clamped at the joints.

  Note that in this case, where forces/torques are combined by the transmission, one should use the
  :ref:`jointactuatorfrc<sensor-jointactuatorfrc>` sensor to report the total actuator force acting on a joint, and
  :ref:`joint/actuatorgravcomp<body-joint-actuatorgravcomp>` to include active gravity compensation within the
  joint-level limit. The standard :ref:`actuatorfrc<sensor-actuatorfrc>` sensor will continue to report the pre-clamped
  actuator force.

Force clamping at tendon input with :ref:`tendon/actuatorfrcrange<tendon-spatial-actuatorfrcrange>`:
  This tendon attribute clamps input forces from all actuators acting on the tendon. The same considerations as for
  joints apply: prefer a single multi-input actuator over clamping the sum of several.

The clamping options above are non-exclusive and can be combined as required. A saturated :at:`forcerange` or tendon
:at:`actuatorfrcrange` contributes no implicit damping, since the clamped force does not depend on velocity.

.. _CGravcomp:

Gravity compensation
^^^^^^^^^^^^^^^^^^^^

Setting :ref:`body/gravcomp<body-gravcomp>` on one or more bodies selects which links are compensated and by what
fraction of their weight. MuJoCo computes the resulting joint-space holding force in ``mjData.qfrc_gravcomp``, and the
three modes below choose where that force is added.

.. list-table::
   :header-rows: 1

   * - Mode
     - Models
     - Clamped by
     - Sensed by
     - When actuation is off
     - ``mjData`` field
   * - :ref:`body/gravcomp<body-gravcomp>` alone
     - Passive buoyancy
     - Nothing
     - Neither
     - Stays active
     - ``qfrc_passive``
   * - With :ref:`actuator/gravcomp<actuator-general-gravcomp>`
     - Motor's onboard controller
     - :ref:`forcerange<actuator-general-forcerange>`, then :ref:`actuatorfrcrange<body-joint-actuatorfrcrange>`
     - :ref:`actuatorfrc<sensor-actuatorfrc>`, :ref:`jointactuatorfrc<sensor-jointactuatorfrc>`
     - Drops (flag or group)
     - ``actuator_force``, ``qfrc_actuator``
   * - With :ref:`joint/actuatorgravcomp<body-joint-actuatorgravcomp>`
     - Joint-level controller (cross-joint drives)
     - :at:`actuatorfrcrange` (hinge/slide)
     - :el:`jointactuatorfrc` (hinge/slide)
     - Drops (flag only)
     - ``qfrc_actuator``

In the last column, ``mjData.actuator_force`` is one actuator's own scalar output before
:ref:`gear<actuator-general-gear>` scaling and summing across actuators, while ``mjData.qfrc_actuator`` is the combined
force at each joint after all transmissions (see :ref:`Actuation <geActuation>`). "Flag" refers to the
:ref:`actuation<option-flag-actuation>` disable flag, and "group" refers to
:ref:`actuatorgroupdisable<option-actuatorgroupdisable>`.

All three modes turn off when :ref:`gravity<option-flag-gravity>` is disabled or zero. Both active modes exclude the
force from ``mjData.qfrc_passive``, so ``mjData.qfrc_inverse`` includes it. Only
:ref:`actuator/gravcomp<actuator-general-gravcomp>` feeds :ref:`dcmotor<actuator-dcmotor>` voltage, current dynamics,
and winding heat. It is also the only mode in which the holding force contributes to load-dependent friction from
:ref:`efficiency<actuator-general-efficiency>`. On ball and free joints,
:ref:`joint/actuatorgravcomp<body-joint-actuatorgravcomp>` is neither clamped nor sensed by :el:`jointactuatorfrc`.

**Floating bases.** Each compensated link contributes to all joints between it and the world, including the free
joint of a floating base. Setting :at:`gravcomp` on a limb actuator routes only its own joint's share through the
actuator. The base still receives passive compensation by default. For example, setting :at:`gravcomp` to 1 on
both arms of a standing humanoid reduces the weight on the floor by the weight of the arms. To model an onboard
controller without changing that load, leave :ref:`body/gravcomp<body-gravcomp>` at zero and add the holding torques
for the actuated joints to the control inputs yourself.

.. _CLengthRange:

Length range
^^^^^^^^^^^^

The field ``mjModel.actuator_lengthrange`` contains the range of feasible actuator lengths (or more
precisely, lengths of the actuator's transmission). This is needed to simulate :ref:`muscle actuators <CMuscle>`.
Here we focus on what actuator_lengthrange means and how to set it.

Unlike all other fields of mjModel which are exact physical or geometric quantities, actuator_lengthrange is an
approximation. Intuitively it corresponds to the minimum and maximum length that the actuator's transmission can reach
over all "feasible" configurations of the model. However MuJoCo constraints are soft, so in principle any
configuration is feasible. Yet we need a well-defined range for muscle modeling. There are three ways to set this
range: (1) provide it explicitly using the attribute lengthrange available in all actuators; (2) copy it from the
limits of the joint or tendon to which the actuator is attached; (3) compute it automatically, as explained in the
rest of this section. There are many options here, controlled with the XML element
:ref:`lengthrange <compiler-lengthrange>`.

Automatic computation of actuator length ranges is done at compile time, and the results are stored in
mjModel.actuator_lengthrange of the compiled model. If the model is then saved as MJB, or as XML with the values which
compilation made (:ref:`savecompiled<compiler-savecompiled>`), the computation does not need to be repeated at the next
load; saved as it is written, the model keeps the settings which compute the ranges, and computes them again. This is
important because the computation can slow down the model compiler with large musculo-skeletal models. Indeed we have
made the compiler multi-threaded just to speed up this operation (different actuators are processed in parallel in
different threads).

Automatic computation relies on modified physics simulation. For each actuator we apply force (negative when computing
the minimum, positive when computing the maximum) through the actuator's transmission, advance the simulation in a
damped regime avoiding instabilities, give it enough time to settle and record the result. This is related to gradient
descent with momentum, and indeed we have experimented with explicit gradient-based optimization, but the problem is
that it is not clear what objective we should be optimizing (given the mix of soft constraints). By using simulation,
we are essentially letting the physics tell us what to optimize. Keep in mind though that this is still an
optimization process, and as such it has parameters that may need to be adjusted. We provide conservative defaults
which should work with most models, but if they don't, use the attributes of
:ref:`lengthrange <compiler-lengthrange>` for fine-tuning.

It is important to keep in mind the geometry of the model when using this feature. The implicit assumption here is
that feasible actuator lengths are indeed limited. Furthermore we do not consider contacts as limiting factors (in
fact we disable contacts internally in this simulation, together with passive forces, gravity, friction loss and
actuator forces). This is because models with contacts can tangle up and produce many local minima. So the actuator
should be limited either because of joint or tendon limits defined in the model (which are enabled during this
simulation) or due to geometry. To illustrate the latter, consider a tendon with one end attached to the world and the
other end attached to an object spinning around a hinge joint attached to the world. In this case the minimum and
maximum length of the tendon are well-defined and depend on the size of the circle that the attachment point traces in
space, even though neither the joint nor the tendon have limits defined by the user. But if the actuator is attached
to the joint, or to a fixed tendon equal to the joint, then it is unlimited. The compiler will return an error in this
case, but it cannot tell if the error is due to lack of convergence or because the actuator length is unlimited. All
of this sounds overly complicated, and it is in the sense that we are considering all possible corner cases here. In
practice length ranges will almost always be used with muscle actuators attached to spatial tendons, and there will be
joint limits defined in the model, effectively limiting the lengths of the muscle actuators. If you get a convergence
error in such a model, the most likely explanation is that you forgot to include joint limits.

.. _CActivation:

Stateful actuators
^^^^^^^^^^^^^^^^^^

As described in the :ref:`Actuation model <geActuation>` section of the Computation chapter, MuJoCo supports actuators
with internal dynamics whose states are called "activations".

.. _CActRange:

Activation limits
'''''''''''''''''

One useful application of stateful actuators is the
"integrated-velocity" actuator, implemented by the :ref:`intvelocity<actuator-intvelocity>` shortcut. Different from the
:ref:`pure velocity<actuator-velocity>` actuators, which implement direct feedback on transmission target's velocity,
*integrated-velocity* actuators couple an *integrator* with a *position-feedback* actuator. In this case the semantics
of the activation state are "the setpoint of the position actuator", and the semantics of the control signal are "the
velocity of the setpoint of the position actuator". Note that in real robotic systems this integrated-velocity actuator
is the most common implementation of actuators with velocity semantics, rather than pure feedback on velocity which is
often quite unstable (both in real life and in simulation).

In the case of integrated-velocity actuators, it is often desirable to *clamp* the activation state, since otherwise the
position target would keep integrating beyond the joint limits, leading to loss of controllabillity. (On purely
rotational transmissions, the setpoint wraps on the circle and stays bounded without clamping; see
:ref:`gear<actuator-general-gear>`.) To see the effect of activation clamping, load the example model below:

.. collapse:: Example model with activation limits

   .. code-block:: xml

      <mujoco>
      <default>
         <joint axis="0 0 1" limited="true" range="-90 90" damping="0.3"/>
         <geom size=".1 .1 .1" type="box"/>
      </default>

      <worldbody>
         <body>
            <joint name="joint1"/>
            <geom/>
         </body>
         <body pos=".3 0 0">
            <joint name="joint2"/>
            <geom/>
         </body>
      </worldbody>

      <actuator>
         <intvelocity name="unclamped" joint="joint1"/>
         <intvelocity name="clamped" joint="joint2" actrange="-1.57 1.57"/>
      </actuator>
      </mujoco>

Note that the :at:`actrange` attribute is always specified in native units (radians), even though the joint range
can be either in degrees (the default) or radians, depending on the :ref:`compiler/angle <compiler>` attribute.

.. _CMuscle:

Muscles
'''''''

We provide a set of tools for modeling biological muscles. Users who want to add muscles with minimum
effort can do so with a single line of XML in the actuator section:

.. code-block:: xml

   <actuator>
       <muscle name="mymuscle" tendon="mytendon">
   </actuator>

Biological muscles look very different from each other, yet behave in remarkably similar ways once certain scaling is
applied. Our default settings apply such scaling, which is why one can obtain a reasonable muscle model without
adjusting any parameters. Constructing a more detailed model will of course require parameter adjustment, as explained
in this section.

Keep in mind that even though the muscle model is quite elaborate, it is still a type of MuJoCo actuator and obeys the
same conventions as all other actuators. A muscle can be defined using :ref:`general <actuator-general>`, but
the shortcut :ref:`muscle <actuator-muscle>` is more convenient. As with all other actuators, the force
production mechanism and the transmission are defined independently. Nevertheless, muscles only make (bio)physical
sense when attached to tendon or joint transmissions. For concreteness we will assume a tendon transmission here.

First we discuss length and length scaling. The range of feasible lengths of the transmission (i.e., MuJoCo tendon) will
play an important role; see :ref:`Length range <CLengthRange>` section above. In biomechanics, a muscle and a tendon are
attached in series and form a muscle-tendon actuator. Our convention is somewhat different: in MuJoCo the entity that
has spatial properties (in particular length and velocity) is the tendon, while the muscle is an abstract force-
generating mechanism that pulls on the tendon. Thus the tendon length in MuJoCo corresponds to the muscle+tendon length
in biomechanics. We assume that the biological tendon is inelastic, with constant length :math:`L_T`, while the
biological muscle length :math:`L_M` varies over time. The MuJoCo tendon length is the sum of the biological muscle and
tendon lengths:

.. math::
   \texttt{actuator\_length} = L_T + L_M

Another important constant is the optimal resting length of the muscle, denoted :math:`L_0`. It equals the length
:math:`L_M` at which the muscle generates maximum active force at zero velocity. We do not ask the user to specify
:math:`L_0` and :math:`L_T` directly, because it is difficult to know their numeric values given the spatial complexity
of the tendon routing and wrapping. Instead we compute :math:`L_0` and :math:`L_T` automatically as follows. The length
range computation described above already provided the operating range for :math:`L_T+L_M`. In addition, we ask the user
to specify the operating range for the muscle length :math:`L_M` scaled by the (still unknown) constant :math:`L_0`.
This is done with the attribute range; the default scaled range is :math:`(0.75, 1.05)`. Now we can compute the two
constants, using the fact that the actual and scaled ranges have to map to each other:

.. math::
   \begin{aligned}
   (\texttt{actuator\_lengthrange[0]} - L_T) / L_0 &= \texttt{range[0]} \\
   (\texttt{actuator\_lengthrange[1]} - L_T) / L_0 &= \texttt{range[1]} \\
   \end{aligned}

At runtime, we compute the scaled muscle length and velocity as:

.. math::
   \begin{aligned}
   L &= (\texttt{actuator\_length} - L_T) / L_0 \\
   V &= \texttt{actuator\_velocity} / L_0 \\
   \end{aligned}

The advantage of the scaled quantities is that all muscles behave similarly in that representation. The behavior is
captured by the Force-Length-Velocity (:math:`\text{\small FLV}`) function measured in many experimental papers. We
approximate this function as follows:

.. image:: images/modeling/musclemodel.png
   :width: 650px
   :align: center
   :class: only-light

.. image:: images/modeling/musclemodel_dark.png
   :width: 650px
   :align: center
   :class: only-dark

The function is in the form:

.. math::
   \text{\small FLV}(L, V, \texttt{act}) = F_L(L)\cdot F_V(V)\cdot \texttt{act} + F_P(L)

Comparing to the general form of a MuJoCo actuator, we see that :math:`F_L\cdot F_V` is the actuator gain and
:math:`F_P` is the actuator bias. :math:`F_L` is the active force as a function of length, while :math:`F_V` is the
active force as a function of velocity. They are multiplied to obtain the overall active force (note the scaling by act
which is the actuator activation). :math:`F_P` is the passive force which is always present regardless of activation.
The output of the :math:`\text{\small FLV}` function is the scaled muscle force. We multiply the scaled force by a
muscle-specific constant :math:`F_0` to obtain the actual force:

.. math::
   \texttt{actuator\_force} = -\text{\small FLV}(L, V, \texttt{act}) \cdot F_0

The negative sign is because positive muscle activation generates pulling force. The constant :math:`F_0` is the peak
active force at zero velocity. It is related to the muscle thickness (i.e., physiological cross-sectional area or PCSA).
If known, it can be set with the attribute force of element :ref:`muscle <actuator-muscle>`. If it is not known, we set
it to :math:`-1` which is the default. In that case we rely on the fact that larger muscles tend to act on joints that
move more weight. The attribute scale defines this relationship as:

.. math::
   F_0 = \text{scale} / \texttt{actuator\_acc0}

The quantity :math:`\texttt{actuator\_acc0}` is precomputed by the model compiler. It is the norm of the joint
acceleration caused by unit force acting on the actuator transmission. Intuitively, :math:`\text{scale}` determines how
strong the muscle is "on average" while its actual strength depends on the geometric and inertial properties of the
entire model.

Thus far we encountered three constants that define the properties of an individual muscle: :math:`L_T, L_0, F_0`. In
addition, the function :math:`\text{\small FLV}` itself has several parameters illustrated in the above figure:
:math:`l_\text{min}, l_\text{max}, v_\text{max}, f_\text{pmax}, f_\text{vmax}`. These are supposed to be the same for
all muscles, however different experimental papers suggest different shapes of the FLV function, thus users familiar
with that literature may want to adjust them. We provide the MATLAB function `FLV.m <_static/FLV.m>`__ which was used to
generate the above figure and shows how we compute the :math:`\text{\small FLV}` function.

Before embarking on a mission to design more accurate :math:`\text{\small FLV}` functions, consider the fact that the
operating range of the muscle has a bigger effect than the shape of the :math:`\text{\small FLV}` function, and in many
cases this parameter is unknown. Below is a graphical illustration:

.. image:: images/modeling/musclerange.png
   :width: 500px
   :align: center
   :class: only-light

.. image:: images/modeling/musclerange_dark.png
   :width: 500px
   :align: center
   :class: only-dark

This figure format is common in the biomechanics literature, showing the operating range of each muscle superimposed on
the normalized :math:`\text{FL}` curve (ignore the vertical displacement). Our default range is shown in black. The blue
curves are experimental data for two arm muscles. One can find muscles with small range, large range, range spanning the
ascending portion of the :math:`\text{FL}` curve, or the descending portion, or some of both. Now suppose you have a
model with 50 muscles. Do you believe that someone did careful experiments and measured the operating range for every
muscle in your model, taking into account all the joints that the muscle spans? If not, then it is better to think of
musculo-skeletal models as having the same general behavior as the biological system, while being different in various
details -- including details that are of great interest to some research community. For most muscle properties which
modelers consider constant and known, there is an experimental paper showing that they vary under some conditions. This
is not to discourage people from building accurate models, but rather to discourage people from believing too strongly
in their models.

Coming back to our muscle model, there is the muscle activation ``act``. This is the state of a first-order nonlinear
filter whose input is the control signal. The filter dynamics are:


.. math::
   \frac{\partial}{\partial t}\texttt{act} = \frac{\texttt{ctrl} - \texttt{act}}{\tau(\texttt{ctrl}, \texttt{act})}

Internally the control signal is clamped to [0, 1] even if the actuator does not have a control range specified. There
are two time constants specified with the attribute timeconst, namely :math:`\text{timeconst} = (\tau_\text{act},
\tau_\text{deact})` with defaults :math:`(0.01, 0.04)`. Following `Millard et al. (2013)
<https://doi.org/10.1115/1.4023390>`__, the effective time constant :math:`\tau` is then computed at runtime as:

.. math::
   \tau(\texttt{ctrl}, \texttt{act}) =
   \begin{cases}
      \tau_\text{act} \cdot (0.5 + 1.5\cdot\texttt{act}) & \texttt{ctrl}-\texttt{act} \gt 0 \\
      \tau_\text{deact} / (0.5 + 1.5\cdot\texttt{act}) & \texttt{ctrl} - \texttt{act} \leq 0
   \end{cases}

Since the above equation describes discontinuous switching, which can be undesirable when using derivative-based
optimization, we introduce the optional smoothing parameter :ref:`tausmooth<actuator-muscle-tausmooth>`. When greater
than 0, the switching is replaced by :ref:`mju_sigmoid`, which will smoothly interpolate between the two values within
the range :math:`(\texttt{ctrl}-\texttt{act}) \pm \text{tausmooth}/2`.

Now we summarize the attributes of element :ref:`muscle <actuator-muscle>` which users may want to adjust,
depending on their familiarity with the biomechanics literature and availability of detailed measurements with regard
to a particular model:

Defaults
   Use the built-in defaults everywhere. All you have to do is attach a muscle to a tendon, as shown at the beginning of
   this section. This yields a generic yet reasonable model.
scale
   If you do not know the strength of individual muscles but want to make all muscles stronger or weaker, adjust scale.
   This can be adjusted separately for each muscle, but it makes more sense to set it once in the
   :ref:`default <default>` element.
force
   If you know the peak active force :math:`F_0` of the individual muscles, enter it here. Many experimental papers
   contain this data.
range
   The operating range of the muscle in scaled lengths is also available in some papers. It is not clear how reliable
   such measurements are (given that muscles act on many joints) but they do exist. Note that the range differs
   substantially between muscles.
timeconst
   Muscles are composed of slow-twitch and fast-twitch fibers. The typical muscle is mixed, but some muscles have a
   higher proportion of one or the other fiber type, making them faster or slower. This can be modeled by adjusting the
   time constants. The vmax parameter of the :math:`\text{\small FLV}` function should also be adjusted accordingly.
tausmooth
   When positive, smooths the transition between activation and de-activation time-constants. While a single
   `motor unit <https://en.wikipedia.org/wiki/Motor_unit>`__ is either activating or de-activating, an entire muscle
   will have a mixture of many units, leading to a corresponding mixture of timescales.
lmin, lmax, vmax, fpmax, fvmax
   These are the parameters controlling the shape of the :math:`\text{\small FLV}` function. Advanced users can
   experiment with them; see MATLAB function `FLV.m <_static/FLV.m>`__. Similar to the scale setting, if you want to
   change the :math:`\text{\small FLV}` parameters for all muscles, do so in the :ref:`default <default>` element.
Custom model
   Instead of adjusting the parameters of our muscle model, users can implement a different model, by setting gaintype,
   biastype and dyntype of a :ref:`general <actuator-general>` actuator to "user" and providing callbacks at
   runtime. Or, leave some of these types set to "muscle" and use our model, while replacing the other components. Note
   that tendon geometry computations are still handled by the standard MuJoCo pipeline providing actuator_length,
   actuator_velocity and actuator_lengthrange as inputs to the user's muscle model. Custom callbacks could then simulate
   elastic tendons or any other detail we have chosen to omit.

**Relation to OpenSim**

The standard software used by researchers in biomechanics is OpenSim. We have designed our muscle model to be similar
to the OpenSim model where possible, while making simplifications which result in significantly faster and more stable
simulations. To help MuJoCo users convert OpenSim models, here we summarize the similarities and differences.

The activation dynamics model is identical to OpenSim, including the default time constants.

The :math:`\text{\small FLV}` function is not exactly the same, but both MuJoCo and OpenSim approximate the same
experimental data, so they are very close. For a description of the OpenSim model and summary of relevant experimental
data, see `Millard et al. (2013) <https://doi.org/10.1115/1.4023390>`__.

We assume inelastic tendons while OpenSim can model tendon elasticity. We decided not to do that here, because tendon
elasticity requires fast-equilibrium assumptions which in turn require various tweaks and are prone to simulation
instability. In practice tendons are quite stiff, and their effect can be captured approximately by stretching the
:math:`\text{FL}` curve corresponding to the inelastic case (`Zajac (1989)
<https://pubmed.ncbi.nlm.nih.gov/2676342/>`__). This can be done in MuJoCo by shortening the muscle operating range.

Pennation angle (i.e., the angle between the muscle and the line of force) is not modeled in MuJoCo and is assumed to
be 0. This effect can be approximated by scaling down the muscle force and also adjusting the operating range.

Tendon wrapping is also more limited in MuJoCo, see :ref:`Tendon wrapping<CWrap>`. We allow spheres and infinite
cylinders as wrapping objects; spheres must be separated by sites in the tendon path, while parallel cylinders with side
sites can form :ref:`wrapping chains<CWrapChain>` with lift-off. Side sites placed inside the sphere or cylinder can
replace torus wrapping objects used in OpenSim to keep the tendon path within a given area. Overall, tendon wrapping is
the most challenging part of converting an OpenSim model to a MuJoCo model, and requires some manual work. On the bright
side, there is a small number of high-quality OpenSim models in use, so once they are converted we are done.

.. _CWrap:

Tendon wrapping
~~~~~~~~~~~~~~~

A :ref:`spatial tendon<tendon-spatial>` is a minimum-length path which passes through a sequence of
:ref:`sites<spatial-site>` and wraps around :ref:`geoms<spatial-geom>` placed between them. A geom in the path is an
obstacle: if the straight segment between the sites before and after it does not intersect the geom, the tendon goes
straight; otherwise it follows the surface of the geom along the shortest path. We allow spheres and infinite cylinders
as wrapping objects. A sphere must have a site before and after it in the tendon path. Cylinders can also follow each
other with no sites between them, forming a :ref:`wrapping chain<CWrapChain>`. In both cases the geometry pipeline
computes the curved paths, lengths and moments analytically, with no iterative computations. For iterative cable
routing over arbitrary moving analytic or mesh surfaces, see the third-party `MuJoCable
<https://github.com/MuJoCable/mujoco-cable-dynamics>`__ plugin (`Zhang et al., 2026
<https://arxiv.org/abs/2609.09612>`__).

A :ref:`side site<spatial-geom-sidesite>` selects the side of the geom on which the tendon passes, which prevents the
path from snapping from one side to the other as the configuration changes. We also allow side sites to be placed inside
the sphere or cylinder, which causes an inside wrap: the tendon path is constrained to pass through the object instead
of going around it.

.. image:: images/modeling/tendonwraps.png
   :width: 450px
   :align: right

On the right we illustrate the four types of tendon wrapping which this gives, around and through a sphere (left) and a
cylinder (right).

.. container:: custom-clear

   .. raw:: html

      <div style="clear: both;"></div>

.. _CWrapChain:

Wrapping chains
^^^^^^^^^^^^^^^

A *wrapping chain* is a run of consecutive cylinder :ref:`geoms<spatial-geom>` in the path of a spatial tendon, with no
sites between them. The cylinders must have parallel axes and each needs a :ref:`side site<spatial-geom-sidesite>`
outside it in ``qpos0``; the bodies between them can only be connected by slide joints and by hinge joints parallel to
the axes, and cannot be mocap bodies, so that the cylinders stay in one plane. Each geom can appear only once in a
wrapping chain. The compiler checks these requirements. A wrapping chain models a tendon running over several idlers,
each of which the tendon touches or lifts off as the configuration changes.

.. code-block:: xml

   <geom name="idler1" type="cylinder" size=".15 .03" pos="1 0 0"/>
   <site name="side1" pos="1 .25 0"/>
   <site name="origin" pos=".2 .05 0"/>
   <body name="forearm" pos="1 0 0">
     <joint name="elbow" axis="0 0 1"/>
     <geom name="idler2" type="cylinder" size=".15 .03" pos=".45 0 0"/>
     <site name="side2" pos=".45 .25 0"/>
     <site name="insertion" pos=".9 -.1 0"/>
   </body>

   <tendon>
     <spatial>
       <site site="origin"/>
       <geom geom="idler1" sidesite="side1"/>
       <geom geom="idler2" sidesite="side2"/>
       <site site="insertion"/>
     </spatial>
   </tendon>

The tendon runs from the site before the idlers, the *origin*, to the site after them, the *insertion*. Each side site
selects the side of its idler that the tendon passes, and the tendon is the shortest path from the origin to the
insertion that passes every idler on that side. Precisely, it is the shortest path that is homotopic to the polyline
through the side sites (each projected onto its cylinder), in the plane of the idlers with the cylinders removed. The
figure below shows the flexor of the
`idler elbow <https://github.com/google-deepmind/mujoco/blob/main/model/tendon/idler_elbow.xml>`__ example at three
angles of the elbow (a-c), and the role of the side sites (d).

.. _CWrapChainFigure:

.. image:: images/modeling/tendon_wrap_chain_light.svg
   :width: 100%
   :align: center
   :class: only-light

.. image:: images/modeling/tendon_wrap_chain_dark.svg
   :width: 100%
   :align: center
   :class: only-dark

Where the path touches an idler, the tendon is wrapped on it (a). Where the straight segment between the nearest touched
elements on either side of an idler clears it on the side of its side site, the idler is lifted off (b), and when the
tendon touches no idler it is straight from the origin to the insertion (c). An idler lifts off, and touches down again,
where that straight segment is tangent to it, so the length of the tendon and its moment arm are continuous through
lift-off and touchdown. In (d) the flexor and the extensor of the example pass the same idlers on opposite sides, each
on the side of its own side sites. As for single geoms, the path is computed in closed form. See the
`idler elbow <https://github.com/google-deepmind/mujoco/blob/main/model/tendon/idler_elbow.xml>`__ and
`wrapping chain
<https://github.com/google-deepmind/mujoco/blob/main/test/engine/testdata/core_smooth/tendon_wrap_chain.xml>`__
examples.

The following limitations apply:

- Only cylinders can form a wrapping chain, and a side site inside a cylinder (an inside wrap) is not allowed in it. The
  compiler checks the side sites in ``qpos0`` only; a side site that later moves into its cylinder is not an error, and
  the tendon passes the side of the cylinder that the side site is on. A :ref:`spool<CSpool>` can only be the first geom
  of a wrapping chain.
- An idler that contains the origin or the insertion, or that lies inside another idler, is skipped. When this starts,
  for example when the insertion moves into an idler, the length of the tendon jumps.
- The origin and the insertion need not lie in the plane of the idlers: an offset along the axes unrolls the whole
  wrapping chain into a helix of constant pitch, as for a single cylinder.
- The tendon passes the idlers in the order in which they are listed. Place the idlers in that order along the path,
  and keep the polyline through the side sites clear of the other idlers; otherwise the tendon can wind around an idler
  once more or less than intended.
- A side site also determines how the tendon passes the neighbors of its idler. If the projection of a side site onto
  its idler moves relative to a neighboring idler and crosses the ray from that idler's center opposite the projection
  of the idler's own side site, the tendon jumps to the other side of the neighbor, with a jump in length. In the
  example this happens beyond 100°, and the range of the elbow, ±80°, keeps a margin from it. A model should not start
  at such a crossing, where the side is ambiguous; the compiler warns when a side site is within 0.001 rad of it in the
  initial configuration.
- Cylinders that overlap while the tendon passes them on opposite sides pinch the tendon at a single point. While
  pinched, the moment arm differs from the derivative of the length by an amount proportional to the overlap, and
  :ref:`mj_rnePostConstraint` (``cfrc_ext``, ``cfrc_int``, and force/torque sensors) omits the zero-length bridge
  segment between pinched cylinders on different bodies. Keep idlers that the tendon passes on opposite sides from
  overlapping, for example with joint limits.
- Like other geoms in a tendon path, a wrapping chain cannot be combined with tendon
  :ref:`armature<tendon-spatial-armature>`.

.. _CSpool:

Spools
^^^^^^

The wraps described above follow the shortest path around the geom, which covers less than one turn. The drum of a winch
or of a capstan drive holds many turns, and how many depends on the history of the motion. Such a drum is modeled as a
*spool*: a cylinder :ref:`geom<spatial-geom>` on a body with a hinge joint, which is in the tendon path with the
:ref:`turns<spatial-geom-turns>` attribute. The tendon is anchored to the cylinder, and the angle of the hinge
determines how many turns are wound on it.

.. code-block:: xml

   <body name="drum">
     <joint name="drum" axis="0 1 0"/>
     <geom name="drum" type="cylinder" size=".04 .03" zaxis="0 1 0"/>
     <site name="anchor" pos="0 0 .04"/>
   </body>

   <tendon>
     <spatial>
       <site site="anchor"/>
       <geom geom="drum" turns="5"/>
       <site site="fairlead"/>
       <site site="hook"/>
     </spatial>
   </tendon>

The tendon is anchored to the drum at the site before the geom, the *anchor*, which is in the body of the drum. From
there it follows the surface around the cylinder and leaves it toward the element after the geom, which is either a
site, the *fairlead*, or the first idler of a :ref:`wrapping chain<CWrapChain>`. The fairlead is any site that the hinge
does not move, on a fixed or a moving body, and the tendon leaves the drum along the tangent to it. The point that the
turns are counted around, the *reference*, is the fairlead, or the center of the first idler listed. The figure below
shows one drum seen along its hinge axis, with the fairlead fixed, at three angles of the hinge (a-c), and a fairlead
displaced along the axis (d).

.. _CSpoolFigure:

.. image:: images/modeling/tendon_spool_light.svg
   :width: 100%
   :align: center
   :class: only-light

.. image:: images/modeling/tendon_spool_dark.svg
   :width: 100%
   :align: center
   :class: only-dark

A spool requires a hinge joint: the last joint of the drum's body must be a hinge, parallel to the axis of the cylinder.
The number of turns is not a state variable. The :at:`turns` attribute gives it for the reference configuration of the
model, ``qpos0``, and in any other configuration it follows from how far the hinge has rotated from its reference angle.
In ``qpos0`` the tendon takes the path with the number of turns nearest to :at:`turns` that the anchor and the
reference allow. :ref:`mj_setConst` computes this path again, with the number of turns nearest to the previous one, so
after the anchor, the reference or the drum are moved in :ref:`mjModel`, calling it keeps the number of turns, provided
the edit moves the anchor relative to the reference by less than half a turn around the axis; a larger move in one step
shifts the count by one turn. The turns are stored in the sense of the hinge, so reversing the axis of the cylinder
keeps them, while reversing the axis of the hinge reverses their sense, as recompiling with the same :at:`turns` would.

While the tendon is wound (a), its length changes by the radius of the cylinder times the angle of the hinge, as it
would with a :ref:`fixed tendon<tendon-fixed>` on the hinge. In (a) the hinge axis points toward the viewer and the
turns are positive: positive rotation of the hinge winds the tendon on. Tendon tension pulls the drum at the point
where the tendon leaves it, so the hinge receives the tension times the radius :math:`r` as a torque, and the bearing
of the drum carries the pull. Unlike with a fixed tendon, the tendon can run out. When all of it is paid out, it goes
straight from the anchor to the fairlead (b), and if the drum keeps turning it winds up the other way (c). The length
of the tendon and its moment arm are continuous through this transition.

When the drum is followed by idlers, the idlers end at the next site, the *end site*, and the drum is the first cylinder
of the wrapping chain:

.. code-block:: xml

   <spatial>
     <site site="anchor"/>
     <geom geom="drum" turns="5"/>
     <geom geom="idler" sidesite="side"/>
     <site site="hook"/>
   </spatial>

While the tendon is wound, it leaves the drum along the common tangent to the first idler it touches, or to the end
site if it touches none, and the idlers take the path that a wrapping chain would take from there. The turns are
counted around the center of the first idler listed, touched or not (a in the figure below). An idler lifts off and
touches down again with continuous length and moment arm (b). When all of the tendon is paid out, the wrapping chain
starts at the anchor instead, as at the origin of an ordinary one (c), and the length and moment arm are continuous
through this transition. The side of each idler is decided along the polyline through the side sites from the center
of the drum, also when the tendon is paid out. The rules of wrapping chains apply to the drum: its axis is parallel to
the axes of the idlers, and the joints between the drum and the idlers are hinges parallel to the axes or slides. The
idlers and the end site must be in bodies that the hinge does not move. See the
`winch <https://github.com/google-deepmind/mujoco/tree/main/model/tendon>`__ and
`spool <https://github.com/google-deepmind/mujoco/blob/main/test/engine/testdata/core_smooth/tendon_wrap_spool.xml>`__
examples.

.. _CSpoolIdlerFigure:

.. image:: images/modeling/tendon_spool_idler_light.svg
   :width: 100%
   :align: center
   :class: only-light

.. image:: images/modeling/tendon_spool_idler_dark.svg
   :width: 100%
   :align: center
   :class: only-dark

The following limitations apply:

- The hinge angle is the only memory of the number of turns. The angle around the cylinder axis between the reference
  and its position in ``qpos0``, measured in the frame of the hinge's parent (so any parallel joints upstream of the
  hinge count against it), must stay below half a turn: the reference must not cross the ray opposite to its position
  in ``qpos0``, dashed in (b) of the :ref:`first figure<CSpoolFigure>`. If it goes further around the drum, the tendon
  length jumps by one turn. With idlers, the point where the tendon leaves the drum must also stay within half a turn of
  the reference, around the drum axis. For the same reason the hinge angle must not be wrapped: adding :math:`2\pi` to
  it adds one turn.
- The anchor cannot lie on the axis of the cylinder. An anchor inside the cylinder is treated as on its surface: it
  is projected radially onto the surface while the tendon is wound, and the tendon runs from the anchor to that
  projection; when the tendon is paid out, it runs straight from the anchor, so the length jumps at payout.
- The fairlead must stay outside the infinite cylinder of the drum: if it is closer to the cylinder axis than the
  radius (even beyond the axial ends of the geom), in ``qpos0`` or later, the wrap is skipped and the tendon runs
  straight from the anchor to the fairlead. With idlers, the drum wrap is skipped the same way once every idler is
  lifted off and the end site is inside the infinite cylinder of the drum.
- With idlers, an idler that contains the anchor of a paid out tendon is skipped, as for the origin of a wrapping
  chain, so the length jumps when the anchor sweeps into an idler. It also jumps at payout if an anchor outside the
  drum is shadowed by an idler as seen from the center of the drum, that is, if the segment from the center to the
  anchor crosses an idler.
- If the fairlead is in the plane of the anchor, perpendicular to the axis of the cylinder, all turns lie on one circle.
  If it is displaced along the axis (d), the turns form a helix between the anchor and the point where the tendon leaves
  the cylinder, as with other :ref:`cylinder wraps<spatial-geom>`. The helix is the shortest path, so the axial offset
  is spread evenly over the turns: their pitch changes as the tendon is paid out, and they can run past the end of the
  geom, since the cylinder has no ends for the purpose of wrapping. There is no level winding as on a real drum.
- All turns are on the surface of the cylinder: the tendon has no thickness and the turns do not stack.
- Like other geoms in a tendon path, a spool cannot be combined with tendon
  :ref:`armature<tendon-spatial-armature>`.

.. _CCapstan:

Capstan friction
^^^^^^^^^^^^^^^^

.. youtube:: bOz-b5bSbcM
   :align: right
   :width: 40%

A rope wound around a post holds a heavy load with a small pull, because the friction at the post grows with the
tension of the rope. *Capstan friction* models this for a :ref:`spatial tendon<tendon-spatial>` at an interior
:ref:`site<spatial-site>` or at a wrapped :ref:`geom<spatial-geom>`. At such a
*frictional bend*, the tensions :math:`T_{\text{before}}` and :math:`T_{\text{after}}` of the tendon on its two sides
can differ, within the bound of the `Euler–Eytelwein law <https://en.wikipedia.org/wiki/Capstan_equation>`__,
also known as the capstan equation:

.. math::

   e^{-\mu\theta} \le \frac{T_{\text{after}}}{T_{\text{before}}} \le e^{\mu\theta},

where :math:`\mu` is the friction coefficient and :math:`\theta` is the angle through which the tendon turns at the
bend. Within the bound the bend holds; at the bound the tendon slides through it. Unlike
:ref:`frictionloss<tendon-spatial-frictionloss>`, which is independent of the tension, capstan friction is proportional
to it.

MuJoCo's segment-wise capstan friction was inspired by `MuJoCable
<https://github.com/MuJoCable/mujoco-cable-dynamics>`__ (`Zhang et al., 2026
<https://arxiv.org/abs/2609.09612>`__) [1]_, which propagates tension directionally in a stateful plugin. Unlike
MuJoCable, MuJoCo enforces the capstan bounds through a stateless coupled constraint block so it integrates with the
constraint solver (including stiction) and GPU backends.

The :at:`capstan` attribute of an interior :ref:`site<spatial-site-capstan>` or of a wrapping
:ref:`geom<spatial-geom-capstan>` (sphere, cylinder, or wrapping-chain idler) sets :math:`\mu` and makes that element a
frictional bend:

.. code-block:: xml

   <tendon>
     <spatial name="cable" springlength="0 0.5" stiffness="1e4" damping="10" tensionref="mean">
       <site site="origin"/>
       <geom geom="cylinder" sidesite="cyl_side" capstan="0.4"/>
       <site site="mid" capstan="0.5"/>
       <site site="insertion"/>
     </spatial>
   </tendon>

The video shows the capstan `example models <https://github.com/google-deepmind/mujoco/tree/main/model/tendon>`__. In
the `capstan_wrap <https://github.com/google-deepmind/mujoco/blob/main/model/tendon/capstan_wrap.xml>`__ example model,
a 1 kg counterweight holds a 3 kg load over a fixed post as long as the tendon wraps the post by more than
:math:`\ln(3)/\mu`. The figure below shows a frictional site (a) and a wrapped cylinder (b), which turns with the
tendon if it is on a hinge. Panel (c) shows a tendon with two frictional bends and the tensions :math:`T_0, T_1, T_2`
on either side of them.

.. _CCapstanFigure:

.. image:: images/modeling/tendon_capstan_light.svg
   :width: 100%
   :align: center
   :class: only-light

.. image:: images/modeling/tendon_capstan_dark.svg
   :width: 100%
   :align: center
   :class: only-dark

The angle :math:`\theta` is the total turn of the tendon direction at the bend, computed from the current
configuration:

- **Site:** the angle between the directions of the tendon into and out of the site, :math:`\theta \in [0, \pi]`.
- **Sphere:** the angle of the wrapped arc, :math:`\theta = s / r`, where :math:`s` is the length of the arc and
  :math:`r` is the radius of the sphere.
- **Cylinder and wrapping-chain idler:** :math:`\theta = \Delta\phi \cos\gamma`, where :math:`\Delta\phi` is the angle
  of the arc around the axis of the cylinder and :math:`\gamma` is the pitch angle of the helix.
- **Inside wrap** (side site inside a sphere or cylinder): the angle between the directions of the tendon into and out
  of the geom, as for a site.
- **No contact:** while the tendon does not wrap the geom, or lifts off an idler of a wrapping chain,
  :math:`\theta = 0` and the bend has no friction.

The tension is constant between frictional bends and changes only at them, so a tendon with :math:`n` frictional bends
has :math:`n+1` tensions, as in panel (c). The scalar force of the tendon sets a reference tension, and friction
determines the tensions around it. The :ref:`tensionref<tendon-spatial-tensionref>` attribute selects the reference:

- ``mean`` (default): the average tension over the length of the tendon, with each frictional wrapped arc counted half
  on either side and turns wound on a :ref:`spool<CSpool>` not counted. It is unchanged when the path is reversed.
- ``first``: the tension at the start of the path.
- ``last``: the tension at the end of the path.

With ``first``, for example, the force of the tendon acts at the start of the path, and the friction at each bend
changes the tension that reaches the end. Choose ``first`` or ``last`` when the spring or actuator of the tendon stands
for one at that end of the path, such as a motor pulling a cable.

A tendon with capstan friction that has the default :ref:`rgba<tendon-spatial-rgba>` and no material is drawn orange
where its tension is above the reference tension and blue where it is below.

Capstan friction adds no state. The tension it acts on comes from the spring, damper, and actuators of the tendon, so a
tendon without these has no capstan friction. Forces from :ref:`frictionloss<tendon-spatial-frictionloss>`, length
limits, equality constraints, and armature do not contribute to this tension.

Friction acts on the motion of the tendon relative to the surface of the bend. A wrapped geom on a hinge turns with the
tendon as long as the torque needed to turn it stays within the capstan bound; beyond it the tendon slides over the
geom. Without :at:`capstan` the tendon applies no friction torque to the geom, so a geom that should turn with the
tendon, or drive it, needs a positive :at:`capstan`.

The coefficient ``m->wrap_capstan`` can be changed at run time on any element that accepts :at:`capstan`, including
setting it to 0 to remove the friction at that bend. The number of frictional bends of each tendon,
``m->tendon_capnum``, is fixed at compile time (see limitations below). The
:ref:`frictionloss<option-flag-frictionloss>` disable flag also disables capstan friction.

Like contact friction and :ref:`frictionloss<tendon-spatial-frictionloss>`, capstan friction is a soft constraint, with
impedance given by :ref:`solreffriction<tendon-spatial-solreffriction>` and
:ref:`solimpfriction<tendon-spatial-solimpfriction>`. Under MuJoCo's :ref:`soft constraint model<Constraint>`, a holding
bend *creeps* at a speed proportional to the friction force it holds, as described below. :ref:`NoSlip<soNoSlip>`
removes such creep, but its default dual mode does not apply to capstan friction: set
:ref:`noslip_iterations<option-noslip_iterations>` together with the :ref:`primalnoslip<option-flag-primalnoslip>` flag
(Newton and CG solvers, in C and MuJoCo Warp). A single bend needs a few passes, while a tendon with several bends and a
large total :math:`\sum\mu\theta` can need tens of passes.

The bends of a tendon are coupled: while one bend slides, the other bends of the tendon slip as well, even within their
bounds. Setting :at:`tensionref` to the end of the path next to the sliding bends avoids this when they all lie on one
side of the holding bends; :ref:`primalnoslip<option-flag-primalnoslip>` does not remove it.

Unless the primal :ref:`NoSlip<soNoSlip>` is active, a holding bend creeps at the speed
:math:`v = \tau_{\text{creep}}\,a`, where :math:`a` is the acceleration at which the bend would slip without friction
(the friction force it holds times the inverse inertia of the slip motion), and

.. math::

   \tau_{\text{creep}} = \frac{1 - d_0}{d_0}\,\frac{d_1 \tau}{2}

is the creep time constant, with time constant :math:`\tau` from :ref:`solreffriction<tendon-spatial-solreffriction>`
and impedance values :math:`d_0, d_1` from :ref:`solimpfriction<tendon-spatial-solimpfriction>`. On serial chains, the
solver's diagonal estimate of the inverse inertia, computed in ``qpos0``, can differ from the true value and changes the
creep by the same ratio. A bend holds friction forces up to :math:`(e^{\mu\theta} - 1)\,T`, where :math:`T` is the
smaller of its two tensions, so :math:`a` can exceed gravity many times over when a small tension holds a heavy load
across a large :math:`\sum\mu\theta`. Moving :at:`solimpfriction` toward 1 and shortening :math:`\tau` reduce the creep,
as the table shows. Unless :ref:`refsafe<option-flag-refsafe>` is disabled, integrators other than ``discrete`` clamp
:math:`\tau` to at least :math:`2h`, where :math:`h` is the timestep. The ``discrete`` integrator bounds
:math:`\tau_{\text{creep}}` from below at about :math:`10^{-4} h`.

.. list-table::
   :header-rows: 1

   * - :at:`solreffriction`
     - :at:`solimpfriction`
     - Creep time constant :math:`\tau_{\text{creep}}`
   * - ``0.02 1`` (default)
     - ``0.9 0.95`` (default)
     - 1.1 ms
   * - ``0.02 1``
     - ``0.999 0.999``
     - 10 µs
   * - ``0.004 1``
     - ``0.999 0.999``
     - 2 µs
   * - ``0.004 1``
     - ``0.9999 0.9999``
     - 0.2 µs

Tight impedance can make the tension at a sliding bend oscillate from step to step, because the friction bounds use the
tension at the start of the step and the damping and stiffness of the tendon, amplified by friction, act explicitly.
Oscillation is avoided if

.. math::

   h\,A\,e^{\sum\mu\theta}\,(b + h\,k) \le 1,

where :math:`b` and :math:`k` are the damping and stiffness of the tendon, the sum is over all frictional bends of the
tendon, and :math:`A` is the inverse inertia of the tendon length (:math:`1/m` for one moving body of mass :math:`m`,
or :math:`1/m_0 + 1/m_1` when both ends move). Beyond this bound, oscillation is most likely with ``Euler`` (less so
with ``implicitfast`` or ``discrete``), with :at:`tensionref` far from the moving load, and under ``mean`` with
unequal lengths between the bends. ``mean`` with similar lengths between the bends is the most robust, and taut cables
(``springlength="0 L"``) and undamped springs are rarely affected. If oscillation appears, reduce :math:`h` or
:math:`b`, or loosen the friction impedance.

The following limitations apply:

- :at:`capstan` cannot be set on path endpoints, fixed tendons, or :ref:`spool<spatial-geom-turns>` drums; idlers of a
  wrapping chain after a spool can have it.
- A tendon can have at most 8 frictional bends, counting sites and geoms together.
- A tendon with capstan friction cannot contain a :ref:`pulley<spatial-pulley>`.
- The tendon needs nonzero :ref:`stiffness<tendon-spatial-stiffness>` or a tendon actuator to provide the tension
  that sets the bounds; a tendon held taut only by a length :ref:`limit<tendon-spatial-limited>` is rejected at compile
  time.
- Setting ``m->tendon_stiffness`` to 0 at run time removes the spring from that tension, and on a cable
  (``springlength="0 L"``) the damper as well.
- At run time only the first ``m->tendon_capnum`` bends with positive ``m->wrap_capstan`` in path order have friction,
  so making a bend compiled with ``capstan="0"`` frictional can take friction away from a bend further along the path;
  compile such a bend with a small positive :at:`capstan` instead, and set it to 0 after loading to start frictionless.
- The default dual :ref:`NoSlip<soNoSlip>` does not apply to capstan friction, and MuJoCo Warp rejects it on models with
  capstan friction; use :ref:`primalnoslip<option-flag-primalnoslip>` instead.
- To prevent overflow, :math:`\mu\theta` is clamped at 36 in double precision and at 16 in single precision, MuJoCo
  Warp, and single-precision MJX-JAX, which caps the tension ratio across a bend.

.. [1] Yi Zhang, Qi Shao, Yicong Lin, Muyuan Ma, Tao Sun, and Yue Xie, "MuJoCable: Reduced-Order Surface-Routed Cable
       Transmission for Tendon-Driven Robots," `arXiv:2609.09612 <https://arxiv.org/abs/2609.09612>`__, 2026.

.. _CSensor:

Sensors
~~~~~~~

MuJoCo can simulate a wide variety of sensors as described in the :ref:`sensor <sensor>` element below.
User sensor types can also be defined, and are evaluated by the callback
:ref:`mjcb_sensor`. Sensors do not affect the simulation. Instead their outputs are
copied in the array mjData.sensordata and are available for user processing.

Here we describe the XML attributes common to all sensor types, so as to avoid repetition later.

.. _sensor-name:

:at:`name`: :at-val:`string, optional`
   Name of the sensor.

.. _sensor-noise:

:at:`noise`: :at-val:`real, "0"`
   The standard deviation of the noise model of this sensor. This attribute does not affect the simulation; it serves as
   a convenient location for storing standard deviation information for later use.

.. _sensor-cutoff:

:at:`cutoff`: :at-val:`real, "0"`
   When this value is positive, it limits the absolute value of the sensor output. It is also used to normalize the
   sensor data plots in :ref:`simulate.cc <saSimulate>`. Note that :at:`cutoff` has a different meaning for
   :ref:`collision sensors<collision-sensors>`.

.. _sensor-nsample:

:at:`nsample`: :at-val:`int, "0"`
   If :at-val:`nsample` is greater than 0, creates a time-indexed ring buffer with :at:`nsample` slots of sensor data.
   During state advancement, the current sensor data is appended to the buffer with timestamp ``time``, and the oldest
   sample is removed. Values in the history buffer can be read via :ref:`mj_readSensor`. A positive :at-val:`nsample`
   is required for both :ref:`delay<sensor-delay>` and :ref:`interval<sensor-interval>` features.

   See :ref:`Delays<CDelay>` for details.

.. _sensor-interp:

:at:`interp`: :at-val:`[zoh, linear, cubic], "zoh"`
   The interpolation method used when reading from the history buffer. Corresponds to the ``interp`` argument in
   :ref:`mj_readSensor`.

   - ``zoh``: Zero-order hold (piecewise constant).
   - ``linear``: Piecewise linear interpolation.
   - ``cubic``: Cubic spline interpolation (Catmull-Rom).

   The :at:`interp` value is for advanced use-cases, see :ref:`Delays<CDelay>` for details.

.. _sensor-delay:

:at:`delay`: :at-val:`real, "0"`
   If greater than 0, sensor values in ``mjData.sensordata`` are read from the history buffer at ``time - delay`` rather
   than computed directly. Requires positive :ref:`nsample<sensor-nsample>`, cannot be negative.

   In the most common case, ``delay = nsample * timestep``, see :ref:`Delays<CDelay>` for details.

.. _sensor-interval:

:at:`interval`: :at-val:`real, "0 0"`
   This attribute controls how often sensor values are recomputed. It is useful for modeling sensors that have a larger
   sampling period than the simulation timestep. Requires a history buffer (:ref:`nsample <sensor-nsample>` > 0).

   This attribute is defined by two real-valued numbers, both in units of time, called :at:`interval` =
   ":at-val:`period` :at-val:`phase`". It is possible to only specify the :at-val:`period`, in which case the
   :at-val:`phase` is assumed to be 0.

   The :at-val:`period` specifies the interval period between recomputations. The default value of 0 has the special
   meaning "every simulation timestep". Note that the period is not required to be an integer multiple of the timestep.
   For example, if the simulation timestep is 1.0, and :at-val:`period` is 2.5, the sensor will be computed at times
   0.0, 3.0, 5.0, 8.0, 10.0, 13.0, ... with the actual interval alternating between 2 and 3 timesteps. :at-val:`period`
   cannot be negative. Note that only ``period > timestep`` values make sense; values smaller than or equal to the
   timestep will not lead to an error but merely cause the sensor to be recomputed at every timestep.

   The :at-val:`phase` only takes effect during history buffer initialization in :ref:`mj_resetData`. It specifies the
   last time that the sensor was computed "before the simulation started" in continuous time (i.e., disregarding the
   quantization of timesteps). It is useful for precisely controlling the *relative phase* of sensor computation and
   simulation time, when interval is used. The default value of 0 has the special meaning ":at-val:`-period`", i.e.
   specifying that the sensor should be computed at the first timestep of the simulation. Continuing our example from
   earlier, if the timestep is 1.0 and interval is ":at-val:`2.5 -1.5`", the sensor will be computed at times 1.0, 4.0,
   6.0, 9.0, 11.0, 14.0, etc. :at-val:`phase` must be in the range :math:`(-\text{period}, 0]`.

:at:`user`: :at-val:`real(nuser_sensor), "0 0 ..."`
   See :ref:`User parameters <CUser>`.

.. _CDelay:

Delays
~~~~~~

Both actuators and sensors support time delays via a ring buffer that stores timestamped samples. When the integer
attribute :at:`nsample` (:ref:`actuators<actuator-general-nsample>`, :ref:`sensors<sensor-nsample>`) is positive, a
buffer with :at:`nsample` slots is included in the :ref:`physics state<siPhysicsState>` component ``mjData.history``
and the samples and current timestamps are written into the buffer upon state advancement.

If additionally the real-valued :at:`delay` attribute (:ref:`actuators<actuator-general-delay>`,
:ref:`sensors<sensor-delay>`) is positive, then during the forward dynamics the control or sensor values are read from
the history buffer (instead of being read from ``ctrl`` or recomputed, respectively). Positive :at:`delay` requires
positive :at:`nsample`.

Note that since reading happens before writing, the minimum positive delay is effectively one timestep, despite
:at:`delay` being real-valued.

Delayed reading in the engine is triggered by positive :at:`delay`, and performed by the API functions
:ref:`mj_readCtrl` and :ref:`mj_readSensor`, which read from the buffer at ``time - delay``, effectively implementing
the requested delay. These functions take ``time`` as an argument and can be used whenever :at:`nsample` is positive,
allowing the user to inspect the contents of the history buffer at any time, including in a "history-only" mode
(:at:`nsample` > 0, :at:`delay` = 0), where past values are accessible via the API but the simulation is unaffected.

**Sensor Modes**

Sensors support both :ref:`delay<sensor-delay>` and :ref:`interval/period<sensor-interval>` attributes.
The combination determines behavior:

.. list-table::
   :header-rows: 1
   :widths: 10 10 80

   * - delay
     - period
     - Write / Read behavior
   * - = 0
     - = 0
     - History-only: computed every step, written to ``sensordata``, pushed into history buffer
   * - > 0
     - = 0
     - Delayed: computed every step, ``sensordata`` contains delayed reading (read from buffer)
   * - = 0
     - > 0
     - Periodic: computed on period, ``sensordata`` contains last computed value (no delay)
   * - > 0
     - > 0
     - Periodic + Delayed: computed on period, ``sensordata`` contains delayed reading (read from buffer)

**Initialization**

History buffers are initialized by :ref:`mj_resetData` as follows:

- **Values**: Always initialized to zero. For custom initialization after reset, call :ref:`mj_initCtrlHistory`
  and :ref:`mj_initSensorHistory`.

- **Actuator timestamps**: ``[..., -2*dt, -dt]``.

- **Sensor timestamps** without :ref:`interval<sensor-interval>`: ``[..., -2*dt, -dt]``.

- **Sensor timestamps** with :ref:`interval<sensor-interval>`: Samples are spaced at ``period`` intervals rather than
  ``dt``. The continuous-time timestamps ``[..., phase-2*period, phase-period, phase]`` are rounded up to the nearest
  multiple of ``dt``, since that is when samples could have been computed. If ``phase = 0`` (the default), it is
  interpreted as ``-period``, meaning the first sample will be computed at ``t = 0``.

History buffers require a positive :ref:`timestep<option-timestep>`; models which violate this are rejected by the
compiler. If the timestep is subsequently set to a non-positive value, :ref:`mj_resetData` issues a warning and the
behavior of history buffers is undefined.

**Causality and interpolation**

The most common positive delay value is ``delay = timestep * nsample``, which implements a simple
history buffer, with no causality issues.

.. warning::

   If ``delay > timestep * nsample``, then data will be read before the earliest buffer bound, resulting in non-causal
   extrapolation: using a value from before it was actually recorded. This scenario will not lead to a runtime error,
   so it is up to the user to avoid it.

Setting ``delay < timestep * nsample`` is not problematic and can be useful for :ref:`system identification <PySysid>`
and stochastic delays. In these use cases, one should choose a maximum possible ``delay_max`` and set
``nsample = ceil(delay_max / timestep)``. Then at run-time or sysID-time, the :ref:`mjModel` fields ``actuator_delay``
or ``sensor_delay`` can be safely modified, so long as ``delay_max`` is not exceeded.

.. image:: images/modeling/delay_buffer_light.svg
   :width: 50%
   :align: right
   :class: only-light

.. image:: images/modeling/delay_buffer_dark.svg
   :width: 50%
   :align: right
   :class: only-dark

These two use cases are the reason for including the :at:`interp` attribute (:ref:`actuators<actuator-general-interp>`,
:ref:`sensors<sensor-interp>`). While real-world exogenous delays are generally a zero-order-hold phenomenon, this
implies discontinuity: a small change in the delay has no effect, until the timestep threshold is crossed. For example
with ``dt = 0.1`` and ``nsample = 2``, there is no functional difference between ``delay = 0.2`` and ``delay = 0.101``
(both read from the oldest sample), but stepping from ``delay = 0.101`` to ``delay = 0.1`` crosses a threshold and
changes behavior. By allowing higher order interpolation, the effect of delays becomes continuous (``interp = linear``)
and differentiable (``interp = cubic``).

Note that interpolation does not makes sense for some types of sensors, for example sensors that report integer values
(e.g. :ref:`insidesite<sensor-insidesite>`).

.. _CCamera:

Cameras
~~~~~~~

Besides the default, user-controllable, free camera, "fixed" cameras can be attached to the kinematic tree.

Extrinsics
   By default, camera frames are attached to the containing body. The optional :ref:`mode<body-camera-mode>` and
   :ref:`target<body-camera-target>` attributes can be used to specify cameras that track (move with) or target (look
   at) a body or subtree. Cameras look towards the negative Z axis of the camera frame, while positive X and Y correspond to
   *right* and *up* in the image plane, respectively.

Projection
   Cameras use :ref:`perspective<body-camera-projection>` projection by default. Setting
   :ref:`projection<body-camera-projection>` to ``orthographic`` switches to an orthographic projection, where the
   :ref:`fovy<body-camera-fovy>` attribute is interpreted as the vertical extent in length units rather than degrees.

Intrinsics
   Camera intrinsics are specified using :ref:`ipd<body-camera-ipd>` (inter-pupilary distance, required for
   stereoscopic rendering and VR) and :ref:`fovy<body-camera-fovy>` (vertical field of view, in degrees).

   The above specification implies a perfect point camera with no aberrations. However when calibrating real cameras,
   two types of linear aberration can be expressed using standard rendering pipelines. The first is different focal
   lengths in the vertical and horizontal directions (axis-aligned astigmatism). The second is a non-centered principal
   point. These can be specified using the :ref:`focal<body-camera-focal>` and :ref:`principal<body-camera-principal>`
   attributes. When these calibration-related attributes are used, the physical
   :ref:`sensor size<body-camera-sensorsize>` and camera :ref:`resolution<body-camera-resolution>` must also be
   specified. In this case, the rendering frustum can be visualized.

.. _CDeformable:

Deformable objects
~~~~~~~~~~~~~~~~~~

In MuJoCo 3.0 we have introduced true deformable objects involving new model elements.
The :ref:`skin<deformable-skin>` described earlier was actually one such element, but it is merely used for
visualization. We now have a related element :ref:`flex<deformable-flex>` which generates contact forces, constraint
forces and passive forces as needed to model a wide range of deformable entities. Both skins and flexes are now defined
within a new grouping element in the XML called :ref:`deformable<deformable>`. A flex is a low-level element that
specifies everything needed at runtime, but is difficult to design at modeling time. To aid with modeling, we have
further introduced the element :ref:`flexcomp<body-flexcomp>` which automates the creation of the low-level flex.

A flex is a collection of MuJoCo bodies that are connected with massless stretchable elements. These elements can be
spheres (0D particle flex), capsules (1D flex), triangles (2D flex), or tetrahedra (3D flex). In all cases we allow a
radius, which makes the elements smooth and also volumetric in 0D, 1D and 2D. The primitive elements are illustrated
below:

.. image:: images/modeling/flexelem.png
   :width: 600px
   :align: center

Thus far these look like geoms. But the key difference is that they deform: as the bodies (vertices) move independently
of each other, the shape of the elements changes in real time. Collisions and contact forces are now generalized to
handle these deformable geometric elements. Note that when two such elements collide, the contact no longer involves
just two bodies, but can involve up to 8 bodies (if both elements are tetrahedra). Contact forces are computed as
before, given the contact frame and relevant quantities expressed in that frame. But then the contact force is
distributed among all interacting bodies. The notion of contact Jacobian is complicated because the contact point cannot
be considered fixed in any body frame. Instead we use a weighting scheme to "assign" each contact point to multiple
bodies. It is also possible to create a rigid flex, by assigning all vertices to the same body. This is a way to
re-purpose the new flex collision machinery to implement rigid non-convex mesh collisions (unlike mesh geoms which are
convexified for collision purposes).

**Deformation model**.

In order to preserve the shape of the flex (in a soft sense), we need to generate passive or constraint forces. Prior to
MuJoCo 3.0 this would involve a large number of tendons plus constraints on tendons and joints. This is still possible
here, but inefficient both in terms of modeling and in terms of simulation when the flex is large. Instead, the design
philosophy is to use a single set of parameters and provide two modeling choices: a new (soft) equality constraint type
that applies to all edges of a given flex, which permits large time steps, or a discretized continuum representation,
where each element is in a constant stress state, which is equivalent to piecewise linear finite elements and achieves
improved realism and accuracy. The edge-based model could be seen as a "lumped" stiffness model, where the correct
coupling of deformation modes (e.g. shear and volumetric) is averaged in a single quantity. The continuum model enables
instead to specify shear and volumetric stiffnesses separately using the `Poisson's ratio
<https://en.wikipedia.org/wiki/Poisson%27s_ratio>`__ of the material. For more details, see the `Saint Venant-Kirchhoff
<https://en.wikipedia.org/wiki/Hyperelastic_material#Saint_Venant%E2%80%93Kirchhoff_model>`__ hyperelastic model.

.. _CParticles:

**Particles**.

A 0D flex (``dim="0"`` on :ref:`flexcomp<body-flexcomp>` or :ref:`flex<deformable-flex>`) models an edgeless cloud of
spherical particles with positive :ref:`radius<body-flexcomp-radius>` (as in `pour.xml
<https://github.com/google-deepmind/mujoco/blob/main/model/flex/pour.xml>`__). Each unpinned particle is compiled as a
body with 3 translational slide joints (no rotational DOFs), and the total :ref:`mass<body-flexcomp-mass>` is split
evenly across particles. Because free particles do not rotate, torsional and rolling friction components
(``condim="4"`` / ``condim="6"``) have no rotational DOFs to couple into on particle-particle contacts; use
``condim="3"`` for sliding friction, or :ref:`replicate<replicate>` with free bodies when individual grain spin and
rolling resistance are important.

Unlike higher-dimensional flexes, 0D particles have no mesh adjacency, so self-collision honors both
:ref:`margin<flex-contact-margin>` and :ref:`gap<flex-contact-gap>` (matching cross-flex and geom contacts). Setting
:ref:`adhesion<flex-contact-adhesion>` (in :math:`\text{N/m}^2`) adds a per-particle contact adhesive force of
:math:`\text{adhesion} \cdot \pi r^2` (in N) through MuJoCo's translated friction cone (Mohr--Coulomb cohesion, matching
:ref:`geom/adhesion<body-geom-adhesion>` priority and summation rules, as in `sand_castle.xml
<https://github.com/google-deepmind/mujoco/blob/main/model/flex/sand_castle.xml>`__); in-gap adhesive pairs remain
active as normal-only (``condim="1"``) tensile bridges. Because bulk cohesive stress scales with :math:`\rho g H`
independently of grain radius :math:`r`, values around :math:`\rho g H` hold a cohesive mound of height :math:`H`.
``selfcollide="auto"`` uses an :math:`O(N)` uniform spatial hash for both self- and cross-flex 0D
collisions. Setting ``rigid="true"`` binds all particles to a single parent body as a rigid sphere-cloud collider.
Because 0D flexes have no edges or continua, interpolated :ref:`dof<body-flexcomp-dof>`,
:ref:`elasticity<flex-elasticity>`, :ref:`edge<flex-edge>` stiffness/damping/equality, ``yield``, ``pingrid`` /
``pingridrange``, ``<equality><flex>``, and non-identity ``element`` indices (``elem[i] != i``) are rejected at compile
time. For 0D flexes created via :el:`flexcomp`, :ref:`inertiabox<body-flexcomp-inertiabox>` defaults to ``radius``
unless explicitly specified, so MuJoCo's ambient medium fluid model (:ref:`option/density<option-density>`,
:ref:`option/viscosity<option-viscosity>`, :ref:`option/wind<option-wind>`) applies drag using the particle diameter
``2 * radius`` (matching Stokes drag :math:`-6\pi r \mu v`).

.. _CRod:

**Rods**.

For 1D flexes, :ref:`elasticity<flex-elasticity>` implements the `discrete elastic rod
<https://www.cs.columbia.edu/cg/pdfs/143-rods.pdf>`__ (DER) model of bending and torsion. For open chains with at least
two elements (both **circle** and **box** :ref:`sections<flex-elasticity-section>`), :ref:`flexcomp<body-flexcomp>`
creates per-edge twist bodies and hinge joints (``<name>_twist_0``, ..., ``<name>_twist``, omitting ``<name>_twist_0``
when the first edge is clamped to a body via ``<pin id="0 1"/>``, and ``<name>_twist`` when the last two points of a rod
with at least three elements are pinned). Each edge carries a material frame rotated by an angle :math:`\theta_e` about
its tangent relative to a per-edge reference frame ``(t_old, u_old)`` that is parallel-transported in time and stored
in ``mjData.plastic`` (``mjSTATE_PLASTIC``), together with the reference twist of each interior vertex, unwrapped
across steps. A clamped end fixes that end's material frame to the pinning body, which receives the reaction torque of
the rod, while an unclamped ``<name>_twist`` controls or actuates the terminal material angle. Time-parallel transport
keeps both torsion and curved reference bending continuous and drift-free as the rod coils, writhes, or tumbles in 3D
(as in `cable.xml <https://github.com/google-deepmind/mujoco/blob/main/model/flex/cable.xml>`__, `belt.xml
<https://github.com/google-deepmind/mujoco/blob/main/model/flex/belt.xml>`__, and `curved_rods.xml
<https://github.com/google-deepmind/mujoco/blob/main/model/flex/curved_rods.xml>`__), while frictional contact forces
couple into the per-edge twist DOFs through their cross-sectional lever arm so circular cables roll on surfaces and
twist in grippers and rectangular (**box**) ribbons couple anisotropic bending, torsion, and oriented-box contact.

For closed circular loops (such as the ring in `curved_rods.xml
<https://github.com/google-deepmind/mujoco/blob/main/model/flex/curved_rods.xml>`__) or raw ``<flex dim="1">`` elements
without twist joints whose reference configuration ``qpos0`` has adjacent curved vertices (bent by more than
:math:`10^{-4}` rad), adjacent curved vertices are paired across their shared edge: each vertex's bending stiffness is
split evenly among its pairs and the dihedral twist between their osculating planes around the shared edge is penalized
relative to its reference value in ``qpos0``, preserving 3D rest curvature and torsion.

**Parametrization types**.

While the default behavior of :el:`flexcomp` produces a "full" flex where every node corresponds to a MuJoCo body, it
also supports specialized :ref:`parametrizations<body-flexcomp-dof>` for volumetric objects: **trilinear** and
**quadratic**. Instead of directly simulating all nodes, these options define a background grid of cells. The positions
of the interior vertices are computed by interpolating the positions of the cell corners. Trilinear flexes use 8-node
hexahedral cells with linear interpolation along each axis, while quadratic flexes use 27-node cells with quadratic
interpolation, allowing for curved deformation modes. These grid-based parametrizations require fewer degrees of freedom
than full flexes and can result in significantly faster simulation times, especially for large volumetric soft bodies.

**Creation and visualization**.

.. code-block:: xml

   <option timestep=".001"/>

   <worldbody>
      <flexcomp type="grid" count="24 4 4" spacing=".1 .1 .1" pos=".1 0 1.5"
                radius=".0" rgba="0 .7 .7 1" name="softbody" dim="3" mass="7">
         <contact condim="3" solref="0.01 1" solimp=".95 .99 .0001" selfcollide="none"/>
         <edge damping="1"/>
         <elasticity poisson="0.2" young="5e4">
      </flexcomp>
   </worldbody>

Using the :ref:`flexcomp<body-flexcomp>` element, we can create flexes from meshes, including tetrahedral meshes, and
automatically generate all the bodies/vertices and connect them with suitable elements. We can also create grids and
other topologies automatically. This machinery makes it easy to create very large flexes, involving thousands or even
tens of thousands of bodies, elements and edges. Obviously such simulations will not be fast. Even for medium-sized
flexes, pruning of collision pairs is essential. This is why we have developed elaborate methods for pruning
self-collisions; see XML reference.

In case of 3D flexes made of tetrahedra, it may be useful to examine how the flex is "triangulated" internally. We have
a special visualization mode that peels off the outer layers. Below is an example with the Stanford Bunny. Note how it
has smaller tetrahedra on the outside and larger ones on the inside. This mesh design makes sense, because we want the
collision surface to be accurate, but on the inside we just need soft material properties -- which require less spatial
resolution. In order to convert a surface mesh to a tetrahedral mesh, we recommend open tools like the
`fTetWild library <https://github.com/wildmeshing/fTetWild>`__.

|bunny1| |bunny2|


.. _CInclude:

Including files
~~~~~~~~~~~~~~~

MJCF files can include other XML files using the :ref:`include <include>` element. Mechanistically, the
parser replaces the DOM node corresponding to the include element in the master file with the list of XML elements
that are children of the top-level element in the included file. The top-level element itself is discarded, because it
is a grouping element for XML purposes and would violate the MJCF format if included.

This functionality enables modular MJCF models; see the MPL family of models in the model library. One example of
modularity is constructing a model of a robot (which tends to be elaborate) and then including it in multiple
"scenes", i.e., MJCF models defining the objects in the robot's environment. Another example is creating a file with
commonly used assets (say materials with carefully adjusted rgba values) and including it in multiple models which
reference those assets.

The included files are not required to be valid MJCF files on their own, but they usually are. Indeed we have designed
this mechanism to allow MJCF models to be included in other MJCF models. To make this possible, repeated MJCF sections
are allowed even when that does not make sense semantically in the context of a single model. For example, we allow
the kinematic tree to have multiple roots (i.e., multiple :el:`worldbody` elements) which are merged automatically by
the parser. Otherwise including robots into scenes would be impossible.

The flexibility of repeated MJCF sections comes at a price: global settings that apply to the entire model, such as
the :at:`angle` attribute of :ref:`compiler <compiler>` for example, can be defined multiple times.
MuJoCo allows this, and uses the last definition encountered in the composite model, after all include elements have
been processed. So if model A is defined in degrees and model B is defined in radians, and A is included in B after
the :el:`compiler` element in B, the entire composite model will be treated as if it was defined in degrees -- leading
to undesirable consequences in this case. The user has to make sure that models included in each other are compatible
in this sense; local vs. global coordinates is another compatibility requirement.

Finally, as explained next, element names must be unique among all elements of the same type. So for example if the
same geom name is used in two models, and one model is included in the other, this will result in compile error.
Including the same XML file more than once is a parsing error. The reason for this restriction is that we want to
avoid repeated element names as well as infinite recursion caused by inclusion.

.. _CName:

Naming elements
~~~~~~~~~~~~~~~

Most model elements in MJCF can have names. They are defined with the attribute :at:`name` of the corresponding XML
element. When a given model element is named, its name must be unique among all elements of the same type. Names are
case-sensitive. They are used at compile time to reference the corresponding element, and are also saved in mjModel
for user convenience at runtime.

The name is usually an optional attribute. We recommend leaving it undefined (so as to keep the model file shorter)
unless there is a specific reason to define it. There can be several such reasons:

-  Some model elements need to reference other elements as part of their creation. For example, a spatial tendon needs
   to reference sites in order to specify the via points it passes through. Referencing can only be done by name. Note
   that assets exist for the sole purpose of being referenced, so they must have a name, however it can be omitted and
   set implicitly from the corresponding file name.
-  The visualizer offers the option to label all model elements of a given type. When a name is available, it is printed
   next to the object in the 3D view; otherwise a generic label in the format "body 7" is printed.
-  The function :ref:`mj_name2id` returns the index of the model element with given type and
   name. Conversely, the function :ref:`mj_id2name` returns the name given the index. This
   is useful for custom computations involving a model element that is identified by its name in the XML (as opposed to
   relying on a fixed index which can change when the model is edited).
-  The model file could in principle become more readable by naming certain elements. Keep in mind however that XML
   itself has a commenting mechanism, and that mechanism is more suitable for achieving readability -- especially since
   most text editors provide syntax highlighting which detects XML comments.

.. _CURDF:

URDF extensions
~~~~~~~~~~~~~~~

The Unified Robot Description Format (URDF) is a popular XML file format in which many existing robots have been
modeled. This is why we have implemented support for URDF even though it can only represent a subset of the model
elements available in MuJoCo. In addition to standard URDF files, MuJoCo can load files that have a custom (from the
viewpoint of URDF) :el:`mujoco` element as a child of the top-level element :el:`robot`. This custom element can have
sub-elements :ref:`compiler <compiler>`, :ref:`option <option>`,
:ref:`size <size>` with the same functionality as in MJCF, except that the default compiler settings
are modified so as to accommodate the URDF modeling convention. The :ref:`compiler <compiler>` extension
in particular has proven very useful, and indeed several of its attributes were introduced because a number of
existing URDF models have non-physical dynamics parameters which MuJoCo's built-in compiler will reject if left
unmodified. This extension is also needed to specify mesh directories. Also note that the compiler attributes
:ref:`strippath<compiler-strippath>`, :ref:`angle<compiler-angle>`, :ref:`fusestatic<compiler-fusestatic>` and
:ref:`discardvisual<compiler-discardvisual>` have different default values for URDF and MJCF.

URDF specifies effort limits on joints and has no actuator model, so a joint's ``<limit effort="...">`` becomes its
:ref:`actuatorfrcrange<body-joint-actuatorfrcrange>`. When adding actuators to the converted MJCF, either keep this
joint-level clamp or move the limit to the actuators' :ref:`forcerange<actuator-general-forcerange>` (see
:ref:`CForceRange`).

The root link of a URDF is attached to the world. Because :ref:`fusestatic<compiler-fusestatic>` is on by default for
URDF, it is then fused with the world body, and its mass and inertia are no longer part of the model. A robot with a
floating base, such as a quadruped or a humanoid, therefore needs a floating joint between an empty link called
``world`` and its root link, here ``base_link``:

.. code-block:: xml

   <link name="world"/>
   <joint name="root" type="floating">
     <parent link="world"/>
     <child link="base_link"/>
   </joint>

In the MJCF this joint becomes a :ref:`joint<body-joint>` of type :at-val:`free`.

Note that the while MJCF models are checked against a custom XML schema by the parser, URDF models are not. Even the
MuJoCo-specific elements embedded in the URDF file are not checked. As a result, mis-typed attribute names are
silently ignored, which can result in major confusion if the typo remains unnoticed.

Here is an example extension section of a URDF model:

.. code-block:: xml

   <robot name="darwin">
     <mujoco>
       <compiler meshdir="../mesh/darwin/" balanceinertia="true" discardvisual="false"/>
     </mujoco>
     <link name="MP_BODY">
       ...
   </robot>

The above extensions make URDF more usable but still limited. If the user wants to build models taking full advantage of
MuJoCo and at the same time maintain URDF compatibility, we recommend the following procedure. Introduce extensions in
the URDF as needed, load it and save it as MJCF. Then add information to the MJCF using
:ref:`include <include>` elements whenever possible. In this way, if the URDF is modified, the
corresponding MJCF can be easily re-created. In our experience though, URDF files tend to be static while MJCF files are
often edited. Thus in practice it is usually sufficient to convert the URDF to MJCF once and after that only work with
the MJCF.

.. _CMocap:

MoCap bodies
~~~~~~~~~~~~

``mocap`` bodies are static children of the world (i.e., have no joints) and their :at:`mocap` attribute is set to
"true". They can be used to input a data stream from a motion capture device into a MuJoCo simulation. Suppose you are
holding a VR controller, or an object instrumented with motion capture markers (e.g. Vicon), and want to have a
simulated object moving in the same way but also interacting with other simulated objects. There is a dilemma here:
virtual objects cannot push on your physical hand, so your hand (and thereby the object you are controlling) can
violate the simulated physics. But at the same time we want the resulting simulation to be reasonable. How do we do
this?

Mocap bodies and their dof-less descendants form their own *weld group*, rooted at the mocap body
(``mjModel.body_weldid`` equals the mocap body's own id rather than 0, the world). This has several consequences:
children of mocap bodies receive the standard parent-child collision exclusion; mocap bodies do not generate contacts
with static geometry or with each other; and when :ref:`sleeping<Sleeping>` is enabled, mocap bodies count as awake —
contact with a mocap body, or an active equality constraint connecting to one, wakes sleeping objects, so dragging a
mocap body through a pile of sleeping objects behaves as expected.

The first step is to define a mocap body in the MJCF model, and implement code that reads the data stream at runtime and
sets :ref:`mjData.mocap_pos <siMocap>` and :ref:`mjData.mocap_quat <siMocap>` to the position and orientation received
from the motion capture system. The :ref:`simulate.cc <saSimulate>` code sample uses the mouse as a motion capture
device, allowing the user to move mocap bodies around:

|particle|

The key thing to understand about mocap bodies is that the simulator treats them as being fixed. We are causing them to
move from one simulation time step to the next by updating their position and orientation directly, but as far as the
physics model is concerned their position and orientation are constant. So what happens if we make contact with a
regular dynamic body, as in the particle examples provided with the MuJoCo distribution (recall that in those example we
have a capsule probe which is a mocap body that we move with the mouse). A contact between two regular bodies will
experience penetration as well as relative velocity, while contact with a mocap body is missing the relative velocity
component because the simulator does not know that the mocap body itself is moving. So the resulting contact force is
smaller and it takes longer for the contact to push the dynamic object away. Also, in more complex simulations the fact
that we are doing something inconsistent with the physics can cause instabilities.

There is however a better-behaved alternative. In addition to the mocap body, we include a second regular body and
connect it to the mocap body with a weld equality constraint. In the plots below, the pink box is the mocap body and
it is connected to the base of the hand. In the absence of other constraints, the hand tracks the mocap body almost
perfectly (and much better than a spring-damper would) because the constraints are handled implicitly and can produce
large forces without destabilizing the simulation. But if the hand is forced to make contact with the table for example
(right plot) it cannot simultaneously respect the contact constraint and track the mocap body. This is because the
mocap body is free to go through the table. So which constraint wins? That depends on the softness of the weld
constraint relative to the contact constraint. The corresponding :at:`solref` and :at:`solimp` parameters need to be
adjusted so as to achieve the desired trade-off. See the Modular Prosthetic Limb (MPL) hand model available on the
MuJoCo Forum for an example; the plots below are generated with that model.

|image18| |image19|

.. _CSize:

Memory allocation
~~~~~~~~~~~~~~~~~

MuJoCo preallocates all the memory needed at runtime in :ref:`mjData`, and does not access the heap allocator after
model creation. Memory in :ref:`mjData` is allocated by :ref:`mj_makeData` in two contiguous blocks:

- ``mjData.buffer`` contains fixed-size arrays.
- ``mjData.arena`` contains dynamically-sized arrays.

There are two types of dynamic arrays allocated in the ``arena`` memory space.

- contacts and constraint-related arrays are laid out from the beginning of the ``arena``.
- :ref:`stack <siStack>` arrays are laid out from the end of the ``arena``.

By allocating dynamic quantities from both sides of the ``arena`` space, variable-sized memory allocation is controlled
by a single number: the :at:`memory` attribute of the :ref:`size <size>` MJCF element. Unlike the fixed-size arrays in
the ``buffer``, variable-sized arrays in the arena can be ``NULL``, for example after a call to :ref:`mj_resetData`.
When ``arena`` memory runs out, one of four things will happen, depending on the type of memory requested:

- If memory runs out during contact allocation, a warning will be raised and subsequent contacts will not be added in
  this step, but simulation continues as usual.
- If memory runs out during constraint-related allocation, a warning will be raised and the constraint solver will be
  disabled in this step, but simulation continues as usual. Note that physics without the constraint solver will
  generally be very different, but allowing the simulation to continue can still be useful, e.g. during
  scene initialization when many bodies are temporarily overlapping.
- If memory runs out while the Newton solver is constructing or refactoring its Hessian/Cholesky factor (for example,
  under heavy contact fill-in on a deformable ``flex``), ``mjWARN_CNSTRFULL`` will be raised and the solver will fall
  back to CG (or to incremental rank-1 cone updates) for that step. If this warning fires repeatedly, each step still
  incurs symbolic Hessian counting before falling back, so :at:`memory` should be increased.
- If memory runs out during stack array allocation, a hard error will occur.

Unlike the size of the ``buffer``, the size of the ``arena`` cannot be pre-computed, since the number of contacts and
stack usage is not known in advance. So how should one choose it? The following heuristic is currently used: for rigid
degrees of freedom, enough memory is allocated for 100 contacts and 500 scalar constraints under worst-case dense
conditions; for deformable ``flex`` degrees of freedom, the sparse Newton Hessian and Cholesky factor are estimated
from a symbolic reverse-Cholesky count on the static flex mesh topology (with a 1.5x safety margin) plus a bounded
allowance for colliding flex contacts. If this heuristic is insufficient, we recommend the following procedure. Increase
the ``arena``
memory significantly using the :at:`memory` attribute, and inspect the actual memory used at runtime.
``mjData.maxuse_arena`` keeps track of the maximum ``arena`` memory utilization since the last reset. The :ref:`simulate
<saSimulate>` viewer shows this number as a fraction of the total arena space (in the info window in the lower-left
corner). So one can start with a large number, simulate for a while, and if the fractions are small go back to the XML
and reduce the allocation size. Keep in mind though that memory utilization can change dramatically in the course of the
simulation, depending on how many constraints are active and which constraint solver is used. The CG solver is the most
memory efficient, followed by the Newton solver, while the PGS solver is the most memory intensive. When we design
models, we usually aim for 50% utilization in the worst-case scenario encountered while exploring the model. If you only
intend to use the CG solver, you can get away with significantly smaller arena allocation.

.. _CAssetReference:

Assets by reference
~~~~~~~~~~~~~~~~~~~

An asset in :ref:`mjModel` is *embedded* when its payload is in the model buffer, which is the default, or *by
reference* when the model holds a resolved path and the parameters a consumer needs to load it, and no payload. Textures
are the first asset type which can be by reference; the compiler never reads a texture, so leaving it out of the model
saves the decoding time and the memory of the pixels, which in texture-heavy scenes is most of the model. The mode is
the :ref:`passthrough<compiler-passthrough>` attribute of :ref:`compiler<compiler>`, overridden per texture by
:ref:`embed<asset-texture-embed>` (``mjsCompiler.passthrough`` and ``mjsTexture.embed`` in the :ref:`mjSpec`).

A texture ``i`` of :ref:`mjModel` is in one of three modes: *decoded* (``tex_adr[i] >= 0`` with positive
``tex_width[i]`` and ``tex_height[i]``, and ``tex_datanum[i] == tex_nchannel[i] * tex_width[i] * tex_height[i]``),
*raw* (``tex_adr[i] >= 0``, ``tex_width[i] == 0``, ``tex_height[i] == 0``, with ``tex_datanum[i]`` verbatim file bytes
in ``tex_data``), or *by reference* (``tex_adr[i] == -1``, ``tex_datanum[i] == 0``). When by reference:

- ``tex_width[i]`` and ``tex_height[i]`` are 0, since the size is not known without reading the file. ``tex_type``,
  ``tex_colorspace`` and ``tex_nchannel`` are as authored, except that a KTX has 1 channel, as when embedded; in
  particular a :ref:`colorspace<asset-texture-colorspace>` of "auto" stays ``mjCOLORSPACE_AUTO``, to be resolved by
  whoever decodes the file. ``ntexdata`` excludes the texture.
- ``paths + tex_pathadr[i]`` is the resolved path of the file: the directory of the model file, the
  :ref:`texturedir<compiler-texturedir>` and the :ref:`file<asset-texture-file>` attribute, after
  :ref:`strippath<compiler-strippath>`, unless the file is absolute or has a scheme (e.g. ``https://``) handled by a
  :ref:`resource provider<exProvider>`. As for every asset, this holds whether or not the texture is by reference.
  ``paths + tex_contenttypeadr[i]`` is the authored :ref:`content_type<asset-texture-content_type>`, or
  ``tex_contenttypeadr[i] == -1`` to infer it from the extension.
- The bytes of the file are read with :ref:`mju_openResource` and :ref:`mju_readResource` on that path, with no
  virtual file system. The compiler does not check that the file exists or that it can decode it; a path which does not
  resolve is an error for whoever reads it. :ref:`mj_loadTexture` handles all three texture modes, writing the byte
  count to ``nbytes``: for a by-reference texture it reads and decodes the file (or returns raw bytes with
  ``width = height = 0`` for KTX), resolving a colorspace of "auto"; for a raw embedded texture it decodes the stored
  bytes without opening a file; for a decoded embedded texture it returns a copy. The built-in renderer
  loads by-reference textures through it, in :ref:`mjr_makeContext` and :ref:`mjr_uploadTexture`, so a file which does
  not resolve or decode is a warning and an untextured material rather than an error. The Filament renderer loads them
  through :ref:`mj_loadTexture` too, uploading the data as it would that of an embedded texture (a KTX file is its
  bytes, which Filament decodes), and uploads a file once for all textures that share it and its decode parameters.

A by-reference texture is always the file as a consumer would read it. Textures which the compiler would transform stay
embedded, so that the model needs no fields describing the transformation: flipped textures, composite
:ref:`grids<asset-texture-gridsize>`, cubes from six :ref:`separate files<asset-texture-fileright>`,
:ref:`procedural<asset-texture-builtin>` textures and textures given as a buffer. A file served from memory by a
:ref:`virtual file system<Virtualfilesystem>` also stays embedded, since the memory has no lifetime beyond compilation.

Compilation does not modify the :ref:`mjSpec`: the resolved path is computed when the model is written, the texture
element keeps its :at:`file` and :at:`embed` attributes, and every spec texture has exactly one model texture, with the
same id and name, whether or not it is by reference. Recompiling after changing the policy switches the representation.
:ref:`mj_saveModel` writes the model as it is, so an MJB file keeps its by-reference textures as references, and loads
wherever the paths resolve. :ref:`mj_embedAssets` makes a new model with every by-reference texture loaded into it,
equal to the eager compile of the same spec; a hermetic MJB file is :ref:`mj_embedAssets`, :ref:`mj_saveModel`,
:ref:`mj_deleteModel`.

.. _Tips:

Tips and tricks
---------------

Here we provide guidance on how to accomplish some common modeling tasks. There is no new material here, in the sense
that everything in this section can be inferred from the rest of the documentation. Nevertheless the inference process
is not always obvious, so it may be useful to have it spelled out.

.. _CSlippage:

Preventing slip
~~~~~~~~~~~~~~~

Below is a list of steps one can take in order to diagnose and solve contact slippage, which is especially problematic
in manipulation tasks. In order to diagnose slippage, it is recommended to use the :ref:`simulate<saSimulate>` utility's
built in visualization options to inspect contacts and contact forces. It is often helpful to tweak the visual size of
contacts and forces (using the global :ref:`meansize<statistic-meansize>` or the specific
:ref:`contactwidth<visual-scale-contactwidth>`, :ref:`contactheight<visual-scale-contactheight>` and
:ref:`forcewidth<visual-scale-forcewidth>` attributes) and the :ref:`force scaling<visual-map-force>` attribute, to
better visualize and understand the contact configuration and resulting forces.

**Slip-preventing contact forces are outside the friction cone**
  This implies that the physics cannot prevent slip, even in principle. This occurs when:

  a. *The normal force is too small.* Ensure that the maximum force that can be applied by the gripper multiplied by
     the sliding friction coefficient is significantly greater than the weight of the object.
  b. *The sliding friction coefficient is too low.* Increase the sliding :ref:`friction<body-geom-friction>`
     coefficient. Under ``option/fricmix="min"``, the lower of the two coefficients governs, so raise friction on both
     surfaces (or use :ref:`priority<body-geom-priority>`).
  c. *Torsional friction is insufficient to apply the required torques.* Increase :ref:`condim<body-geom-condim>` to
     4 or 6 and choose appropriate friction coefficients.
     **condim 4** enables torsional friction, preventing rotation around the normal.
     **condim 6** also enables rolling friction, preventing rotation around the tangential directions.
     See the :ref:`Contact<coContact>` section for details and the specific semantics of these coefficients.

**The geometry does not support the required forces or torques**
  This is a common real-world problem, solved by improved design of grippers and handles.

  a. Improve the geometry of the contacting geoms in order to add more contact points, possibly with non-flat
     geometry (e.g., bumps), so slippage is prevented by the normal force and not only frictional components.
  b. If contacts are between flat surfaces, make sure that the flag :ref:`multiccd<option-flag-multiccd>` is not
     disabled (enabled by default), as it allows the detector to find more contacts than the single contact
     returned by the convex-convex collider.
  c. Make sure that the flag :ref:`nativeccd<option-flag-nativeccd>` is not disabled (enabled by default),
     as NativeCCD is a more accurate and efficient convex collision detection algorithm.

**High-frequency vibration**
  High-frequency, low-amplitude vibrations are also a real-world problem in many industrial settings, but unlike in
  simulation, in the real world they are audible. Such vibration is often caused by controllers with very
  high gains and sometimes by stick-slip feedback from contacts or joints, resonating with the eigen-modes of the
  mechanism. The easiest way to diagnose such vibration is to visualize contact forces in
  :ref:`simulate<saSimulate>`. The solution is usually to reduce the :ref:`timestep<option-timestep>` and/or add
  some :ref:`armature<body-joint-armature>` to the relevant joints. Another reason for vibration is feedback from
  explicit damping. Use the implicit or implicitfast integrators, as documented in the
  :ref:`Numerical Integration<geIntegration>` section.

.. _CSlowSlippage:

**Slow slippage**
  Even when the tangential force required for static equilibrium lies strictly inside the contact friction cone,
  MuJoCo's regularized soft-contact model does not guarantee an exact zero-velocity stick state. In the
  recommended elliptic contact model, friction dimensions have no position residual and are purely damped, so a
  persistent tangential load can produce a nonzero steady slip velocity. This is expected behavior; see
  :ref:`Friction<CSolverFriction>` and the :ref:`softness and slip<Soft>` clarification.

  After ruling out the faster failure modes above, slow slippage can be reduced in two ways.

  a. Use :ref:`elliptic cones<option-cone>` and increase :ref:`impratio<option-impratio>`. This makes the friction
     dimensions harder relative to the normal dimension without increasing the friction coefficient. It reduces slow
     slippage but does not guarantee exact sticking. The slip rate also depends on contact parameters, loading,
     geometry and dynamics, so ``impratio`` alone does not define a universal rate.
  b. For stronger suppression, enable :ref:`NoSlip<soNoSlip>` by setting
     :ref:`noslip_iterations<option-noslip_iterations>` to a positive integer. A small number (1, 2 or 3) is usually
     sufficient. By default, NoSlip runs a friction-only dual post-processing sweep with zero regularization; with
     Newton or CG, the :ref:`primalnoslip<option-flag-primalnoslip>` flag runs it inside the main solver instead, which
     is faster on contact-rich models (see :ref:`NoSlip<soNoSlip>` for mechanics, option semantics, and when to keep the
     default). The degree of suppression depends on solver convergence; the iteration limit caps the work, while
     :ref:`noslip_tolerance<option-noslip_tolerance>` is an early-termination threshold rather than a bound on residual
     slip. NoSlip adds computational cost and makes inverse dynamics ill-defined.

.. _CTunneling:

Preventing tunneling
~~~~~~~~~~~~~~~~~~~~

Collision detection only inspects geom poses at discrete timesteps, so thin or fast-moving geoms (plates, walls,
projectiles, swinging links) can pass through each other within a single step. Rather than shrinking the
:ref:`timestep <option-timestep>` or thickening geoms, enable the :ref:`speculative <option-flag-speculative>` flag,
which adds contacts before impact at a collision cost that is often repaid by the larger timestep it allows. Height
fields, SDFs and flexes are not supported. See :ref:`Speculative contacts <coSpeculative>` for details and
`model/speculative/ <https://github.com/google-deepmind/mujoco/tree/main/model/speculative>`__ for examples.

.. admonition:: New feature
   :class: attention

   Speculative contacts were added in October 2026; their behavior may still change.

.. _CBacklash:

Backlash
~~~~~~~~

Backlash is present in many robotic joints. It is usually caused by small gaps between gears in the gearbox, but could
also be caused by some sloppiness in the joint mechanism. The effect is that the motor can turn for a small angle before
the joint turns, or vice versa (when external force is applied on the joint). Backlash can be modeled in MuJoCo as
follows. Instead of having a single hinge joint within the body, define two hinge joints with identical position and
orientation:

.. code-block:: xml

   <body>
     <joint name="J1" type="hinge" pos="0 0 0" axis="0 0 1" armature="0.01"/>
     <joint name="J2" type="hinge" pos="0 0 0" axis="0 0 1" limited="true" range="-1 1"/>
   </body>

Thus the overall rotation of the body relative to its parent is J1+J2. Now define an actuator acting only on J1. The
small joint range on J2 keeps it near 0, yet allows it to move a bit in the direction of the force acting on it,
producing a backlash effect. Note the :at:`armature` attribute in J1. Without it the joint-space inertia matrix
will be singular, because the two joints could accelerate in opposite directions without encountering any inertia. The
physical gears responsible for the backlash actually have rotational inertia (which we call armature) so this is a
realistic modeling approach. The numbers in this example should be adjusted to obtain the desired behavior. The
:at:`solref` and :at:`solimp` parameters of the joint limit constraint could also be adjusted, to make the
backlash rotation end at a softer or a harder limit.

Instead of specifying joint limits in J2, one can specify a soft equality constraint keeping J2=0. The constraint
impedance function should then be adjusted so the constraint is weak near J2=0 and gets stronger away from 0. The new
parameterization of impedance functions shown in :ref:`Solver parameters <CSolver>` enables this. Compared to joint
limits, the equality constraint approach will generate a softer transition between the backlash regime and the limit
regime. It will also be active all the time, which is convenient in user code that needs the constraint violation or
constraint force as input.

.. _CRestitution:

Restitution
~~~~~~~~~~~

Another mechanism exists for specifying :at:`solref`, as explained in :ref:`Solver parameters <CSolver>`.
When both numbers are non-positive, they are interpreted as (-stiffness, -damping) and scaled by the constraint
impedance. To achieve perfect restitution for contacts and other constraints, set stiffness to some reasonably large
value and damping to zero. Below is an example of a sphere bouncing on a plane with restitution coefficient of 1, so
that the energy before and after contact is approximately preserved. It is not exactly preserved because the contact
itself is soft and takes several time steps, and the (implicit) deformations during those time steps are not exactly
energy-preserving. But the overall effect is that the ball bounces for a very long time without changing its peak height
in a visible way, and the energy fluctuates around the initial value instead of drifting.

.. code-block:: xml

   <worldbody>
     <geom type="plane" size="1 1 .1"/>

     <body pos="0 0 1">
       <freejoint/>
       <geom type="sphere" size="0.1" solref="-1000 0"/>
     </body>
   </worldbody>


.. _CConstraintImpedance:

Constraint accuracy
~~~~~~~~~~~~~~~~~~~
MuJoCo's :ref:`constraint impedance<soParameters>` computation relies on an approximate diagonal of the constraint-space
inertia matrix, computed once at compile time from the initial configuration ``qpos0``.

In the vast majority of models this approximation is entirely adequate. However, in certain situations—such as models
with highly anisotropic inertias, complex kinematic chains, or bodies operating far from ``qpos0``—the approximation
may become inaccurate. This can occasionally manifest as unexplained solver divergence (``badqacc`` warnings),
excessive penetration, unrealistic slip, or poor solver convergence. A useful diagnostic is the
:ref:`fwdinv<option-flag-fwdinv>` flag: if the forward-inverse discrepancy is large, inaccurate constraint scaling may
be a contributing factor.

If you suspect that the compile-time approximation is insufficient for your model, you can enable the
:ref:`diagexact<option-flag-diagexact>` flag to compute the exact diagonal at runtime. See :ref:`Diagonal approximation
<soExactDiag>` for details on the underlying mechanics and performance implications.


.. _CTuning:
.. _CPerformance:

Model tuning
------------

Physical fidelity and simulation speed are two sides of the same coin: almost every change that improves accuracy costs
compute, while relaxing accuracy buys throughput at the expense of realism. Model tuning is the process of choosing the
right point on this speed--fidelity trade-off for a given task, while taking advantage of the few changes that improve
*both*.

Before tuning parameters, load the model paused in :ref:`MuJoCo Studio <StudioApp>` (or :ref:`simulate <saSimulate>`)
and rule out modeling bugs that masquerade as bad contacts: intersecting geoms at ``t = 0`` (toggle contact
points/forces), visual/collision geom mismatches (toggle geom groups), concave collision meshes replaced by their
:ref:`convex hulls <coChecking>` (toggle convex hulls; see :ref:`convex decomposition <coDecomposition>`), implausible
CAD/URDF inertias (toggle equivalent inertia boxes), millimeter/meter :ref:`unit or scale <Units>` mismatches (check
:ref:`mesh/scale <asset-mesh-scale>` and total mass), degree/radian or joint-axis mismatches (toggle joint axes;
:ref:`compiler/angle <compiler-angle>` defaults to ``"degree"``), and position targets driving past joint limits or
into surfaces. Stiffening contacts to mask these issues can cause chatter or divergence. Once the model is clean, tune
interactively using the viewer's contact-force and profiler overlays, and measure headless throughput with
:ref:`testspeed <saTestspeed>` so changes target the stage dominating step time.

.. _CTuningDefaults:

Tuning defaults
~~~~~~~~~~~~~~~

**Unfortunate defaults**:
   Several of MuJoCo's internal defaults (e.g. ``integrator="Euler"``, ``cone="pyramidal"``, ``solref="0.02 1"``,
   ``fricmix="max"``, ``solmix="average"``) date back to early versions of the engine and are not what we recommend for
   new models
   today. Changing a physics default is difficult because it silently alters simulation trajectories across every
   existing model that omits the attribute. We may revise some of these defaults in a future release, but for now
   backwards compatibility keeps them fixed.

**Context-dependent defaults**:
   Other defaults (e.g. ``damping="0"``, ``condim="3"``, ``contype=conaffinity="1"``) are sensible baselines, but
   usually need to be overridden on real robots, so we note them in the table below.

Overriding these defaults at the start of a project, typically once in :ref:`option <option>` and the top-level
:ref:`default <CDefault>` class, avoids the most common modeling pitfalls:

.. list-table::
   :header-rows: 1
   :widths: 24 18 22 36

   * - Setting
     - Internal default
     - Recommended initial value
     - Why?
   * - :ref:`integrator <option-integrator>`
     - ``"Euler"``
     - ``"implicitfast"`` (``"discrete"`` for flex elasticity or stiff springs/servos; see note below)
     - Cheap implicit integration of velocity-dependent forces.
   * - :ref:`cone <option-cone>`, :ref:`impratio <option-impratio>`
     - ``"pyramidal"``, ``"1"``
     - ``"elliptic"``, ``"10"``
     - Isotropic friction cones and stronger tangential resistance to slip.
   * - :ref:`solref[0]<CSolver>`
     - ``"0.02"``
     - ``"0.004"`` --- ``"0.01"``
     - Crisper rigid contacts and tighter equality constraints.
   * - :ref:`solimp[0]<CSolver>`
     - ``"0.9"``
     - Keep, or ``"0.95"`` if needed
     - Halves rest penetration and creep, at the cost of more solver iterations.
   * - :ref:`solmix <option-solmix>`
     - ``"average"``
     - ``"series"``
     - Soft surfaces dominate physically (steel + foam behaves like foam), standard/direct ``solref`` mix consistently,
       and ``solimp[0]="0"`` stays differentiable against default geoms.
   * - :ref:`contype <body-geom-contype>`, :ref:`conaffinity <body-geom-conaffinity>`
     - ``"1"``, ``"1"``
     - Separate visual / collision classes
     - Keeps detailed visual meshes out of collision detection.
   * - :ref:`condim <body-geom-condim>`
     - ``"3"``
     - ``"4"`` or ``"6"`` on grasp pads and rolling props
     - Adds torsional (and rolling) friction for stable pinch grasps and settling on flat surfaces.
   * - :ref:`fricmix <option-fricmix>`
     - ``"max"``
     - ``"geometric"`` (or ``"min"``)
     - Equal-priority contacts no longer inherit the higher friction (a slick object on a ``friction="1"`` floor keeps
       its low friction).
   * - :ref:`joint/armature <body-joint-armature>`, :ref:`damping <body-joint-damping>`
     - ``"0"``, ``"0"``
     - Nonzero rotor inertia & light damping
     - Better mass-matrix conditioning and free implicit damping of chatter.
   * - :ref:`actuator/position <actuator-position>`
     - ``kv="0"``, unlimited force
     - ``dampratio="1"`` (or ``kv``) + :at:`forcerange`
     - Critically damped servo response and bounded contact impulses.

The lists below walk through global and model-level knobs in rough order of importance when tuning.

.. _CTuningGlobal:

Global options
~~~~~~~~~~~~~~

**Timestep** (:ref:`timestep <option-timestep>`: ``"0.002"``):
   See note under :ref:`Numerical Integration <geChoosingTimestepIntegrator>`. The primary speed--fidelity knob:
   throughput scales linearly with :at:`timestep` up to the stability limit where simulation diverges. ``2 ms`` is
   usually reasonable, or slightly high, for contact-rich manipulation (stiff grippers, high gains, or thin objects
   often prefer ``0.5–2 ms``), whereas ``5–15 ms`` can work well for locomotion. When
   :ref:`refsafe <option-flag-refsafe>` is enabled, standard integrators clamp effective ``solref[0]`` to at least
   ``2 * timestep`` (under ``discrete``, equality and friction rows stay unclamped while contact and limit springs that
   the step cannot resolve are clamped to the stiffest zero-restitution spring for :at:`timestep`), so raising
   :at:`timestep` past the clamp threshold also softens contacts. If thin or fast-moving geoms start tunneling through
   each other at the larger timestep, enable :ref:`speculative contacts <CTunneling>` rather than shrinking it.

**Integrator** (:ref:`integrator <option-integrator>`: ``"Euler"``):
   See note under :ref:`Numerical Integration <geChoosingTimestepIntegrator>`. Use ``implicitfast`` for most models: it
   has nearly the same per-step cost as ``Euler`` (symmetric Cholesky factorization) while integrating actuator velocity
   feedback (:at:`kv`, :at:`dampratio`), tendon damping, and fluid viscosity implicitly, and applying exact
   :ref:`gyroscopic derivatives <geFreeBody>` to standalone free bodies (``Euler`` handles only joint :at:`damping`
   implicitly). Use ``RK4`` (4x cost per step) for nearly energy-conserving or tumbling systems, and ``implicit``
   (unsymmetric LU) for fast-spinning coupled multi-link chains where Coriolis derivatives matter. Models with flex
   :ref:`elasticity <flex-elasticity>` require ``discrete`` (they raise an error under
   ``implicit`` and ``implicitfast``); see :ref:`Deformables <CTuningDeformable>`.

   .. note::
      We are currently trialling :at:`discrete` as a candidate to replace ``implicitfast`` as the recommended
      integrator. ``discrete`` folds position stiffness (joint and tendon springs, flex elasticity, and actuator
      :at:`kp`) jointly with the constraints into a single effective metric :math:`\widehat{M} = M + hD + h^2K`,
      remaining stable at much larger timesteps when stiff servos or springs interact with contacts; see
      :ref:`Integrators <geIntegrators>` for details and current limitations.

**Solver, iterations, and tolerance** (:ref:`solver <option-solver>`: ``"Newton"``, :ref:`iterations <option-iterations>`: ``"100"``, :ref:`tolerance <option-tolerance>`: ``"1e-8"``):
   See :ref:`Solver settings <CAlgorithms>`. ``Newton`` is the best choice for most models, converging quadratically in
   ~2--3 iterations. With :ref:`warmstart <option-flag-warmstart>` and early termination enabled by default, the
   ``100``-iteration cap is rarely reached: tightening :at:`tolerance` (e.g. ``1e-10``) improves constraint accuracy
   cheaply, while capping :at:`iterations` to ``2–4`` (or loosening :at:`tolerance`) skips the final polishing step when
   maximizing speed. Switch to ``CG`` only when Hessian factorization dominates step time, such as on very large
   particle or high-fill-in scenes, or under heavy active-set churn across many slipping contacts. ``PGS`` is rarely
   warranted, with the exception of reduced-contact scenes (roughly ``ncon < nv``) like legged locomotion.

**Friction cones, impratio, and NoSlip** (:ref:`cone <option-cone>`: ``"pyramidal"``, :ref:`impratio <option-impratio>`: ``"1"``, :ref:`noslip_iterations <option-noslip_iterations>`: ``"0"``):
   ``elliptic`` cones model isotropic Coulomb friction and decouple tangential from normal impedance at modest extra
   cost over ``pyramidal`` cones. When grasp stability or foot slip on slopes matters (see
   :ref:`Preventing slip <CSlippage>`), set ``cone="elliptic"`` and raise :at:`impratio` (``10`` for manipulation,
   ``10–100`` for legged locomotion) to stiffen tangential resistance without raising the friction coefficient (avoid
   large :at:`impratio` with ``pyramidal`` cones). For residual :ref:`slow slippage <CSlowSlippage>`,
   ``noslip_iterations`` of ``1–3`` suppresses drift strongly, at roughly 2x step time, ill-defined inverse dynamics,
   and occasional chatter in overconstrained grasps.

**Jacobian sparsity** (:ref:`jacobian <option-jacobian>`: ``"auto"``):
   ``dense`` and ``sparse`` compute identical physics. The ``auto`` threshold (``nv = 60``) is usually fine, though
   medium-sized models are worth timing both ways. With ``sparse`` ``Newton`` on rigid scenes, declare moving bodies
   that contact many objects (such as a tray) *before* those objects in :el:`worldbody` to avoid Cholesky fill-in
   (models with :el:`flex` elements reorder DOFs automatically when beneficial); see
   :ref:`Body ordering and fill-in <CBodyOrdering>`.

**Situational flags and overrides**:
   - :ref:`sleep <option-flag-sleep>` (``"disable"``): freezes settled kinematic trees below
     :ref:`sleep_tolerance <option-sleep_tolerance>`, giving large speedups in scenes with resting clutter or piles.
   - :ref:`diagexact <option-flag-diagexact>` (``"disable"``): computes the exact constraint-space inertia diagonal at
     runtime rather than the compile-time ``qpos0`` approximation; useful when bodies operate far from ``qpos0`` or have
     strongly anisotropic inertias (see :ref:`Constraint accuracy <CConstraintImpedance>`).
   - :ref:`Contact override <COverride>` (:ref:`override <option-flag-override>`: ``"disable"``, :at:`o_solref`,
     :at:`o_solimp`, :at:`o_margin`, :at:`o_friction`): globally replaces contact parameters at runtime, useful in
     :ref:`Studio <StudioApp>` for sweeping contact softness interactively before editing defaults.

.. _CTuningModel:

Model parameters
~~~~~~~~~~~~~~~~

**Solver parameters** (:ref:`solref <CSolver>`: ``"0.02 1"``, :ref:`solimp <CSolver>`: ``"0.9 0.95 0.001 0.5 2"``):
   - :at:`solref`: the ``20 ms`` default time constant (``solref[0] = 0.02``) is 10x the default ``2 ms`` timestep,
     often too soft for rigid contacts and loop-closure :el:`equality` constraints (roughly speaking, a hard rubber
     surface). Rigid contacts usually prefer lowering it to ``0.004–0.01`` and loop closures to ``0.004–0.005``, keeping
     ``solref[0] >= 2 * timestep``. Note that in ``(timeconst, dampratio)`` format, raising ``dampratio`` at fixed
     ``timeconst`` lowers stiffness (:math:`k \propto 1/(\tau^2 \zeta^2)`) rather than adding damping; to tune stiffness
     and damping independently (e.g. for :ref:`restitution <CRestitution>` or :ref:`system identification <PySysid>`),
     use the direct ``-stiffness -damping`` format.
   - :at:`solimp`: rest penetration and static-friction creep both scale with ``1 - d_0`` (static friction sees zero
     position residual and therefore uses only ``solimp[0]``; see :ref:`Friction <CSolverFriction>`), so raising
     ``d_0`` from ``0.9`` to ``0.95`` halves both, but costs solver iterations, especially with ``CG`` and ``PGS``.
     Lowering :at:`solref` and switching to ``elliptic`` cones are much stronger levers, so try those first. ``d_w``
     (``solimp[1]``) only applies at penetrations approaching ``width`` (``solimp[2]``, default ``1 mm``); scale
     ``width`` to the compliant layer or object size, and do not confuse :at:`solimp` with :at:`solref`
     (``solimp="0.01 1 ..."`` sets ``d_0 = 0.01``, nearly disabling the constraint).

**Collision detection and filtering** (:ref:`contype <body-geom-contype>`: ``"1"``, :ref:`conaffinity <body-geom-conaffinity>`: ``"1"``):
   See :ref:`Collision detection <Collision>`. Every geom both renders and collides by default; put visual meshes in a
   :ref:`default <CDefault>` class with ``contype="0" conaffinity="0"`` to keep them out of collision detection, and
   when inferring inertia from geoms, use :ref:`inertiagrouprange <compiler-inertiagrouprange>` or ``density="0"`` to
   compute inertia from either the visual mesh or the collision geoms rather than counting both. Replacing collision
   meshes with primitives (``sphere``, ``capsule``, ``box``, ``cylinder``) improves *both* speed and contact normals:
   dedicated pair functions (see `engine_collision_driver.c
   <https://github.com/google-deepmind/mujoco/blob/main/src/engine/engine_collision_driver.c>`__) are much cheaper
   than generic convex ``mjc_Convex`` CCD and far cheaper than ``sdf`` collisions. Where meshes are unavoidable,
   decimate or :ref:`convex-decompose <coDecomposition>` them, cap :ref:`maxhullvert <asset-mesh-maxhullvert>`, prune
   pairs via :at:`contype`/:at:`conaffinity` or :ref:`exclude <contact-exclude>`, and attach a thread pool with
   :ref:`mju_threadpool` when narrowphase dominates. For fast-moving or thin convex geoms, the
   :ref:`speculative <option-flag-speculative>` flag (``"disable"``) adds contacts before impact to prevent tunneling,
   at a scene-dependent collision cost (see :ref:`Preventing tunneling <CTunneling>`).

**Contact dimension, friction, and mixing** (:ref:`Contact parameters <CContact>`):
   - :ref:`condim <body-geom-condim>` (``"3"``): ``"3"`` models sliding friction only. Set ``"4"`` (torsional) or
     ``"6"`` (torsional + rolling) on fingertips, grasp pads, and curved objects that should settle on flat surfaces
     rather than roll indefinitely (raising rolling ``friction[2]`` from its ``0.0001`` default when needed), keeping
     ``"3"`` elsewhere; note ``friction[1]`` and ``friction[2]`` have units of *length* (contact-patch radii). For
     frictionless contacts use ``condim="1"`` rather than near-zero ``friction`` (under ``pyramidal`` cones, facet
     regularization scales as :math:`\mu^2`, severely ill-conditioning tiny-friction contacts; use ``cone="elliptic"``
     if very low friction is needed).
   - :ref:`priority <body-geom-priority>` (``"0"``) and mixing: equal-priority geoms combine :at:`solref`/:at:`solimp`
     according to :ref:`option/solmix <option-solmix>` (default ``"average"``; prefer ``"series"`` for physical
     multi-material compliance and smooth contact onset) and take the **maximum** :at:`condim` and, by default, the
     element-wise **maximum** :at:`friction` (so a low-friction object on a ``friction="1"`` floor gets ``"1"``). Set
     :ref:`option/fricmix <option-fricmix>` (``"geometric"`` or ``"min"``) to change pairwise friction mixing, or set
     ``priority="1"`` on the geom whose parameters should govern.
   - :ref:`margin <body-geom-margin>` and :ref:`gap <body-geom-gap>` (``"0"``): leave ``margin="0"`` unless paired with
     matching ``gap``, otherwise contact forces activate at a distance and objects hover by ``margin - gap``.

**Joints: armature, damping, and frictionloss** (:ref:`armature <body-joint-armature>`: ``"0"``, :ref:`damping <body-joint-damping>`: ``"0"``, :ref:`frictionloss <body-joint-frictionloss>`: ``"0"``):
   Geared actuators add reflected rotor inertia (:math:`I_{\text{rotor}} N^2`) that often exceeds the link inertia of
   wrists, fingers, and ankles; adding realistic :at:`armature` improves realism, mass-matrix conditioning, and
   timestep stability for free. Viscous joint :at:`damping` likewise enters :math:`M + hD` implicitly (even under
   ``Euler``) and damps chatter at no solver cost, whereas dry :at:`frictionloss` adds an active constraint row per
   joint; reserve it for joints where Coulomb stiction matters.

**Actuator gains and force limits** (:ref:`position <actuator-position>`, :ref:`forcerange <actuator-general-forcerange>`):
   See :ref:`Shortcuts <CActShortcuts>`. A :el:`position` actuator defaults to ``kv="0"`` and unlimited force. Pair
   ``dampratio="1"`` (computed at ``qpos0`` from reflected inertia including :at:`armature`, or set :at:`kv` directly)
   with ``implicitfast`` and bound output via :at:`forcerange` so large setpoint steps do not inject excessive contact
   impulses; for combined position, velocity or feedforward commands, use a single :ref:`pid <actuator-pid>` rather than
   stacking actuators and clamping their sum at the joint (see :ref:`Force limits <CForceRange>`). While
   :at:`forcerange` (or joint :ref:`actuatorfrcrange <body-joint-actuatorfrcrange>`) is saturated the actuator adds no
   implicit damping, so a single step can accelerate a light link by up to ``h * forcerange / M``; give such joints
   some :at:`armature` and passive joint :at:`damping` (which stays implicit during saturation), or use a smaller
   timestep. Keep :at:`ctrlrange` within joint :at:`range` so servos do not fight joint limits, except on grippers where
   extending slightly past pad contact lets a closed command generate grip force on thin objects.

**Masses and inertias** (:ref:`inertial <body-inertial>`, :ref:`mass <body-geom-mass>`, :ref:`density <body-geom-density>`: ``"1000"``):
   When :el:`inertial` and geom :at:`mass` are omitted, MuJoCo infers mass and inertia from geom volume assuming water
   :at:`density` (``1000 kg/m^3``), which can badly misestimate hollow shells or dense metal links (for thin 2D or
   non-watertight meshes, set :ref:`inertia <asset-mesh-inertia>` ``="shell"`` on :el:`mesh` so compile-time volume
   calculation does not fail). Mass or inertia ratios ``> 1000:1`` across contacts or joints (a heavy robot grasping a
   gram-scale object, or URDF dummy links with ``1e-6`` inertia) also degrade solver conditioning and accuracy; fix
   implausible CAD/URDF inertias at the source, or clamp messy imports at compile time with
   :ref:`boundmass <compiler-boundmass>` and :ref:`boundinertia <compiler-boundinertia>`.

.. _CTuningDeformable:

Deformables
~~~~~~~~~~~

**Parametrization** (:ref:`dof <body-flexcomp-dof>`: ``"full"``):
   A deformable body approximates a continuum with infinitely many degrees of freedom, so its discretization is the
   sharpest form of the speed--fidelity trade-off: the same shape can be represented with a few dozen dofs or with tens
   of thousands, and cost grows quickly with their number. The default ``full`` gives every vertex three dofs, so cost
   scales with mesh resolution. Interpolated ``trilinear`` and ``quadratic`` flexes instead move the mesh with a coarse
   grid of nodes (refined with :ref:`cellcount <body-flexcomp-cellcount>`), decoupling cost from mesh resolution while
   collisions still use the full mesh. Use ``trilinear`` unless the body is a true thin rod or plate, or undergoes
   extremely large deformations with a lot of bending; ``quadratic`` captures bending without shear locking at higher
   cost. Model thin rods as ``dim="1"`` flexes with an elasticity :at:`section` and thin plates as ``dim="2"`` shells,
   which are far cheaper than 3D volumes. Flexes whose parent body has joints must :ref:`pin <flexcomp-pin>` at least
   one vertex to it.

**Integrator and solver** (:ref:`integrator <option-integrator>`: ``"discrete"``, :ref:`solver <option-solver>`: ``"Newton"``):
   Flex :ref:`elasticity <flex-elasticity>` is usually the stiffest force in a deformable model, and only ``discrete``
   integrates it implicitly in position. Under ``implicit`` and ``implicitfast`` it raises a runtime error, while
   ``Euler`` integrates it explicitly and needs sub-millisecond timesteps; with ``discrete``, ``1–4 ms`` is typical.
   ``Newton`` (the default) uses direct Cholesky factorization for both the unconstrained smooth solve
   (``qacc_smooth``) and the constraint solve, making it the best choice under ``discrete`` for stiff rods, shells,
   moderate cloth, articulated or interpolated flexes, and most :ref:`ipc <option-flag-ipc>` contact -- typically with
   :at:`tolerance` ``1e-6``. Prefer ``CG`` (which uses iterative matrix-free / block-SGS preconditioned CG for both
   the smooth and constraint solves, typically with :at:`tolerance` ``1e-5``--``1e-6``) in three cases: multi-cell
   ``equality="strain"`` grids (whose dense per-cell constraint blocks cause heavy Cholesky fill-in), large but
   relatively soft 3D tetrahedral meshes, and large, high-fill-in 2D cloth (including :ref:`ipc <option-flag-ipc>`
   cloth, raising :at:`iterations` as needed -- e.g. ``200``--``500`` -- when ``solver_niter`` stays below the cap),
   where ``CG`` avoids Cholesky fill-in without needing tight force-gradient convergence. ``PGS`` and
   :at:`noslip_iterations` are not supported with flex; see
   :ref:`Integrators <geIntegrators>` for current limitations.

**Stiffness and damping** (:ref:`elasticity <flex-elasticity>`, :ref:`edge <flexcomp-edge-equality>`):
   For quick but approximate simulations, edge equality constraints (``true``, or ``strain`` for interpolated flexes)
   work under ``implicitfast`` or ``Euler``, but are typically softer than the material they stand for; they do not
   inherit the :el:`equality` default, so set :at:`solref` on :el:`edge` explicitly. For accurate deformations, use
   continuum :at:`young`/:at:`poisson` (plus :at:`thickness` and :at:`elastic2d` for shells) with Rayleigh
   :ref:`damping <flex-elasticity-damping>` (units of time, ``0.002``--``0.05``) under ``discrete``; since 1D elasticity
   is bending-only, rods combine it with edge equality for stretching. Avoid edge :at:`stiffness` and :at:`damping`,
   which are explicit and rejected by ``discrete``.

**Contact** (:ref:`selfcollide <flex-contact-selfcollide>`: ``"auto"``):
   Set ``selfcollide="none"`` unless the flex folds onto itself. Standard constraint-solver contacts handle unilateral
   contact and exact friction cones (use ``<option cone="elliptic" impratio="10"/>`` for grasping/stiction). Per-flex
   :ref:`contact/ipc="true" <flex-contact-ipc>` gives intersection-free contact with lagged Coulomb sliding
   friction (regularized below ``1e-3`` m/s) for supported flexes under ``discrete`` + ``Newton`` or ``CG``, allowing
   IPC and standard constraint-solved flexes to coexist in the same model, and supports
   cohesive :ref:`adhesion <flex-contact-adhesion>` (with optional one-sided :ref:`adhesionside <flex-contact-adhesionside>`
   on 2D shells) against static geoms and other flexes.

.. _CTuningSysid:

System identification
~~~~~~~~~~~~~~~~~~~~~

Interactive tuning establishes numerical stability, throughput, and qualitative behavior, whereas matching a *specific
physical system* (sim-to-real) is best cast as optimization against hardware logs. Rather than hand-tuning joint
:at:`armature`, :at:`damping`, :at:`frictionloss`, actuator gains (:at:`kp`, :at:`kv`), link inertias, or
:ref:`delays <CDelay>`, the Python :ref:`mujoco.sysid <PySysid>` toolbox fits these parameters directly to recorded
control and sensor trajectories via box-constrained nonlinear least squares over batched parallel rollouts.


.. |image4| image:: images/modeling/particle.png
   :height: 300px
.. |image5| image:: images/modeling/particle2.png
   :height: 300px
.. |image6| image:: images/modeling/grid1.png
   :height: 200px
.. |image7| image:: images/modeling/grid1pin.png
   :height: 200px
.. |image8| image:: images/modeling/grid2.png
   :height: 300px
.. |image9| image:: images/modeling/grid2pin.png
   :height: 300px
.. |image10| image:: images/modeling/rope.png
   :height: 200px
.. |image11| image:: images/modeling/loop.png
   :height: 200px
.. |image12| image:: images/modeling/cloth.png
   :height: 300px
.. |image13| image:: images/modeling/cloth2.png
   :height: 300px
.. |image14| image:: images/modeling/box.png
   :height: 300px
.. |image15| image:: images/modeling/box2.png
   :height: 300px
.. |image16| image:: images/modeling/cylinder.png
   :height: 300px
.. |image17| image:: images/modeling/ellipsoid.png
   :height: 300px
.. |image18| image:: images/modeling/mocap1.png
   :height: 250px
.. |image19| image:: images/modeling/mocap2.png
   :height: 250px
.. |particle| image:: images/models/particle.gif
   :width: 270px
.. |bunny1| image:: images/modeling/bunny1.png
   :width: 300px
.. |bunny2| image:: images/modeling/bunny2.png
   :width: 300px
.. |coil| image:: images/modeling/coil.png
   :width: 300px
