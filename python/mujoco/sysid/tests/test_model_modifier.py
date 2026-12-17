# Copyright 2026 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================
"""Tests for the model_modifier module."""

import mujoco
from mujoco.sysid._src import model_modifier
from mujoco.sysid._src import parameter
import numpy as np
import pytest


def test_apply_pgain(arm_spec):
  """Setting a P gain correctly configures the underlying actuator parameters."""
  actuator_name = "actuator5"
  pgain_value = 74

  modified_spec = model_modifier.apply_pgain(
      arm_spec, actuator_name, pgain_value
  )
  model = modified_spec.compile()

  assert model.actuator(actuator_name).gainprm[0] == pgain_value
  assert model.actuator(actuator_name).biasprm[1] == -pgain_value


def test_apply_dgain(arm_spec):
  """Setting a D gain correctly configures the underlying actuator parameters."""
  actuator_name = "actuator5"
  dgain_value = 1.2

  modified_spec = model_modifier.apply_dgain(
      arm_spec, actuator_name, dgain_value
  )
  model = modified_spec.compile()

  assert model.actuator(actuator_name).biasprm[2] == -dgain_value


def test_apply_pdgain(arm_spec):
  """Setting P and D gains together from a single array configures both correctly."""
  actuator_name = "actuator5"
  pdgain_value = np.array([74, 1.2])

  modified_spec = model_modifier.apply_pdgain(
      arm_spec, actuator_name, pdgain_value
  )
  model = modified_spec.compile()

  assert model.actuator(actuator_name).gainprm[0] == pdgain_value[0]
  assert model.actuator(actuator_name).biasprm[1] == -pdgain_value[0]
  assert model.actuator(actuator_name).biasprm[2] == -pdgain_value[1]


def test_apply_body_mass_explicit(arm_spec):
  """Bodies with inertia defined in XML: changing mass proportionally scales inertia."""
  body_name = "link1"
  model = arm_spec.compile()
  original_mass = model.body(body_name).mass[0]
  original_inertia = model.body(body_name).inertia
  del model

  scale = 3.3
  new_mass = scale * original_mass

  modified_spec = model_modifier.apply_body_mass_ipos(
      arm_spec, body_name, mass=new_mass, rot_inertia_scale=True
  )
  model = modified_spec.compile()

  assert model.body(body_name).mass == new_mass
  np.testing.assert_allclose(
      model.body(body_name).inertia, original_inertia * scale
  )


def test_apply_body_mass_implicit(oscillator_spec):
  """Bodies with inertia inferred from geoms: changing mass proportionally scales inertia."""
  body_name = "mass"
  model = oscillator_spec.compile()
  original_mass = model.body(body_name).mass[0]
  original_inertia = model.body(body_name).inertia
  del model

  scale = 0.077
  new_mass = scale * original_mass

  modified_spec = model_modifier.apply_body_mass_ipos(
      oscillator_spec, body_name, mass=new_mass, rot_inertia_scale=True
  )
  model = modified_spec.compile()

  assert model.body(body_name).mass == new_mass
  np.testing.assert_allclose(
      model.body(body_name).inertia, original_inertia * scale
  )


def test_apply_body_theta_inertia(arm_spec):
  """Pseudo-inertia parameters compile to the corresponding full inertia."""
  body_name = "link2"
  theta = model_modifier.theta_inertia_from_body(arm_spec, body_name)
  # Perturb mass, stretch, shear and COM so the inertia is non-diagonal.
  theta += np.array([0.1, 0.2, -0.1, 0.05, 0.1, -0.2, 0.05, 0.01, -0.02, 0.03])
  pi = model_modifier.pi_from_theta(theta)

  modified_spec = model_modifier.apply_body_theta_inertia(
      arm_spec, body_name, theta
  )
  model = modified_spec.compile()

  body = model.body(body_name)
  mass = body.mass[0]
  ipos = body.ipos
  np.testing.assert_allclose(mass, pi[0])
  np.testing.assert_allclose(ipos, pi[1:4] / pi[0])
  # Rotational inertia about the body origin, in body-frame axes.
  skew_ipos = model_modifier.skew(ipos)
  inertia_origin = (
      model_modifier.inertia_to_fullinertia(body.iquat, body.inertia)
      - mass * skew_ipos @ skew_ipos
  )
  np.testing.assert_allclose(
      inertia_origin, pi[4:].reshape((3, 3)), rtol=1e-9, atol=1e-12
  )
  np.testing.assert_allclose(
      model_modifier.theta_inertia_from_body(modified_spec, body_name),
      theta,
      atol=1e-9,
  )


def test_apply_body_theta_inertia_euler():
  """Pseudo-inertia parameters apply to an inertial oriented with euler."""
  spec = mujoco.MjSpec.from_string("""
    <mujoco>
      <worldbody>
        <body name="body">
          <joint axis="0 1 0"/>
          <inertial pos="0.1 0 0" mass="1" diaginertia="0.03 0.025 0.015"
                    euler="30 40 50"/>
        </body>
      </worldbody>
    </mujoco>
  """)
  body = spec.compile().body("body")
  inertia = model_modifier.inertia_to_fullinertia(body.iquat, body.inertia)

  theta = model_modifier.theta_inertia_from_body(spec, "body")
  model = model_modifier.apply_body_theta_inertia(spec, "body", theta).compile()

  body = model.body("body")
  np.testing.assert_allclose(
      model_modifier.inertia_to_fullinertia(body.iquat, body.inertia),
      inertia,
      atol=1e-12,
  )


def test_remove_visuals(arm_spec):
  """Stripping visuals removes all textures and materials for faster compilation."""
  cleaned_spec = model_modifier.remove_visuals(arm_spec)
  assert not cleaned_spec.textures
  assert not cleaned_spec.materials


def test_remove_visuals_retains_shared_collision_mesh():
  """Removing a visual mesh keeps the mesh if a collision geom shares it."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <asset>
      <mesh name="shape" vertex="0 0 0  1 0 0  0 1 0  0 0 1"/>
    </asset>
    <worldbody>
      <body>
        <joint/>
        <inertial mass="1" pos="0 0 0" diaginertia="1 1 1"/>
        <geom name="collision" type="mesh" mesh="shape"/>
        <geom name="visual" type="mesh" mesh="shape"
              contype="0" conaffinity="0"/>
      </body>
    </worldbody>
  </mujoco>
  """)

  cleaned = model_modifier.remove_visuals(spec)
  model = cleaned.compile()

  assert cleaned.geom("visual") is None
  assert cleaned.mesh("shape") is not None
  assert model.ngeom == 1
  assert model.nmesh == 1
  assert model.geom("collision").dataid == model.mesh("shape").id
  assert spec.geom("visual") is not None
  assert spec.compile().ngeom == 2


def test_remove_visuals_clears_material_references():
  """Stripping visuals clears material refs on remaining collision geoms."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <asset>
      <texture name="texture" type="2d" builtin="checker" width="8" height="8"/>
      <material name="material" texture="texture"/>
    </asset>
    <worldbody>
      <body>
        <joint/>
        <geom name="collision" size="0.1" material="material"/>
      </body>
    </worldbody>
  </mujoco>
  """)

  cleaned = model_modifier.remove_visuals(spec)
  model = cleaned.compile()

  assert not cleaned.materials
  assert not cleaned.textures
  assert cleaned.geom("collision").material == ""
  assert model.ngeom == 1
  assert spec.geom("collision").material == "material"
  assert spec.compile().nmat == 1


def test_remove_visuals_preserves_inferred_inertia_and_acceleration():
  """Removing visual geoms preserves body inertia inferred before stripping."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <option gravity="0 0 0"/>
    <worldbody>
      <body name="body">
        <joint name="slide" type="slide"/>
        <geom name="visual" size="0.1" mass="1" pos="0.2 0 0"
              contype="0" conaffinity="0"/>
        <geom name="collision" size="0.1" mass="2"/>
      </body>
    </worldbody>
    <actuator><motor joint="slide"/></actuator>
  </mujoco>
  """)
  original = spec.compile()

  cleaned = model_modifier.remove_visuals(spec)
  model = cleaned.compile()

  assert cleaned.geom("visual") is None
  np.testing.assert_array_equal(model.body_mass, original.body_mass)
  np.testing.assert_allclose(model.body_inertia, original.body_inertia)
  np.testing.assert_allclose(model.body_ipos, original.body_ipos)
  original_data = mujoco.MjData(original)
  cleaned_data = mujoco.MjData(model)
  original_data.ctrl[:] = cleaned_data.ctrl[:] = 1.0
  mujoco.mj_forward(original, original_data)
  mujoco.mj_forward(model, cleaned_data)
  np.testing.assert_allclose(cleaned_data.qacc, original_data.qacc)


def test_remove_visuals_keeps_geoms_used_by_explicit_contact_pairs():
  """Geoms in explicit contact pairs are retained when stripping visuals."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="1 1 0.1"/>
      <body pos="0 0 0.1">
        <joint type="slide"/>
        <geom name="paired" size="0.1" contype="0" conaffinity="0"/>
      </body>
    </worldbody>
    <contact><pair geom1="floor" geom2="paired"/></contact>
  </mujoco>
  """)

  cleaned = model_modifier.remove_visuals(spec)
  model = cleaned.compile()

  assert cleaned.geom("paired") is not None
  assert model.ngeom == 2
  assert model.npair == 1
  assert model.pair_geom2[0] == model.geom("paired").id


def test_apply_param_modifiers(box_spec, box_params):
  """The full modifier pipeline applies parameter callbacks and produces an updated model."""
  spec = box_spec.copy()
  original_model = spec.compile()
  original_mass = original_model.body("box").mass[0]

  # Change box_mass parameter.
  box_params["box_mass"].update_from_vector(np.array([5.3]))

  modified_model = model_modifier.apply_param_modifiers(box_params, spec)
  assert modified_model.body("box").mass[0] != original_mass
  np.testing.assert_allclose(modified_model.body("box").mass[0], 5.3, atol=1e-6)

  # Also verify apply_param_modifiers_spec returns MjSpec.
  spec2 = box_spec.copy()
  result = model_modifier.apply_param_modifiers_spec(box_params, spec2)
  assert isinstance(result, mujoco.MjSpec)


@pytest.mark.parametrize("compile_model", [False, True])
def test_frozen_parameter_reaches_model(compile_model):
  """Frozen parameters still apply their modifiers when building a model."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <option timestep="0.01" gravity="0 0 0"/>
    <worldbody>
      <body name="body">
        <joint name="slide" type="slide" axis="1 0 0"/>
        <inertial mass="1" pos="0 0 0" diaginertia="0.01 0.01 0.01"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
    <actuator><motor name="motor" joint="slide"/></actuator>
  </mujoco>
  """)
  mass = parameter.Parameter(
      "mass",
      1.0,
      0.5,
      3.0,
      frozen=True,
      modifier=lambda s, p: setattr(s.body("body"), "mass", p.value[0]),
  )
  mass.value[:] = 2.0
  gain = parameter.Parameter(
      "gain",
      1.0,
      0.25,
      2.0,
      modifier=lambda s, p: s.actuator("motor").gainprm.__setitem__(
          0, p.value[0]
      ),
  )
  params = parameter.ParameterDict({"mass": mass, "gain": gain})
  params.update_from_vector(np.array([1.5]))

  if compile_model:
    model = model_modifier.apply_param_modifiers(params, spec)
  else:
    model = model_modifier.apply_param_modifiers_spec(params, spec).compile()

  np.testing.assert_allclose(model.body("body").mass, [2.0])
  np.testing.assert_allclose(model.actuator("motor").gainprm[0], 1.5)
  np.testing.assert_array_equal(params.as_vector(), [1.5])
  np.testing.assert_array_equal(params["mass"].nominal, [1.0])
  np.testing.assert_array_equal(params["mass"].value, [2.0])


def test_apply_param_modifiers_builds_from_pristine_spec(arm_spec):
  """Builds never mutate the caller's spec, so modifiers never compound."""
  arm_spec.compiler.inertiafromgeom = 0
  model0 = arm_spec.compile()
  params = parameter.ParameterDict()
  params.add(
      model_modifier.body_inertia_param(
          arm_spec,
          model0,
          "link1",
          parameter.InertiaType.Mass,
          scale_rot_inertia=True,
      )
  )
  params.add(
      parameter.Parameter(
          "link2_inertia_scale",
          2.0,
          0.5,
          4.0,
          modifier=lambda s, p: model_modifier.scale_body_inertia(
              s, "link2", p.value[0]
          ),
      )
  )
  params["link1_inertia"].update_from_vector(np.array([2.0]))

  first = model_modifier.apply_param_modifiers(params, arm_spec)
  second = model_modifier.apply_param_modifiers(params, arm_spec)

  np.testing.assert_allclose(
      first.body("link1").inertia, 2.0 * model0.body("link1").inertia
  )
  np.testing.assert_allclose(
      first.body("link2").inertia, 2.0 * model0.body("link2").inertia
  )
  np.testing.assert_array_equal(second.body_inertia, first.body_inertia)
  np.testing.assert_array_equal(second.body_mass, first.body_mass)
  pristine = arm_spec.compile()
  np.testing.assert_array_equal(pristine.body_mass, model0.body_mass)
  np.testing.assert_array_equal(pristine.body_inertia, model0.body_inertia)
  assert arm_spec.compiler.inertiafromgeom == 0


@pytest.mark.parametrize(
    "inertia_type",
    [parameter.InertiaType.Mass, parameter.InertiaType.MassIpos],
)
def test_body_inertia_param_build_compiles_once(
    oscillator_spec, monkeypatch, inertia_type
):
  """Adopting inferred inertia avoids an extra spec.compile()."""
  model = oscillator_spec.compile()
  params = parameter.ParameterDict()
  params.add(
      model_modifier.body_inertia_param(
          oscillator_spec, model, "mass", inertia_type
      )
  )
  compiles = []
  compile_fn = mujoco.MjSpec.compile

  def counting_compile(spec):
    compiles.append(spec)
    return compile_fn(spec)

  monkeypatch.setattr(mujoco.MjSpec, "compile", counting_compile)
  built = model_modifier.apply_param_modifiers(params, oscillator_spec)

  assert len(compiles) == 1
  np.testing.assert_allclose(built.body("mass").mass, model.body("mass").mass)
  np.testing.assert_allclose(
      built.body("mass").inertia, model.body("mass").inertia
  )


def test_inertiafromgeom_true_raises():
  """inertiafromgeom='true' raises ValueError rather than flipping compiler."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <compiler inertiafromgeom="true"/>
    <worldbody>
      <body name="body">
        <joint name="j" type="hinge"/>
        <geom size="0.1"/>
      </body>
    </worldbody>
  </mujoco>
  """)
  model = spec.compile()
  with pytest.raises(ValueError):
    model_modifier.body_inertia_param(spec, model, "body")


def test_fullinertia_scaling():
  """Scaling mass or inertia on a fullinertia body scales fullinertia."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <worldbody>
      <body name="body">
        <joint name="j" type="hinge"/>
        <inertial pos="0 0 0" mass="2"
            fullinertia="0.2 0.3 0.4 0.01 0.02 0.03"/>
      </body>
    </worldbody>
  </mujoco>
  """)
  model0 = spec.compile()

  scaled_mass = model_modifier.apply_body_mass_ipos(
      spec.copy(), "body", mass=4.0, rot_inertia_scale=True
  ).compile()
  np.testing.assert_allclose(scaled_mass.body("body").mass, [4.0])
  np.testing.assert_allclose(
      scaled_mass.body("body").inertia, 2.0 * model0.body("body").inertia
  )

  scaled_rot = model_modifier.scale_body_inertia(
      spec.copy(), "body", 3.0
  ).compile()
  np.testing.assert_allclose(
      scaled_rot.body("body").inertia, 3.0 * model0.body("body").inertia
  )


def test_adopt_inertial_alignfree_parity():
  """Adopting implicit inertial under alignfree='true' preserves COM/inertia."""
  spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <compiler alignfree="true"/>
    <worldbody>
      <body name="body" pos="0 0 1">
        <freejoint/>
        <geom pos="0.2 0.1 -0.05" size="0.1" mass="2"/>
      </body>
    </worldbody>
  </mujoco>
  """)
  model0 = spec.compile()
  params = parameter.ParameterDict()
  params.add(
      model_modifier.body_inertia_param(
          spec, model0, "body", parameter.InertiaType.MassIpos
      )
  )
  assert not spec.body(
      "body"
  ).explicitinertial  # Caller's spec stays untouched.
  np.testing.assert_allclose(
      params["body_inertia"].value[1:4], [0.2, 0.1, -0.05]
  )
  rebuilt = model_modifier.apply_param_modifiers(params, spec)
  for attr in ("mass", "pos", "quat", "ipos", "inertia"):
    np.testing.assert_allclose(
        getattr(rebuilt.body("body"), attr),
        getattr(model0.body("body"), attr),
    )
  np.testing.assert_allclose(rebuilt.qpos0, model0.qpos0)

  # Explicit inertial under alignfree='true' also keeps pre-alignment ipos.
  explicit_spec = mujoco.MjSpec.from_string("""
  <mujoco>
    <compiler alignfree="true"/>
    <worldbody>
      <body name="body" pos="0 0 1">
        <freejoint/>
        <inertial pos="0.2 0.1 -0.05" mass="2" diaginertia="0.1 0.2 0.3"/>
      </body>
    </worldbody>
  </mujoco>
  """)
  explicit_param = model_modifier.body_inertia_param(
      explicit_spec,
      explicit_spec.compile(),
      "body",
      parameter.InertiaType.MassIpos,
  )
  np.testing.assert_allclose(explicit_param.value[1:4], [0.2, 0.1, -0.05])


def test_pi_from_body_and_theta_edge_cases():
  """pi_from_body compiles unaligned; theta rejects inertiafromgeom='true'."""
  spec_q = mujoco.MjSpec.from_string("""
  <mujoco>
    <compiler alignfree="true"/>
    <worldbody>
      <body name="b" pos="0 0 1">
        <freejoint/>
        <inertial pos="0.1 0.2 -0.05" quat="2 0 0 0" mass="2"
            diaginertia="0.3 0.2 0.15"/>
      </body>
    </worldbody>
  </mujoco>
  """)
  pi_q = model_modifier.pi_from_body(spec_q, "b")
  np.testing.assert_allclose(pi_q[1:4] / pi_q[0], [0.1, 0.2, -0.05])
  applied = model_modifier.apply_body_theta_inertia(
      spec_q.copy(),
      "b",
      model_modifier.theta_from_pseudoinertia(
          model_modifier.pseudoinertia_from_pi(pi_q)
      ),
  ).compile()
  ref = spec_q.compile()
  applied_b = applied.body("b")
  ref_b = ref.body("b")
  np.testing.assert_allclose(applied_b.pos, ref_b.pos)
  np.testing.assert_allclose(
      model_modifier.inertia_to_fullinertia(applied_b.iquat, applied_b.inertia),
      model_modifier.inertia_to_fullinertia(ref_b.iquat, ref_b.inertia),
  )

  spec_no = mujoco.MjSpec.from_string("""
  <mujoco>
    <compiler inertiafromgeom="false"/>
    <worldbody>
      <body name="b"><joint type="hinge"/><geom size="0.1"/></body>
    </worldbody>
  </mujoco>
  """)
  with pytest.raises(ValueError):
    model_modifier.pi_from_body(spec_no, "b")
  with pytest.raises(ValueError, match="no inertial definition"):
    model_modifier.scale_body_inertia(spec_no.copy(), "b", 2.0)
  for kwargs in (
      {"mass": 2.0},
      {"ipos": np.zeros(3)},
      {"mass": 2.0, "ipos": np.zeros(3)},
      {},
  ):
    with pytest.raises(ValueError, match="no inertial definition"):
      model_modifier.apply_body_mass_ipos(spec_no.copy(), "b", **kwargs)
  theta_init = model_modifier.apply_body_theta_inertia(
      spec_no.copy(), "b", np.zeros(10)
  ).compile()
  np.testing.assert_allclose(theta_init.body("b").mass, [1.0])
  np.testing.assert_allclose(theta_init.body("b").inertia, [2.0, 2.0, 2.0])

  spec_no_static = mujoco.MjSpec.from_string("""
  <mujoco>
    <compiler inertiafromgeom="false"/>
    <worldbody><body name="b"><geom size="0.1"/></body></worldbody>
  </mujoco>
  """)
  static_model = spec_no_static.compile()
  for itype in (
      model_modifier.InertiaType.Mass,
      model_modifier.InertiaType.MassIpos,
  ):
    with pytest.raises(ValueError, match="no inertial definition"):
      model_modifier.body_inertia_param(
          spec_no_static, static_model, "b", itype
      )

  spec_true = mujoco.MjSpec.from_string("""
  <mujoco>
    <compiler inertiafromgeom="true"/>
    <worldbody>
      <body name="b"><joint type="hinge"/><geom size="0.1"/></body>
    </worldbody>
  </mujoco>
  """)
  with pytest.raises(ValueError):
    model_modifier.apply_body_theta_inertia(spec_true, "b", np.zeros(10))


def test_body_inertia_param_rejects_nominal_mismatch():
  """Rejects specs where applying the nominal diverges from the model."""
  spec_iframe = mujoco.MjSpec.from_string("""
  <mujoco>
    <worldbody>
      <body name="b">
        <joint type="hinge"/>
        <frame pos="0.1 0.2 0" euler="0 0 30">
          <inertial pos="0.05 0 0" mass="2" diaginertia="0.1 0.2 0.25"/>
        </frame>
      </body>
    </worldbody>
  </mujoco>
  """)
  model_iframe = spec_iframe.compile()
  with pytest.raises(ValueError, match="does not match compiled model"):
    model_modifier.body_inertia_param(
        spec_iframe,
        model_iframe,
        "b",
        inertia_type=model_modifier.InertiaType.Pseudo,
    )

  spec_scaled = mujoco.MjSpec.from_string("""
  <mujoco>
    <worldbody>
      <frame massscale="2">
        <body name="b">
          <joint type="hinge"/>
          <inertial pos="0 0 0" mass="1.5" diaginertia="0.1 0.2 0.3"/>
        </body>
      </frame>
    </worldbody>
  </mujoco>
  """)
  model_scaled = spec_scaled.compile()
  with pytest.raises(ValueError, match="does not match compiled model"):
    model_modifier.body_inertia_param(
        spec_scaled,
        model_scaled,
        "b",
        inertia_type=model_modifier.InertiaType.Mass,
    )
