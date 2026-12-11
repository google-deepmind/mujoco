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
"""Deterministic tests for code snippets and engine claims in SKILL.md."""

import pathlib
import re
import tempfile

from absl.testing import absltest
import mujoco
import numpy as np

# Keep symlink path in runfiles intact (do not call .resolve()).
_SKILL_MD = pathlib.Path(__file__).parent.parent / 'SKILL.md'


def _fenced_blocks(lang: str) -> list[str]:
  text = _SKILL_MD.read_text(encoding='utf-8')
  pattern = rf'^```{lang}\n(.*?)^```$'
  return re.findall(pattern, text, flags=re.MULTILINE | re.DOTALL)


def _sliver_sheet(angle_deg: float, shear: float = 0.0) -> mujoco.MjModel:
  """Returns 300 separate triangles which all have the given smallest angle."""
  rng = np.random.default_rng(0)
  angle, points = np.radians(angle_deg), []
  for _ in range(300):
    base, side = 0.01 * (1 + rng.random()), 0.01 * (0.5 + rng.random())
    tri = np.array(
        [[0, 0], [base, 0], [side * np.cos(angle), side * np.sin(angle)]]
    )
    turn = rng.random() * 2 * np.pi
    rot = np.array(
        [[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]]
    )
    points.append(tri @ rot.T + rng.random(2))
  points = np.concatenate(points)
  point = ' '.join(f'{x:.17g} {y:.17g} 0' for x, y in points)
  texcoord = ' '.join(f'{x:.9g} {y:.9g}' for x, y in points)
  element = ' '.join(str(i) for i in range(len(points)))
  return mujoco.MjModel.from_xml_string(f"""<mujoco>
    <worldbody>
      <flexcomp name="s" type="direct" dim="2" radius="1e-5" mass="1"
                point="{point}" element="{element}" texcoord="{texcoord}">
        <contact contype="0" conaffinity="0" selfcollide="none"/>
        <elasticity young="1e5" poisson="0.3" thickness="0.001"
                    elastic2d="stretch" shear="{shear}"/>
        <edge equality="false"/>
      </flexcomp>
    </worldbody>
  </mujoco>""")


class SkillClaimsTest(absltest.TestCase):

  def test_all_xml_snippets_compile_and_step(self):
    xml_blocks = _fenced_blocks('xml')
    self.assertGreaterEqual(len(xml_blocks), 6)
    for idx, xml in enumerate(xml_blocks):
      with self.subTest(snippet=idx):
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        if 'model="compliant_pad"' in xml:
          mujoco.mj_step(model, data, 100)
          self.assertGreater(data.ncon, 0)
        elif 'model="clamped_cable"' in xml:
          # Verify v1 sits at mount (x = 0) and v16 sits at slider (x = 0.6).
          mujoco.mj_forward(model, data)
          self.assertAlmostEqual(float(data.flexvert_xpos[1, 0]), 0.0, places=6)
          self.assertAlmostEqual(
              float(data.flexvert_xpos[16, 0]), 0.6, places=6
          )
          data.ctrl[0] = 0.005
          mujoco.mj_step(model, data, 250)
          self.assertGreater(float(data.xpos[model.body('slider').id, 0]), 0.35)
          twist = float(data.joint('cable_twist').qpos[0])
          self.assertBetween(twist, 0.8, 3.0)
        elif 'model="soft_and_plastic"' in xml:
          mujoco.mj_step(model, data, 150)
          self.assertGreater(float(np.max(np.abs(data.plastic))), 0.0)
        elif 'model="adhesive_tape"' in xml:
          min_lam = 0.0
          for _ in range(100):
            mujoco.mj_step(model, data)
            min_lam = min(min_lam, float(np.min(data.flexvert_lambda)))
          # Active tensile adhesion yields negative flexvert_lambda on peel.
          self.assertLess(min_lam, 0.0)
          # Right tail stays bonded to the plate while the left tab lifts.
          self.assertGreater(float(data.flexvert_xpos[0, 2]), 0.03)
          self.assertLess(float(data.flexvert_xpos[-1, 2]), 0.023)
        else:
          mujoco.mj_step(model, data, 5)
        self.assertEqual(
            data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number, 0
        )
        self.assertTrue(np.all(np.isfinite(data.flexvert_xpos)))

  def test_all_python_snippets_execute(self):
    py_blocks = _fenced_blocks('python')
    self.assertGreaterEqual(len(py_blocks), 2)
    for idx, code in enumerate(py_blocks):
      with self.subTest(snippet=idx):
        if 'point_attr' in code and 'import mujoco' not in code:
          ns = {'np': np, 'a': 0.2, 'nx': 7, 'ny': 8}
          exec(code, ns)  # pylint: disable=exec-used
          xml = f"""<mujoco>
            <option timestep="0.002" integrator="discrete" solver="Newton"/>
            <worldbody>
              <flexcomp name="plate" type="direct" dim="2" radius="0.001"
                        mass="0.1" point="{ns['point_attr']}"
                        element="{ns['elem_attr']}">
                <pin id="0"/>
                <elasticity young="1e6" poisson="0.3" thickness="0.002"
                            elastic2d="both" damping="0.01"/>
                <contact selfcollide="none"/>
              </flexcomp>
            </worldbody>
          </mujoco>"""
          model = mujoco.MjModel.from_xml_string(xml)
          self.assertGreater(model.nflexelem, 0)
        else:
          ns = {}
          exec(code, ns)  # pylint: disable=exec-used
          self.assertIsInstance(ns['model'], mujoco.MjModel)

  def test_interpolated_dim_and_elastic2d_are_independent(self):
    for dim in (2, 3):
      for elastic2d, expect_shell in (('none', False), ('bend', True)):
        thick = 'thickness="0.01"' if expect_shell else ''
        xml = f"""<mujoco>
          <option integrator="discrete"/>
          <worldbody>
            <flexcomp name="f" type="box" dim="{dim}" dof="trilinear"
                      count="4 4 4" cellcount="2 2 2" spacing="0.04 0.04 0.04"
                      pos="0 0 0.2" radius="0.002" mass="0.2">
              <elasticity young="1e5" poisson="0.2"
                          elastic2d="{elastic2d}" {thick}/>
              <contact selfcollide="none"/>
            </flexcomp>
          </worldbody>
        </mujoco>"""
        model = mujoco.MjModel.from_xml_string(xml)
        self.assertEqual(int(model.flex_dim[0]), dim)
        if expect_shell:
          self.assertLess(int(model.flex_interp[0]), 0)
          # Shrink-wrapped shell cage creates boundary nodes only (26 for 2x2x2,
          # omitting the 1 interior node of the 3x3x3 lattice).
          self.assertEqual(int(model.flex_nodenum[0]), 26)
        else:
          self.assertGreater(int(model.flex_interp[0]), 0)
          self.assertEqual(int(model.flex_nodenum[0]), 27)
          center_body = int(model.flex_nodebodyid[1 * 9 + 1 * 3 + 1])
          self.assertGreater(int(model.body_dofnum[center_body]), 0)

    # Standalone continuum shell requires elastic2d='both' for membrane stretch;
    # elastic2d='bend' without strain equalities collapses under load.
    def shell_load_z(elastic2d: str) -> float:
      xml = f"""<mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton"/>
        <worldbody>
          <geom type="plane" size="1 1 0.1" solref="0.004 1"/>
          <flexcomp name="c" type="grid" dim="3" dof="trilinear" count="7 7 7"
                    cellcount="2 2 2" spacing="0.02 0.02 0.02" pos="0 0 0.062"
                    radius="0.002" mass="0.3">
            <elasticity young="8e4" poisson="0.25" thickness="0.004"
                        elastic2d="{elastic2d}"/>
            <contact selfcollide="none" solref="0.004 1"/>
          </flexcomp>
          <body name="load" pos="0 0 0.16">
            <freejoint/>
            <geom type="sphere" size="0.03" mass="0.25" solref="0.004 1"/>
          </body>
        </worldbody>
      </mujoco>"""
      m = mujoco.MjModel.from_xml_string(xml)
      d = mujoco.MjData(m)
      mujoco.mj_step(m, d, 400)
      return float(d.body('load').xpos[2])

    self.assertGreater(shell_load_z('both'), 0.06)
    self.assertLess(shell_load_z('bend'), 0.045)

    # Flat 2D sheet has a degenerate 3D bounding box for volumetric lattices.
    for dof in ('trilinear', 'quadratic'):
      flat_xml = f"""<mujoco>
        <option integrator="discrete"/>
        <worldbody>
          <flexcomp name="flat" type="grid" dim="2" dof="{dof}" count="5 5 1"
                    cellcount="2 2 1" spacing="0.05 0.05 0.05" radius="0.002">
            <elasticity young="1e5" elastic2d="none"/>
          </flexcomp>
        </worldbody>
      </mujoco>"""
      with self.assertRaisesRegex(ValueError, 'R0 is not orthonormal'):
        mujoco.MjModel.from_xml_string(flat_xml)

    # dof='quadratic' is volume-only; shell elastic2d requires dof='trilinear'.
    quad_shell_xml = """<mujoco>
      <option integrator="discrete"/>
      <worldbody>
        <flexcomp name="qshell" type="box" dim="3" dof="quadratic"
                  count="4 4 4" cellcount="2 2 2" spacing="0.04 0.04 0.04"
                  pos="0 0 0.2" radius="0.002" mass="0.2">
          <elasticity young="1e5" thickness="0.01" elastic2d="both"/>
        </flexcomp>
      </worldbody>
    </mujoco>"""
    with self.assertRaisesRegex(
        ValueError, "dof='quadratic' is not supported with elastic2d"
    ):
      mujoco.MjModel.from_xml_string(quad_shell_xml)

  def test_effsolve_follows_solver_and_exact_on_rods_and_2d(self):
    # 1D rod and non-interpolated 2D flex use exact sparse Cholesky (1 iter).
    rod_xml = """<mujoco>
      <option timestep="0.01" integrator="discrete" iterations="1"
              tolerance="1e-8"/>
      <worldbody>
        <body name="m">
          <flexcomp name="r" type="grid" dim="1" count="9 1 1"
                    spacing="0.05 1 1" radius="0.005" mass="0.05">
            <pin id="0 1"/>
            <elasticity young="1e8" section="circle"/>
            <contact contype="0" conaffinity="0" selfcollide="none"/>
          </flexcomp>
        </body>
      </worldbody>
    </mujoco>"""
    m_rod = mujoco.MjModel.from_xml_string(rod_xml)
    d_rod = mujoco.MjData(m_rod)
    mujoco.mj_step(m_rod, d_rod)
    self.assertEqual(d_rod.warning[mujoco.mjtWarning.mjWARN_INERTIA].number, 0)

    for elastic2d, iters in (('stretch', 1), ('both', 15)):
      cloth_xml = f"""<mujoco>
        <size memory="4M"/>
        <option timestep="0.01" integrator="discrete" iterations="{iters}"
                tolerance="1e-8"/>
        <worldbody>
          <flexcomp name="c" type="grid" dim="2" count="5 5 1"
                    spacing="0.05 0.05 0.05" radius="0.002" mass="0.1">
            <pin id="0 4"/>
            <elasticity young="1e7" thickness="0.002" elastic2d="{elastic2d}"/>
            <contact contype="0" conaffinity="0" selfcollide="none"/>
          </flexcomp>
        </worldbody>
      </mujoco>"""
      m_cloth = mujoco.MjModel.from_xml_string(cloth_xml)
      d_cloth = mujoco.MjData(m_cloth)
      mujoco.mj_step(m_cloth, d_cloth)
      self.assertEqual(
          d_cloth.warning[mujoco.mjtWarning.mjWARN_CNSTRFULL].number, 0
      )
      self.assertEqual(
          d_cloth.warning[mujoco.mjtWarning.mjWARN_INERTIA].number, 0
      )

    # Stiff 3D trilinear flex: Newton solves directly by Cholesky (0 warnings
    # at iterations=1), while CG iterates via SGS PCG and hits the cap.
    for solver, expect_warn in (('Newton', False), ('CG', True)):
      solid_xml = f"""<mujoco>
        <option timestep="0.01" integrator="discrete" solver="{solver}"
                iterations="1" tolerance="1e-8"/>
        <worldbody>
          <flexcomp name="s" type="grid" dim="3" dof="trilinear" count="5 3 3"
                    cellcount="4 1 1" spacing="0.05 0.02 0.02" radius="0.001"
                    mass="0.05">
            <pin gridrange="0 0 0 0 1 1"/>
            <elasticity young="1e9" poisson="0.4"/>
            <contact contype="0" conaffinity="0" selfcollide="none"/>
          </flexcomp>
        </worldbody>
      </mujoco>"""
      m_solid = mujoco.MjModel.from_xml_string(solid_xml)
      d_solid = mujoco.MjData(m_solid)
      mujoco.mj_step(m_solid, d_solid)
      if expect_warn:
        self.assertGreater(
            d_solid.warning[mujoco.mjtWarning.mjWARN_INERTIA].number, 0
        )
      else:
        self.assertEqual(
            d_solid.warning[mujoco.mjtWarning.mjWARN_INERTIA].number, 0
        )

  def test_refsafe_clamps_equalities_under_euler_and_implicitfast_only(self):
    def edge_aref(integrator: str, timeconst: float) -> float:
      xml = f"""<mujoco>
        <option timestep="0.002" integrator="{integrator}"/>
        <worldbody>
          <flexcomp name="rod" type="grid" dim="1" count="2 1 1"
                    spacing="0.05 1 1" radius="0.002" mass="0.04">
            <pin id="0"/>
            <edge equality="true" solref="{timeconst} 1"/>
            <contact contype="0" conaffinity="0" selfcollide="none"/>
          </flexcomp>
        </worldbody>
      </mujoco>"""
      m = mujoco.MjModel.from_xml_string(xml)
      d = mujoco.MjData(m)
      d.qpos[0] = 1e-4  # Stretch the single edge by 0.1 mm at zero velocity.
      mujoco.mj_forward(m, d)
      return float(abs(d.efc_aref[0]))

    for integ in ('Euler', 'implicitfast'):
      # Below 2 * timestep = 0.004, refsafe clamps timeconst to 0.004.
      self.assertAlmostEqual(
          edge_aref(integ, 0.001), edge_aref(integ, 0.004), places=9
      )
    # Under discrete, equalities skip refsafe (4x smaller timeconst stiffens).
    self.assertGreater(
        edge_aref('discrete', 0.001) / edge_aref('discrete', 0.004), 3.5
    )

  def test_elastic3d_snh_is_mjspec_only_full_3d_discrete(self):
    bad_xml = """<mujoco>
      <option integrator="discrete"/>
      <worldbody>
        <flexcomp name="b" type="grid" dim="3" count="2 2 2"
                  spacing="0.02 0.02 0.02" radius="0.001">
          <elasticity young="1e4" elastic3d="1"/>
        </flexcomp>
      </worldbody>
    </mujoco>"""
    with self.assertRaisesRegex(ValueError, 'elastic3d'):
      mujoco.MjModel.from_xml_string(bad_xml)

    def make_snh(
        dim=3, dof='full', integrator=mujoco.mjtIntegrator.mjINT_DISCRETE
    ):
      spec = mujoco.MjSpec()
      spec.option.integrator = integrator
      holder = spec.worldbody.add_body(name='h')
      flex = holder.make_flex(
          name='b',
          type='grid',
          dim=dim,
          dof=dof,
          count=[3, 3, 1] if dim == 2 else [3, 3, 3],
          cellcount=[1, 1, 1],
          spacing=[0.02, 0.02, 0.02],
          radius=0.001,
      )
      flex.young = 5e4
      flex.poisson = 0.2
      if dim == 2:
        flex.thickness = 0.002
        flex.elastic2d = 3
      flex.elastic3d = 1
      return spec

    spec = make_snh()
    model = spec.compile()
    self.assertNotEqual(float(model.flex_stiffness[21]), 0.0)
    with tempfile.TemporaryDirectory() as tmpdir:
      xml_path = pathlib.Path(tmpdir) / 'model.xml'
      with self.assertRaisesRegex(
          (ValueError, mujoco.FatalError), 'cannot be written to MJCF'
      ):
        spec.to_file(str(xml_path))
      mjb_path = pathlib.Path(tmpdir) / 'model.mjb'
      mujoco.mj_saveModel(model, str(mjb_path), None)
      loaded = mujoco.MjModel.from_binary_path(str(mjb_path))
      self.assertNotEqual(float(loaded.flex_stiffness[21]), 0.0)

    with self.assertRaisesRegex(ValueError, 'non-interpolated 3d flex'):
      make_snh(dof='trilinear').compile()
    with self.assertRaisesRegex(ValueError, 'non-interpolated 3d flex'):
      make_snh(dim=2).compile()
    with self.assertRaisesRegex(ValueError, "integrator='discrete'"):
      make_snh(integrator=mujoco.mjtIntegrator.mjINT_EULER).compile()

  def test_weld_locks_orientation_and_exclude_ignores_flex_contacts(self):
    # Weld to a 3-slide flex vertex body locks world orientation; <exclude> does
    # not filter flex:geom contacts while contype/conaffinity does.
    for con_attr, expect_contacts in (
        ('contype="1" conaffinity="1"', True),
        ('contype="0" conaffinity="0"', False),
    ):
      xml = f"""<mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton"/>
        <worldbody>
          <flexcomp name="r" type="grid" dim="1" count="5 1 1"
                    spacing="0.05 1 1" pos="0.1 0 0.2" radius="0.005"
                    mass="0.05">
            <pin id="0 1"/>
            <edge equality="true" solref="0.002 1"/>
            <elasticity young="2e6" section="circle" damping="0.01"/>
            <contact selfcollide="none"/>
          </flexcomp>
          <body name="tip" pos="0.2 0 0.2">
            <freejoint/>
            <geom type="sphere" size="0.02" mass="0.05" {con_attr}/>
          </body>
        </worldbody>
        <contact><exclude body1="r_4" body2="tip"/></contact>
        <equality><weld body1="r_4" body2="tip" solref="0.002 1"/></equality>
      </mujoco>"""
      m = mujoco.MjModel.from_xml_string(xml)
      d = mujoco.MjData(m)
      mujoco.mj_step(m, d, 20)
      if expect_contacts:
        self.assertGreater(d.ncon, 0)
      else:
        self.assertEqual(d.ncon, 0)
        # Welded tip keeps identity world quaternion despite beam bending.
        np.testing.assert_allclose(
            d.body('tip').xquat, [1, 0, 0, 0], atol=1e-3
        )

  def test_closed_surface_mesh_embeds_as_cut_cell_volume_at_dim2(self):
    # Closed genus-1 square torus surface mesh (16 vertices, 32 triangles).
    torus_obj = '\n'.join([
        'v -0.08 -0.08 -0.04', 'v  0.08 -0.08 -0.04',
        'v  0.08  0.08 -0.04', 'v -0.08  0.08 -0.04',
        'v -0.08 -0.08  0.04', 'v  0.08 -0.08  0.04',
        'v  0.08  0.08  0.04', 'v -0.08  0.08  0.04',
        'v -0.025 -0.025 -0.04', 'v  0.025 -0.025 -0.04',
        'v  0.025  0.025 -0.04', 'v -0.025  0.025 -0.04',
        'v -0.025 -0.025  0.04', 'v  0.025 -0.025  0.04',
        'v  0.025  0.025  0.04', 'v -0.025  0.025  0.04',
        'f 1 2 6', 'f 1 6 5', 'f 2 3 7', 'f 2 7 6',
        'f 3 4 8', 'f 3 8 7', 'f 4 1 5', 'f 4 5 8',
        'f 10 9 13', 'f 10 13 14', 'f 11 10 14', 'f 11 14 15',
        'f 12 11 15', 'f 12 15 16', 'f 9 12 16', 'f 9 16 13',
        'f 5 6 14', 'f 5 14 13', 'f 6 7 15', 'f 6 15 14',
        'f 7 8 16', 'f 7 16 15', 'f 8 5 13', 'f 8 13 16',
        'f 2 1 9', 'f 2 9 10', 'f 3 2 10', 'f 3 10 11',
        'f 4 3 11', 'f 4 11 12', 'f 1 4 12', 'f 1 12 9',
    ])
    with tempfile.TemporaryDirectory() as tmpdir:
      obj_path = pathlib.Path(tmpdir) / 'torus.obj'
      obj_path.write_text(torus_obj, encoding='utf-8')
      # Omitting origin at dim=3 fails; adding origin=[0,0,0] plugs the hole.
      with self.assertRaisesRegex(ValueError, 'origin must be specified'):
        bad = mujoco.MjSpec()
        bad.option.integrator = mujoco.mjtIntegrator.mjINT_DISCRETE
        bad.worldbody.add_body(name='h').make_flex(
            name='ring', type='mesh', dim=3, dof='trilinear',
            cellcount=[2, 2, 1], file=str(obj_path), radius=0.002
        )
      plugged = mujoco.MjSpec()
      plugged.option.integrator = mujoco.mjtIntegrator.mjINT_DISCRETE
      fl_p = plugged.worldbody.add_body(name='h').make_flex(
          name='ring', type='mesh', dim=3, dof='trilinear',
          cellcount=[2, 2, 1], file=str(obj_path), origin=[0, 0, 0],
          radius=0.002
      )
      fl_p.young = 6e4
      m_plugged = plugged.compile()
      self.assertEqual(int(m_plugged.flex_vertnum[0]), 17)

      # dim=2 + elastic2d='none' embeds surface triangles as cut-cell volume.
      spec = mujoco.MjSpec()
      spec.option.integrator = mujoco.mjtIntegrator.mjINT_DISCRETE
      spec.worldbody.add_geom(
          name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1, 1, 0.1]
      )
      holder = spec.worldbody.add_body(name='h', pos=[0, 0, 0.045])
      fl = holder.make_flex(
          name='ring', type='mesh', dim=2, dof='trilinear',
          cellcount=[2, 2, 1], file=str(obj_path), radius=0.002, mass=0.25
      )
      fl.young, fl.poisson, fl.damping = 6e4, 0.3, 0.015
      ball = spec.worldbody.add_body(name='ball', pos=[0, 0, 0.11])
      ball.add_joint(
          name='bz', type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1]
      )
      ball.add_geom(
          type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.045, 0, 0], mass=0.3
      )
      m = spec.compile()
      self.assertEqual(int(m.flex_dim[0]), 2)
      self.assertEqual(int(m.flex_interp[0]), 1)
      d = mujoco.MjData(m)
      mujoco.mj_step(m, d, 200)
      self.assertEqual(d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number, 0)
      self.assertGreater(float(d.body('ball').xpos[2]), 0.06)

  def test_newton_is_force_accurate_while_cg_is_energy_accurate(self):
    tol = 5e-5 if mujoco.MJTNUM_DTYPE == np.float32 else 1e-6

    def run_pad(solver: str) -> tuple[float, float, float, float, float]:
      xml = f"""<mujoco>
        <option timestep="0.002" integrator="discrete" solver="{solver}"
                tolerance="1e-6" iterations="200"/>
        <worldbody>
          <body name="base">
            <flexcomp name="pad" type="grid" dim="3" dof="trilinear"
                      count="10 10 6" cellcount="3 3 2"
                      spacing="0.01333333 0.01333333 0.016" pos="0 0 0.04"
                      radius="0.0015" mass="0.20">
              <pin gridrange="0 0 0 3 3 0"/>
              <elasticity young="6e4" poisson="0.25" damping="0.015"/>
              <contact selfcollide="none" solref="0.004 1"/>
            </flexcomp>
          </body>
          <body name="platen" pos="0 0 0.097">
            <joint name="pz" type="slide" axis="0 0 1" damping="5"/>
            <geom type="cylinder" size="0.045 0.015" mass="1.8"
                  solref="0.004 1"/>
          </body>
        </worldbody>
      </mujoco>"""
      m = mujoco.MjModel.from_xml_string(xml)
      d = mujoco.MjData(m)
      grads, imps, below_cap = [], [], []
      for _ in range(250):
        mujoco.mj_step(m, d)
        niter = int(d.solver_niter[0])
        if d.nefc > 0 and niter > 0:
          stat = d.solver[niter - 1]
          grads.append(float(stat.gradient))
          imps.append(float(stat.improvement))
          below_cap.append(niter < int(m.opt.iterations))
      self.assertGreater(len(grads), 150)
      platen_bottom = float(d.xipos[m.body('platen').id, 2]) - 0.015
      self.assertBetween(platen_bottom, 0.055, 0.081)
      return (
          float(np.median(grads)),
          float(np.mean(np.array(grads) < tol)),
          float(np.mean(np.array(imps) < tol)),
          float(np.mean(below_cap)),
          platen_bottom,
      )

    n_med_grad, n_grad_ok, _, n_below_cap, z_newton = run_pad('Newton')
    cg_med_grad, cg_grad_ok, cg_imp_ok, cg_below_cap, z_cg = run_pad('CG')
    if mujoco.MJTNUM_DTYPE != np.float32:
      self.assertLess(n_med_grad, 1e-12)
    self.assertGreaterEqual(n_grad_ok, 0.95)
    self.assertGreaterEqual(n_below_cap, 0.99)
    self.assertGreater(cg_med_grad, tol)
    self.assertLess(cg_grad_ok, 0.10)
    self.assertGreaterEqual(cg_imp_ok, 0.95)
    self.assertGreaterEqual(cg_below_cap, 0.99)
    self.assertAlmostEqual(z_newton, z_cg, delta=1e-3)

  def test_grid_and_staggered_plates_match_kirchhoff(self):
    if mujoco.MJTNUM_DTYPE == np.float32:
      self.skipTest('Sub-millimeter Kirchhoff plate test requires float64.')
    a, t, e_mod, nu, q = 0.24, 0.003, 1.8e8, 0.30, 5.0
    d_rig = e_mod * t**3 / (12.0 * (1.0 - nu**2))
    w_ref = 0.00406235 * q * a**4 / d_rig

    def plate_err(geom_attrs: str, pin_attr: str) -> float:
      xml = f"""<mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton"
                tolerance="1e-10" gravity="0 0 0"/>
        <worldbody>
          <body name="frame" pos="0 0 0.2">
            <flexcomp name="p" dim="2" {geom_attrs} radius="0.001" mass="0.2">
              {pin_attr}
              <elasticity young="{e_mod}" poisson="{nu}" thickness="{t}"
                          elastic2d="both" damping="0.005"/>
              <contact contype="0" conaffinity="0" selfcollide="none"/>
            </flexcomp>
          </body>
        </worldbody>
      </mujoco>"""
      m = mujoco.MjModel.from_xml_string(xml)
      d = mujoco.MjData(m)
      mujoco.mj_forward(m, d)
      v0 = d.flexvert_xpos.copy()
      dadr = int(m.flex_elemdataadr[0])
      elems = m.flex_elem[dadr : dadr + 3 * int(m.flex_elemnum[0])].reshape(
          -1, 3
      )
      nodal_fz = np.zeros(m.nflexvert)
      for tri in elems:
        p0, p1, p2 = v0[tri[0]], v0[tri[1]], v0[tri[2]]
        area = 0.5 * float(np.linalg.norm(np.cross(p1 - p0, p2 - p0)))
        for vid in tri:
          nodal_fz[vid] -= q * area / 3.0
      for vid, fz in enumerate(nodal_fz):
        bid = int(m.flex_vertbodyid[vid])
        if m.body_weldid[bid] != 0:
          d.xfrc_applied[bid, 2] += fz
      center = int(np.argmin(v0[:, 0] ** 2 + v0[:, 1] ** 2))
      mujoco.mj_step(m, d, 1000)
      w = float(v0[center, 2] - d.flexvert_xpos[center, 2])
      return w / w_ref - 1.0

    sp = a / 16.0
    grid_err = plate_err(
        f'type="grid" count="17 17 1" spacing="{sp} {sp} {sp}"',
        '<pin gridrange="0 0 16 0 0 16 16 16 0 0 0 16 16 0 16 16"/>',
    )
    self.assertLessEqual(abs(grid_err), 0.10)

    py_blocks = _fenced_blocks('python')
    stagger_code = next(c for c in py_blocks if 'point_attr' in c)
    ns = {'np': np, 'a': a, 'nx': 25, 'ny': 29}
    exec(stagger_code, ns)  # pylint: disable=exec-used
    pts = np.fromstring(ns['point_attr'], sep=' ').reshape(-1, 3)
    edge = np.flatnonzero(np.max(np.abs(pts[:, :2]), axis=1) > a / 2 - 1e-6)
    pin_ids = ' '.join(map(str, edge))
    p_attr, e_attr = ns['point_attr'], ns['elem_attr']
    self.assertLessEqual(3 * (len(pts) - len(edge)), 2000)
    stag_err = plate_err(
        f'type="direct" point="{p_attr}" element="{e_attr}"',
        f'<pin id="{pin_ids}"/>',
    )
    self.assertLessEqual(abs(stag_err), 0.05)

  def test_rod_full_segment_clamp_offset_is_exact_in_torsion(self):
    length, radius, shear, torque, n = 0.45, 0.004, 1.0e6, 1.2e-3, 9
    ref = torque * length / (shear * np.pi * radius**4 / 2.0)

    def end_twist_err(full_offset: bool) -> float:
      seg = length / (n - 2) if full_offset else length / (n - 1)
      pos_x = (length - seg) / 2.0 if full_offset else length / 2.0
      xml = f"""<mujoco>
        <option timestep="0.002" integrator="discrete" solver="Newton"
                tolerance="1e-10" gravity="0 0 0"/>
        <worldbody>
          <body name="mount">
            <flexcomp name="rod" type="grid" dim="1" count="{n} 1 1"
                      spacing="{seg:.12g} 1 1" pos="{pos_x:.12g} 0 0"
                      radius="{radius}" mass="0.025">
              <pin id="0 1"/>
              <edge equality="true" solref="0.002 1"/>
              <elasticity young="3e6" shear="{shear}" damping="0.02"
                          section="circle"/>
              <contact contype="0" conaffinity="0" selfcollide="none"/>
            </flexcomp>
          </body>
        </worldbody>
        <actuator><motor name="t" joint="rod_twist" gear="1"/></actuator>
      </mujoco>"""
      m = mujoco.MjModel.from_xml_string(xml)
      self.assertEqual(m.nv, 28)
      d = mujoco.MjData(m)
      d.ctrl[0] = torque
      mujoco.mj_step(m, d, 600)
      return float(d.joint('rod_twist').qpos[0]) / ref - 1.0

    self.assertLess(abs(end_twist_err(True)), 1e-3)
    self.assertAlmostEqual(end_twist_err(False), -1.0 / (n - 1), delta=2e-3)

  def test_shear_makes_2d_membrane_orthotropic_along_texcoord(self):
    young, poisson, eps = 1e5, 0.3, 1e-5
    g_iso = young / (2 * (1 + poisson))

    def sheet(elasticity: str, texcoord: str = '') -> mujoco.MjModel:
      return mujoco.MjModel.from_xml_string(f"""<mujoco>
        <worldbody>
          <flexcomp name="s" type="direct" dim="2" radius="0.001" mass="1"
                    point="0 0 0 1 0 0 1 1 0 0 1 0" element="0 1 2 0 2 3"
                    {texcoord}>
            <contact contype="0" conaffinity="0" selfcollide="none"/>
            <elasticity young="{young}" poisson="{poisson}" thickness="0.01"
                        elastic2d="stretch" {elasticity}/>
            <edge equality="false"/>
          </flexcomp>
        </worldbody>
      </mujoco>""")

    def energy(m: mujoco.MjModel, gradient) -> float:
      d = mujoco.MjData(m)
      mujoco.mj_forward(m, d)
      u = eps * d.flexvert_xpos[:, :2] @ np.asarray(gradient, dtype=float).T
      for v in range(m.nflexvert):
        adr = m.jnt_qposadr[m.body_jntadr[m.flex_vertbodyid[v]]]
        d.qpos[adr : adr + 2] = u[v]
      mujoco.mj_forward(m, d)
      return float(-0.5 * d.qfrc_spring @ d.qpos)

    stretch_x, shear_xy = [[1, 0], [0, 0]], [[0, 1], [0, 0]]
    along_xy = 'texcoord="0 0 1 0 1 1 0 1"'
    along_bias = 'texcoord="0 0 1 -1 2 0 1 1"'  # u = x + y, v = y - x
    iso = sheet('')
    soft = sheet(f'shear="{0.1 * g_iso}"', along_xy)
    bias = sheet(f'shear="{0.1 * g_iso}"', along_bias)

    # Only the shear along the material axes softens, by G / G_iso.
    self.assertAlmostEqual(
        energy(soft, stretch_x) / energy(iso, stretch_x), 1.0, delta=1e-3
    )
    self.assertAlmostEqual(
        energy(soft, shear_xy) / energy(iso, shear_xy), 0.1, delta=1e-3
    )
    # The axes follow texcoord: on the bias, stretching along x softens.
    self.assertLess(energy(bias, stretch_x) / energy(iso, stretch_x), 0.9)
    self.assertAlmostEqual(
        energy(bias, shear_xy) / energy(iso, shear_xy), 1.0, delta=1e-3
    )
    with self.assertRaisesRegex(ValueError, 'requires texcoord'):
      sheet(f'shear="{0.1 * g_iso}"')

  def test_sliver_triangles_exceed_float32_conditioning(self):
    if mujoco.MJTNUM_DTYPE == np.float32:
      self.skipTest('The condition number of the metric requires float64.')

    def unresolved(angle_deg: float, shear: float = 0.0) -> tuple[int, float]:
      m = _sliver_sheet(angle_deg, shear)
      k = m.flex_stiffness.reshape(-1, 21)[:, :6]
      rows, cols = np.triu_indices(3)
      metric = np.zeros((len(k), 3, 3))
      metric[:, rows, cols] = metric[:, cols, rows] = k
      eig = np.linalg.eigvalsh(metric)
      self.assertGreater(eig.min(), 0)  # positive definite in float64
      condition = eig[:, 2] / eig[:, 0]
      # float32 does not resolve the smallest eigenvalue above 1 / epsilon.
      count = int((condition > 1 / np.finfo(np.float32).eps).sum())
      return count, float(np.median(condition))

    count_05, cond_05 = unresolved(0.5)
    count_2, cond_2 = unresolved(2.0)
    # The condition number grows as 1 / angle^4: 4x the angle, 256x smaller.
    self.assertAlmostEqual(cond_05 / cond_2 / 256, 1.0, delta=0.1)
    # Every triangle below ~1 degree, elongated ones up to ~3 degrees.
    self.assertEqual(count_05, 300)
    self.assertEqual(unresolved(1.0)[0], 300)
    self.assertBetween(count_2, 1, 299)
    self.assertGreater(unresolved(3.0)[0], 0)
    self.assertEqual(unresolved(4.0)[0], 0)
    # A soft shear modulus needs better triangles.
    g_iso = 1e5 / (2 * (1 + 0.3))
    self.assertGreater(unresolved(7.0, 0.01 * g_iso)[0], 0)
    self.assertEqual(unresolved(10.0, 0.01 * g_iso)[0], 0)

  def test_compiler_warns_about_sliver_triangles(self):
    def sliver_warnings(angle_deg: float) -> list[str]:
      messages = []
      callback = mujoco.get_mju_user_warning()
      mujoco.set_mju_user_warning(messages.append)
      try:
        _sliver_sheet(angle_deg)
      finally:
        mujoco.set_mju_user_warning(callback)
      return [message for message in messages if 'sliver' in message]

    self.assertEmpty(sliver_warnings(4.0))
    warned = sliver_warnings(0.5)
    self.assertLen(warned, 1)
    self.assertIn('sliver triangles (300 of 300)', warned[0])

  def test_ipc_adhesion_latching_sides_and_release_liner(self):
    def run_patch(
        z0: float,
        gravity_z: float,
        adhesionside: str = 'neg',
        floor_attrs: str = '',
    ) -> tuple[float, float]:
      xml = f"""<mujoco>
        <option integrator="discrete" tolerance="1e-6"
                gravity="0 0 {gravity_z}">
          <flag ipc="enable"/>
        </option>
        <worldbody>
          <geom name="floor" type="plane" size="1 1 0.1" {floor_attrs}/>
          <flexcomp name="patch" type="grid" dim="2" count="3 3 1"
                    spacing="0.02 0.02 0.02" pos="0 0 {z0}" radius="0.001"
                    mass="0.005">
            <elasticity young="1e6" poisson="0.2" thickness="1e-3"
                        elastic2d="both" damping="0.005"/>
            <contact condim="3" selfcollide="none" adhesion="5000" gap="0.005"
                     adhesionside="{adhesionside}"/>
          </flexcomp>
        </worldbody>
      </mujoco>"""
      m = mujoco.MjModel.from_xml_string(xml)
      d = mujoco.MjData(m)
      min_lam = 0.0
      for _ in range(40):
        mujoco.mj_step(m, d)
        min_lam = min(min_lam, float(np.min(d.flexvert_lambda)))
      return float(np.mean(d.flexvert_xpos[:, 2])), min_lam

    # 1. Zero snap-in before touch: hovering within gap (2 mm above standoff)
    # under zero gravity exerts zero pull and keeps flexvert_lambda == 0.
    z_hover, lam_hover = run_patch(z0=0.003, gravity_z=0.0)
    self.assertAlmostEqual(z_hover, 0.003, places=6)
    self.assertEqual(lam_hover, 0.0)

    # 2. Contact latching: touching floor with sticky -n side ('neg') holds
    # against upward pull with negative tensile flexvert_lambda.
    z_stuck, lam_stuck = run_patch(z0=0.001, gravity_z=20.0, adhesionside='neg')
    self.assertLess(z_stuck, 0.0025)
    self.assertLess(lam_stuck, 0.0)

    # 3. adhesionside selectivity: sticky +n side ('pos') does not stick to
    # floor below and lifts cleanly under the same upward acceleration.
    z_pos, lam_pos = run_patch(z0=0.001, gravity_z=20.0, adhesionside='pos')
    self.assertGreater(z_pos, 0.04)
    self.assertGreaterEqual(lam_pos, 0.0)

    # 4. Release liner: higher-priority floor with adhesion="0" overrides flex
    # adhesion and lets the patch lift freely.
    z_liner, lam_liner = run_patch(
        z0=0.001,
        gravity_z=20.0,
        adhesionside='neg',
        floor_attrs='priority="1" adhesion="0"',
    )
    self.assertGreater(z_liner, 0.04)
    self.assertGreaterEqual(lam_liner, 0.0)

    # 5. MjsFlex fields compile into flex_adhesion and flex_adhesionside.
    spec = mujoco.MjSpec()
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_DISCRETE
    spec.option.enableflags |= mujoco.mjtEnableBit.mjENBL_IPC
    fl = spec.worldbody.add_body(name='h').make_flex(
        name='p',
        type='grid',
        dim=2,
        count=[3, 3, 1],
        spacing=[0.02, 0.02, 0.02],
        radius=0.001,
        mass=0.005,
    )
    fl.young, fl.thickness, fl.elastic2d = 1e6, 1e-3, 3
    fl.adhesion, fl.gap, fl.adhesionside = 4000.0, 0.004, 2
    m = spec.compile()
    self.assertEqual(float(m.flex_adhesion[0]), 4000.0)
    self.assertEqual(int(m.flex_adhesionside[0]), 2)


if __name__ == '__main__':
  absltest.main()
