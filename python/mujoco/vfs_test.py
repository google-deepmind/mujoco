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
import sys
import textwrap
import threading

from absl.testing import absltest
import mujoco


SIMPLE_XML = b"<mujoco/>"

XML_WITH_MESH = textwrap.dedent("""\
    <mujoco>
      <asset>
        <mesh name="box" file="box.obj"/>
      </asset>
      <worldbody>
        <body>
          <geom type="mesh" mesh="box"/>
        </body>
      </worldbody>
    </mujoco>
""").encode()

BOX_OBJ = textwrap.dedent("""\
    v -1 -1 -1
    v  1 -1 -1
    v  1  1 -1
    v -1  1 -1
    v -1 -1  1
    v  1 -1  1
    v  1  1  1
    v -1  1  1
    f 1 2 3 4
    f 5 8 7 6
    f 1 5 6 2
    f 2 6 7 3
    f 3 7 8 4
    f 4 8 5 1
""").encode()


class VfsLifecycleTest(absltest.TestCase):

  def test_create_and_close(self):
    vfs = mujoco.MjVfs()
    vfs.close()

  def test_context_manager(self):
    with mujoco.MjVfs() as vfs:
      self.assertIsNotNone(vfs)

  def test_double_close_is_safe(self):
    vfs = mujoco.MjVfs()
    vfs.close()
    vfs.close()

  def test_operations_after_close_raise(self):
    vfs = mujoco.MjVfs()
    vfs.close()
    with self.assertRaises(RuntimeError):
      vfs["model.xml"] = SIMPLE_XML

  def test_concurrent_close_and_access(self):
    payload = bytes(bytearray(b"x" * 1024))
    base_rc = sys.getrefcount(payload)
    xml = XML_WITH_MESH.decode()
    for i in range(50):
      vfs = mujoco.MjVfs()
      vfs["box.obj"] = bytes(bytearray(BOX_OBJ))
      barrier = threading.Barrier(5)
      errors = []

      def run(fn, b=barrier, errs=errors):
        try:
          b.wait()
          fn()
        except (RuntimeError, KeyError, ValueError):
          pass
        except Exception as exc:  # pylint: disable=broad-exception-caught
          errs.append(exc)

      def delete_if_present(v=vfs):
        if "box.obj" in v:
          del v["box.obj"]

      def set_item(v=vfs, k=f"k{i}"):
        v[k] = payload

      def load_model(v=vfs):
        mujoco.MjModel.from_xml_string(xml, vfs=v)

      threads = [
          threading.Thread(target=run, args=(vfs.close,)),
          threading.Thread(target=run, args=(vfs.close,)),
          threading.Thread(target=run, args=(set_item,)),
          threading.Thread(target=run, args=(delete_if_present,)),
          threading.Thread(target=run, args=(load_model,)),
      ]
      for t in threads:
        t.start()
      for t in threads:
        t.join()
      self.assertEmpty(errors)
      with self.assertRaises(RuntimeError):
        _ = "box.obj" in vfs
    self.assertEqual(sys.getrefcount(payload), base_rc)


class VfsBufferTest(absltest.TestCase):

  def test_add_buffer(self):
    with mujoco.MjVfs() as vfs:
      vfs["model.xml"] = SIMPLE_XML
      self.assertIn("model.xml", vfs)

  def test_add_duplicate_raises(self):
    with mujoco.MjVfs() as vfs:
      vfs["model.xml"] = SIMPLE_XML
      with self.assertRaises(ValueError):
        vfs["model.xml"] = SIMPLE_XML

  def test_delete_buffer(self):
    with mujoco.MjVfs() as vfs:
      vfs["model.xml"] = SIMPLE_XML
      self.assertIn("model.xml", vfs)
      del vfs["model.xml"]
      self.assertNotIn("model.xml", vfs)

  def test_delete_missing_raises(self):
    with mujoco.MjVfs() as vfs:
      with self.assertRaises(KeyError):
        del vfs["nonexistent"]

  def test_contains_missing(self):
    with mujoco.MjVfs() as vfs:
      self.assertNotIn("nonexistent", vfs)

  def test_buffer_protocol_and_mutation_isolation(self):
    ba = bytearray(BOX_OBJ)
    mv = memoryview(SIMPLE_XML)
    with mujoco.MjVfs() as vfs:
      vfs["box.obj"] = ba
      vfs["model.xml"] = mv
      vfs["empty"] = b""
      ba[:] = b"X" * len(ba)
      self.assertIn("empty", vfs)
      model = mujoco.MjModel.from_xml_string(
          XML_WITH_MESH.decode(), vfs=vfs
      )
      self.assertEqual(model.nmesh, 1)

  def test_non_contiguous_buffer_raises(self):
    strided = memoryview(bytearray(16))[::2]
    with mujoco.MjVfs() as vfs:
      with self.assertRaises(ValueError):
        vfs["bad"] = strided

  def test_bytes_refcount_and_duplicate_no_leak(self):
    payload = bytes(bytearray(b"hello world!"))
    base_rc = sys.getrefcount(payload)
    with mujoco.MjVfs() as vfs:
      vfs["a"] = payload
      self.assertEqual(sys.getrefcount(payload), base_rc + 1)
      with self.assertRaises(ValueError):
        vfs["a"] = payload
      self.assertEqual(sys.getrefcount(payload), base_rc + 1)
      del vfs["a"]
      self.assertEqual(sys.getrefcount(payload), base_rc)
      vfs["b"] = payload
      self.assertEqual(sys.getrefcount(payload), base_rc + 1)
    self.assertEqual(sys.getrefcount(payload), base_rc)

  def test_cache_invalidation_on_replaced_bytes(self):
    tetra_obj = (
        b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n"
        b"f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n"
    )
    cache = mujoco.mj_getCache()
    prev_cap = mujoco.mj_getCacheCapacity(cache)
    try:
      mujoco.mj_setCacheCapacity(cache, 1024 * 1024)
      with mujoco.MjVfs() as vfs:
        vfs["box.obj"] = BOX_OBJ
        m1 = mujoco.MjModel.from_xml_string(XML_WITH_MESH.decode(), vfs=vfs)
        self.assertEqual(m1.nmeshvert, 8)
        del vfs["box.obj"]
        vfs["box.obj"] = tetra_obj
        m2 = mujoco.MjModel.from_xml_string(XML_WITH_MESH.decode(), vfs=vfs)
        self.assertEqual(m2.nmeshvert, 4)
        del vfs["box.obj"]
        vfs["box.obj"] = bytearray(BOX_OBJ)
        m3 = mujoco.MjModel.from_xml_string(XML_WITH_MESH.decode(), vfs=vfs)
        self.assertEqual(m3.nmeshvert, 8)
    finally:
      mujoco.mj_setCacheCapacity(cache, prev_cap)

  def test_concurrent_shared_vfs_bytes(self):
    payloads = [bytes(bytearray(f"payload-{i}".encode())) for i in range(4)]
    base_rcs = [sys.getrefcount(p) for p in payloads]
    barrier = threading.Barrier(len(payloads))
    errors = []

    def worker(tid, payload):
      try:
        barrier.wait()
        for step in range(50):
          key = f"t{tid}_{step}"
          vfs[key] = payload
          self.assertIn(key, vfs)
          del vfs[key]
      except BaseException as exc:  # pylint: disable=broad-except
        errors.append(exc)

    with mujoco.MjVfs() as vfs:
      threads = [
          threading.Thread(target=worker, args=(i, p))
          for i, p in enumerate(payloads)
      ]
      for t in threads:
        t.start()
      for t in threads:
        t.join()
    self.assertEmpty(errors)
    self.assertEqual([sys.getrefcount(p) for p in payloads], base_rcs)


class VfsCompileTest(absltest.TestCase):

  def test_compile_simple_model(self):
    with mujoco.MjVfs() as vfs:
      vfs["model.xml"] = SIMPLE_XML
      model = mujoco.MjModel.from_xml_path("model.xml", vfs=vfs)
      self.assertEqual(model.nq, 0)

  def test_compile_model_with_mesh(self):
    with mujoco.MjVfs() as vfs:
      vfs["model.xml"] = XML_WITH_MESH
      vfs["box.obj"] = BOX_OBJ
      model = mujoco.MjModel.from_xml_path("model.xml", vfs=vfs)
      self.assertEqual(model.nmesh, 1)

  def test_spec_from_string_with_vfs(self):
    with mujoco.MjVfs() as vfs:
      vfs["box.obj"] = BOX_OBJ
      spec = mujoco.MjSpec.from_string(XML_WITH_MESH.decode(), vfs=vfs)
      model = spec.compile(vfs=vfs)
      self.assertEqual(model.nmesh, 1)

  def test_from_xml_string_with_vfs(self):
    with mujoco.MjVfs() as vfs:
      vfs["box.obj"] = BOX_OBJ
      model = mujoco.MjModel.from_xml_string(
          XML_WITH_MESH.decode(), vfs=vfs
      )
      self.assertEqual(model.nmesh, 1)

  def test_spec_compile_with_vfs(self):
    with mujoco.MjVfs() as vfs:
      vfs["box.obj"] = BOX_OBJ
      spec = mujoco.MjSpec.from_string(XML_WITH_MESH.decode())
      model = spec.compile(vfs=vfs)
      self.assertEqual(model.nmesh, 1)

  def test_spec_recompile_with_vfs(self):
    with mujoco.MjVfs() as vfs:
      vfs["box.obj"] = BOX_OBJ
      spec = mujoco.MjSpec.from_string(XML_WITH_MESH.decode())
      model1 = spec.compile(vfs=vfs)
      self.assertEqual(model1.ngeom, 1)

      body = spec.worldbody.add_body()
      body.add_geom(size=[1, 0, 0])
      model2 = spec.compile(vfs=vfs)
      self.assertEqual(model2.ngeom, 2)

  def test_long_lived_vfs_without_context(self):
    vfs = mujoco.MjVfs()
    vfs["box.obj"] = BOX_OBJ

    spec = mujoco.MjSpec.from_string(XML_WITH_MESH.decode())
    model1 = spec.compile(vfs=vfs)
    self.assertEqual(model1.nmesh, 1)

    spec.worldbody.add_body().add_geom(size=[1, 0, 0])
    model2 = spec.compile(vfs=vfs)
    self.assertEqual(model2.nmesh, 1)
    self.assertEqual(model2.ngeom, 2)

    vfs.close()

  def test_vfs_and_assets_raises(self):
    with mujoco.MjVfs() as vfs:
      vfs["model.xml"] = SIMPLE_XML
      with self.assertRaises(ValueError):
        mujoco.MjModel.from_xml_string(
            SIMPLE_XML.decode(), assets={"a": b"b"}, vfs=vfs
        )

  def test_backward_compat_assets_dict(self):
    model = mujoco.MjModel.from_xml_string(
        XML_WITH_MESH.decode(), assets={"box.obj": BOX_OBJ}
    )
    self.assertEqual(model.nmesh, 1)


class VfsAttachTest(absltest.TestCase):

  def test_attach_shared_vfs(self):
    child_xml = textwrap.dedent("""\
        <mujoco>
          <asset>
            <mesh name="child_mesh" file="box.obj"/>
          </asset>
          <worldbody>
            <body name="child">
              <geom type="mesh" mesh="child_mesh" size="1 1 1"/>
              <site name="attachment_site"/>
            </body>
          </worldbody>
        </mujoco>
    """)
    parent_xml = textwrap.dedent("""\
        <mujoco>
          <worldbody>
            <body name="parent">
              <site name="mount"/>
            </body>
          </worldbody>
        </mujoco>
    """)

    with mujoco.MjVfs() as vfs:
      vfs["box.obj"] = BOX_OBJ

      parent = mujoco.MjSpec.from_string(parent_xml)
      child = mujoco.MjSpec.from_string(child_xml)
      parent.attach(child, site="mount")
      model = parent.compile(vfs=vfs)
      self.assertEqual(model.nmesh, 1)
      self.assertEmpty(parent.assets)

  def test_attach_no_asset_dict_needed(self):
    child_xml = textwrap.dedent("""\
        <mujoco>
          <worldbody>
            <body name="child">
              <geom size="1"/>
              <site name="child_site"/>
            </body>
          </worldbody>
        </mujoco>
    """)
    parent_xml = textwrap.dedent("""\
        <mujoco>
          <worldbody>
            <body name="parent">
              <site name="mount"/>
            </body>
          </worldbody>
        </mujoco>
    """)

    with mujoco.MjVfs() as vfs:
      parent = mujoco.MjSpec.from_string(parent_xml)
      child = mujoco.MjSpec.from_string(child_xml)
      parent.attach(child, site="mount")
      model = parent.compile(vfs=vfs)
      self.assertGreater(model.nbody, 1)


if __name__ == "__main__":
  absltest.main()
