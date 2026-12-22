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

"""Thread-safety tests for MuJoCo Python bindings.

Validates that the free-threading mutex guards in the bindings work correctly:
- Concurrent access to lazy-initialized indexers and struct lists.
- Concurrent callback setter/getter operations.
- Concurrent MjModel/MjData creation and destruction.
- Re-entrancy safety (no deadlock when __del__ re-enters callback setters).
"""

import copy
import gc
import sys
import threading
import weakref

from absl.testing import absltest
import mujoco


# A model with contacts so data.contact is non-empty after stepping.
_CONTACT_XML = r"""
<mujoco>
  <worldbody>
    <geom type="plane" size="1 1 0.1"/>
    <body pos="0 0 0.05">
      <freejoint/>
      <geom type="sphere" size="0.05"/>
    </body>
  </worldbody>
</mujoco>
"""

_NUM_THREADS = 8
_ITERS_PER_THREAD = 50


class ConcurrentStressTest(absltest.TestCase):
  """Tests concurrent access to bindings under multiple threads."""

  def test_concurrent_indexer_access(self):
    """Concurrent first-access of lazy indexers must not corrupt state."""
    model = mujoco.MjModel.from_xml_string(_CONTACT_XML)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)
    errors = []

    def access_indexers():
      try:
        for _ in range(_ITERS_PER_THREAD):
          # Each of these triggers lazy init on first access.
          _ = model.geom(0)
          _ = data.qpos
          _ = data.xpos
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    threads = [threading.Thread(target=access_indexers)
               for _ in range(_NUM_THREADS)]
    for t in threads:
      t.start()
    for t in threads:
      t.join()
    self.assertEmpty(errors, f"Errors in concurrent indexer access: {errors}")

  def test_concurrent_grouped_view_identity_and_lifetime(self):
    """Concurrent first access to grouped views and fields keeps identity."""
    model = mujoco.MjModel.from_xml_string(_CONTACT_XML)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    barrier = threading.Barrier(_NUM_THREADS)
    seen = [None] * _NUM_THREADS
    errors = []

    def worker(tid):
      try:
        barrier.wait()
        mb = model.body(1)
        mm = mb.mass
        db = data.body(1)
        dx = db.xpos
        seen[tid] = (mb, mm, db, dx)
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    threads = [
        threading.Thread(target=worker, args=(tid,))
        for tid in range(_NUM_THREADS)
    ]
    for t in threads:
      t.start()
    for t in threads:
      t.join()
    self.assertEmpty(errors, f"Errors in grouped view identity: {errors}")
    for tid in range(1, _NUM_THREADS):
      for i in range(len(seen[0])):
        self.assertIs(seen[0][i], seen[tid][i])
    mb, db = seen[0][0], seen[0][2]
    dj = data.joint(0)
    model_ref = weakref.ref(model)
    data_ref = weakref.ref(data)
    seen.clear()
    del worker, threads, data, model
    gc.collect()
    self.assertIsNone(data_ref())
    self.assertIsNone(model_ref())
    self.assertEqual(mb.id, 1)
    self.assertEqual(db.id, 1)
    # Access uncached fields; drop mb first so only model_owner_ keeps m_ alive.
    self.assertAlmostEqual(float(mb.pos[2]), 0.05, places=6)
    del mb
    gc.collect()
    self.assertAlmostEqual(float(db.xquat[0]), 1.0, places=6)
    self.assertEqual(dj.qpos.shape, (7,))
    self.assertAlmostEqual(float(dj.qpos[2]), 0.05, places=6)

  def test_concurrent_struct_list_access(self):
    """Concurrent access to contact struct lists must not crash."""
    model = mujoco.MjModel.from_xml_string(_CONTACT_XML)
    data = mujoco.MjData(model)
    # Step to generate contacts.
    mujoco.mj_step(model, data)
    errors = []

    def access_contacts():
      try:
        for _ in range(_ITERS_PER_THREAD):
          ncon = data.ncon
          if ncon > 0:
            contacts = data.contact[:ncon]
            _ = len(contacts)
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    threads = [threading.Thread(target=access_contacts)
               for _ in range(_NUM_THREADS)]
    for t in threads:
      t.start()
    for t in threads:
      t.join()
    self.assertEmpty(
        errors, f"Errors in concurrent struct list access: {errors}")

  def test_concurrent_callback_set_get(self):
    """Concurrent callback setter/getter calls must not crash or deadlock."""
    errors = []

    def toggle_callback():
      try:
        for i in range(_ITERS_PER_THREAD):
          if i % 2 == 0:
            mujoco.set_mjcb_passive(lambda m, d: None)
          else:
            mujoco.set_mjcb_passive(None)
          _ = mujoco.get_mjcb_passive()
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    threads = [threading.Thread(target=toggle_callback)
               for _ in range(_NUM_THREADS)]
    for t in threads:
      t.start()
    for t in threads:
      t.join()
    # Clean up.
    mujoco.set_mjcb_passive(None)
    self.assertEmpty(
        errors, f"Errors in concurrent callback set/get: {errors}")

  def test_concurrent_mjcb_control_and_exception(self):
    """Concurrent mjcb_control preserves wrapper identity and exceptions."""
    model = mujoco.MjModel.from_xml_string(_CONTACT_XML)
    datas = [mujoco.MjData(model) for _ in range(_NUM_THREADS)]
    tls = threading.local()
    barrier = threading.Barrier(_NUM_THREADS)
    errors = []

    def cb(m, d):
      if m is not model or d is not tls.data:
        raise AssertionError("wrapper identity mismatch")
      if tls.should_raise:
        raise ValueError("expected-cb-error")

    def worker(tid):
      tls.data = datas[tid]
      tls.should_raise = False
      try:
        barrier.wait()
        for i in range(_ITERS_PER_THREAD):
          if i % 10 == 0 and tid % 2 == 1:
            tls.should_raise = True
            try:
              mujoco.mj_step(model, tls.data)
              errors.append(AssertionError("missed expected callback error"))
            except ValueError as e:
              if "expected-cb-error" not in str(e):
                errors.append(e)
            tls.should_raise = False
          else:
            mujoco.mj_step(model, tls.data)
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    mujoco.set_mjcb_control(cb)
    try:
      threads = [
          threading.Thread(target=worker, args=(tid,))
          for tid in range(_NUM_THREADS)
      ]
      for t in threads:
        t.start()
      for t in threads:
        t.join()
    finally:
      mujoco.set_mjcb_control(None)
    self.assertEmpty(
        errors, f"Errors in concurrent mjcb_control: {errors}")

  def test_callback_fallback_and_nested_context(self):
    """Unwrapped callbacks use the fallback lookup; nested calls stack TLS."""
    model = mujoco.MjModel.from_xml_string(_CONTACT_XML)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    calls = []
    should_raise = False

    def passive_cb(m, d):
      calls.append((m is model, d is data))
      if should_raise:
        raise ValueError("passive-cb-error")

    mujoco.set_mjcb_passive(passive_cb)
    try:
      # Warm up capsule/type caches and verify refcount balance via mj_passive
      # (not wrapped by ActiveCallbackContext).
      mujoco.mj_passive(model, data)
      rc_model = sys.getrefcount(model)
      rc_data = sys.getrefcount(data)
      for _ in range(5):
        mujoco.mj_passive(model, data)
      self.assertEqual(sys.getrefcount(model), rc_model)
      self.assertEqual(sys.getrefcount(data), rc_data)
      should_raise = True
      for _ in range(3):
        with self.assertRaisesRegex(ValueError, "passive-cb-error"):
          mujoco.mj_passive(model, data)
      gc.collect()
      self.assertEqual(sys.getrefcount(model), rc_model)
      self.assertEqual(sys.getrefcount(data), rc_data)
    finally:
      mujoco.set_mjcb_passive(None)
    self.assertEqual(calls, [(True, True)] * 9)

    # Nested mj_step on a second (model, data) pushes and restores TLS context.
    model2 = mujoco.MjModel.from_xml_string(_CONTACT_XML)
    data2 = mujoco.MjData(model2)
    seen = []

    def control_cb(m, d):
      if d is data:
        seen.append(("outer", m is model))
        if len(seen) == 1:
          mujoco.mj_step(model2, data2)
      elif d is data2:
        seen.append(("inner", m is model2))
      else:
        seen.append(("unexpected", False))

    mujoco.set_mjcb_control(control_cb)
    try:
      mujoco.mj_step(model, data, nstep=2)
    finally:
      mujoco.set_mjcb_control(None)
    self.assertEqual(
        seen, [("outer", True), ("inner", True), ("outer", True)]
    )

    model_ref = weakref.ref(model)
    data_ref = weakref.ref(data)
    del passive_cb, control_cb, data, model
    gc.collect()
    self.assertIsNone(data_ref())
    self.assertIsNone(model_ref())

  def test_concurrent_model_data_lifecycle(self):
    """Concurrent MjModel/MjData creation and destruction must not crash."""
    errors = []

    def create_destroy():
      try:
        for _ in range(_ITERS_PER_THREAD):
          m = mujoco.MjModel.from_xml_string(_CONTACT_XML)
          d = mujoco.MjData(m)
          mujoco.mj_step(m, d)
          del d
          del m
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    threads = [threading.Thread(target=create_destroy)
               for _ in range(_NUM_THREADS)]
    for t in threads:
      t.start()
    for t in threads:
      t.join()
    self.assertEmpty(
        errors, f"Errors in concurrent model/data lifecycle: {errors}")

  def test_concurrent_copy_mjdata(self):
    """Concurrent copy.copy(d) must safely synchronize MjDataRawPointerMap."""
    model = mujoco.MjModel.from_xml_string(_CONTACT_XML)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)
    barrier = threading.Barrier(_NUM_THREADS)
    errors = []

    def worker():
      try:
        barrier.wait()
        for _ in range(_ITERS_PER_THREAD):
          d2 = copy.copy(data)
          self.assertEqual(d2.time, data.time)
          del d2
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    threads = [threading.Thread(target=worker) for _ in range(_NUM_THREADS)]
    for t in threads:
      t.start()
    for t in threads:
      t.join()
    self.assertEmpty(errors, f"Errors in concurrent copy.copy(d): {errors}")

  def test_concurrent_contact_bucket_growth_and_slice_identity(self):
    """Concurrent indexing/slicing across bucket boundaries must stay safe."""
    spheres = "\n".join(
        f'<body pos="{i * 0.25} 0 0.04"><freejoint/>'
        '<geom type="sphere" size="0.05"/></body>'
        for i in range(40)
    )
    model = mujoco.MjModel.from_xml_string(
        f'<mujoco><worldbody><geom type="plane" size="20 20 0.1"/>'
        f"{spheres}</worldbody></mujoco>"
    )
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)
    ncon = data.ncon
    self.assertGreaterEqual(ncon, 32)
    barrier = threading.Barrier(_NUM_THREADS)
    seen = [None] * _NUM_THREADS
    errors = []

    def worker(tid):
      try:
        barrier.wait()
        items = [data.contact[i] for i in range(ncon - 1, -1, -1)]
        sl = data.contact[:ncon]
        for i in range(ncon):
          self.assertIs(sl[i], data.contact[i])
        seen[tid] = items
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    threads = [
        threading.Thread(target=worker, args=(tid,))
        for tid in range(_NUM_THREADS)
    ]
    for t in threads:
      t.start()
    for t in threads:
      t.join()
    self.assertEmpty(errors, f"Errors in concurrent contact growth: {errors}")
    for tid in range(1, _NUM_THREADS):
      for a, b in zip(seen[0], seen[tid]):
        self.assertIs(a, b)

  def test_concurrent_solver_list_lazy_init(self):
    """Concurrent first-access of lazy d.solver must preserve identity."""
    model = mujoco.MjModel.from_xml_string(_CONTACT_XML)
    data = mujoco.MjData(model)
    barrier = threading.Barrier(_NUM_THREADS)
    results = [None] * _NUM_THREADS
    errors = []

    def worker(tid):
      try:
        barrier.wait()
        results[tid] = (data.solver[0], data.solver[16], data.solver[63])
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    threads = [
        threading.Thread(target=worker, args=(tid,))
        for tid in range(_NUM_THREADS)
    ]
    for t in threads:
      t.start()
    for t in threads:
      t.join()
    self.assertEmpty(errors, f"Errors in concurrent solver init: {errors}")
    for tid in range(1, _NUM_THREADS):
      self.assertEqual(
          [id(x) for x in results[0]], [id(x) for x in results[tid]]
      )


class ReentrancyTest(absltest.TestCase):
  """Tests that mutexes don't deadlock when __del__ re-enters setters."""

  def test_callback_setter_from_del(self):
    """Setting a callback whose __del__ re-enters the setter must not hang."""

    class ReentrantCallback:
      """A callable whose destructor re-enters the callback setter."""

      def __call__(self, m, d):
        pass

      def __del__(self):
        # When this object is destroyed by set_mjcb_passive(None) or by
        # being replaced, __del__ will try to set the callback again.
        # This must not deadlock.
        try:
          mujoco.set_mjcb_passive(None)
        except Exception:  # pylint: disable=broad-except
          pass  # Swallow — we just want to verify no deadlock.

    mujoco.set_mjcb_passive(ReentrantCallback())
    # This replaces the callback → drops last ref → triggers __del__ →
    # re-enters set_mjcb_passive. Must complete without hanging.
    mujoco.set_mjcb_passive(None)

    # If we get here, no deadlock occurred.
    self.assertIsNone(mujoco.get_mjcb_passive())

  def test_callback_replacement_from_del(self):
    """Replacing a callback whose __del__ sets a new callback must not hang."""

    class ChainedCallback:
      """A callable whose destructor sets a different callback."""

      def __call__(self, m, d):
        pass

      def __del__(self):
        try:
          mujoco.set_mjcb_passive(lambda m, d: None)
        except Exception:  # pylint: disable=broad-except
          pass

    mujoco.set_mjcb_passive(ChainedCallback())
    # Replace with a plain lambda — old ChainedCallback.__del__ fires.
    mujoco.set_mjcb_passive(lambda m, d: None)

    # Clean up.
    cb = mujoco.get_mjcb_passive()
    self.assertIsNotNone(cb)
    mujoco.set_mjcb_passive(None)


class ErrorInitTest(absltest.TestCase):
  """Tests concurrent ErrorBase::GetPyExc initialization alongside GC."""

  def test_concurrent_fatal_error_with_gc(self):
    """Concurrent first FatalError across threads with GC must not deadlock."""
    import gc  # pylint: disable=g-import-not-at-top

    model = mujoco.MjModel.from_xml_string(_CONTACT_XML)
    datas = [mujoco.MjData(model) for _ in range(_NUM_THREADS)]
    barrier = threading.Barrier(_NUM_THREADS + 1)
    stop = threading.Event()
    errors = []

    def gc_loop():
      barrier.wait()
      while not stop.is_set():
        gc.collect()
        stop.wait(0.001)

    def worker(tid):
      try:
        barrier.wait()
        for _ in range(50):
          try:
            mujoco._functions._realloc_con_efc(datas[tid], 10**8, 10**8)
            errors.append(AssertionError("expected FatalError"))
          except mujoco.FatalError as exc:
            if type(exc) is not mujoco.FatalError:  # pylint: disable=unidiomatic-typecheck
              errors.append(AssertionError(f"unexpected type: {type(exc)}"))
      except Exception as e:  # pylint: disable=broad-except
        errors.append(e)

    gc_thread = threading.Thread(target=gc_loop)
    threads = [
        threading.Thread(target=worker, args=(tid,))
        for tid in range(_NUM_THREADS)
    ]
    gc_thread.start()
    for t in threads:
      t.start()
    for t in threads:
      t.join()
    stop.set()
    gc_thread.join()
    self.assertEmpty(errors, f"Errors in concurrent FatalError init: {errors}")


if __name__ == "__main__":
  absltest.main()
