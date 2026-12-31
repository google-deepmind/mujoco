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
"""Local-space triangle meshes for renderers that consume MuJoCo geoms."""

import functools
from typing import NamedTuple

import numpy as np

import mujoco


class Mesh(NamedTuple):
  vertices: np.ndarray
  faces: np.ndarray
  normals: np.ndarray


def triangulate(geom_type, size, *, segments: int = 32) -> Mesh:
  """Returns a shared read-only mesh for a box, finite plane, sphere or capsule.

  Pass model.geom_type[i] and model.geom_size[i]. For infinite planes supply
  explicit positive half-extents in size[:2]. Round shapes have 'segments'
  edges at the equator (multiples of four from 4 to 44, as supported by
  the built-in hemisphere). Apply the geom pose separately when rendering.
  """
  size = tuple(size)
  if len(size) != 3 or not np.all(np.isfinite(size)):
    raise ValueError('Expected three finite geom sizes.')
  if not isinstance(segments, int) or not 4 <= segments <= 44 or segments % 4:
    raise ValueError('segments must be a multiple of four between 4 and 44.')
  return _triangulate(mujoco.mjtGeom(int(geom_type)), size, segments)


@functools.lru_cache(maxsize=128)
def _triangulate(kind, size, segments):
  geom = mujoco.mjtGeom
  if kind in (geom.mjGEOM_PLANE, geom.mjGEOM_BOX):
    plane = kind == geom.mjGEOM_PLANE
    if min(size[:2] if plane else size) <= 0:
      raise ValueError('Half-extents must be positive.')
    # Split vertices at sharp edges so each face has a constant normal.
    axes = np.eye(3)
    normals = axes[2:] if plane else np.vstack((axes, -axes))
    u = np.roll(normals, 1, axis=1)
    v = np.cross(normals, u)
    corners = np.stack((-u - v, u - v, u + v, -u + v), axis=1)
    if not plane:
      corners += normals[:, None, :]
    vertices = corners.reshape(-1, 3) * size
    faces = (
        np.array([[0, 1, 2], [0, 2, 3]])
        + 4 * np.arange(len(normals))[:, None, None]
    )
    mesh = Mesh(vertices, faces.reshape(-1, 3), np.repeat(normals, 4, axis=0))
  elif kind in (geom.mjGEOM_SPHERE, geom.mjGEOM_CAPSULE):
    radius = size[0]
    half_length = size[1] if kind == geom.mjGEOM_CAPSULE else 0
    if radius <= 0 or half_length < 0:
      raise ValueError('Expected positive radius and nonnegative half-length.')
    mesh = _round_mesh(radius, half_length, segments)
  else:
    raise ValueError(f'Unsupported geom type: {kind}')
  for array in mesh:
    array.flags.writeable = False
  return mesh


def _round_mesh(radius, half_length, segments):
  spec = mujoco.MjSpec()
  hemi = spec.add_mesh()
  hemi.make_hemisphere(segments // 4 - 1)
  # Drop the closing disk and mirror the dome, reversing triangle winding.
  top = np.asarray(hemi.uservert).reshape(-1, 3)[:-1]
  faces = np.asarray(hemi.userface).reshape(-1, 3)
  faces = faces[np.all(faces < len(top), axis=1)]
  ring = np.flatnonzero(top[:, 2] == 0)
  bottom = top * [1, 1, -1]
  if half_length:
    normals = np.vstack((top, bottom))
    vertices = normals * radius
    vertices[: len(top), 2] += half_length
    vertices[len(top) :, 2] -= half_length
    a = ring[np.argsort(np.arctan2(top[ring, 1], top[ring, 0]))]
    b = np.roll(a, -1)
    c, d = a + len(top), b + len(top)
    faces = np.vstack((
        faces,
        faces[:, ::-1] + len(top),
        np.stack((a, c, b), axis=1),
        np.stack((b, c, d), axis=1),
    ))
  else:
    # Share the equator for spheres.
    mask = top[:, 2] > 0
    indices = np.arange(len(top))
    indices[mask] = np.arange(mask.sum()) + len(top)
    normals = np.vstack((top, bottom[mask]))
    vertices = normals * radius
    faces = np.vstack((faces, indices[faces[:, ::-1]]))
  return Mesh(vertices, faces, normals)
