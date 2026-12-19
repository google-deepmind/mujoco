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

"""DO NOT EDIT. This file is auto-generated."""
import dataclasses
import functools
import jax
from mujoco.mjx._src import types
from mujoco.mjx.warp import ffi
from mujoco.mjx.warp.render_context import _MJX_RENDER_CONTEXT_BUFFERS
from mujoco.mjx.warp.render_context import RenderContextPytree
import mujoco.mjx.third_party.mujoco_warp as mjwarp
from mujoco.mjx.third_party.mujoco_warp._src import types as mjwp_types
import warp as wp

_m = mjwarp.Model(
    **{f.name: None for f in dataclasses.fields(mjwarp.Model) if f.init}
)
_d = mjwarp.Data(
    **{f.name: None for f in dataclasses.fields(mjwarp.Data) if f.init}
)
_o = mjwarp.Option(
    **{f.name: None for f in dataclasses.fields(mjwarp.Option) if f.init}
)
_c = mjwarp.Contact(
    **{f.name: None for f in dataclasses.fields(mjwarp.Contact) if f.init}
)
_e = mjwarp.Constraint(
    **{f.name: None for f in dataclasses.fields(mjwarp.Constraint) if f.init}
)
_ig = mjwp_types.IslandGroups(**{
    f.name: None for f in dataclasses.fields(mjwp_types.IslandGroups) if f.init
})
_cb = mjwp_types.Callback(
    **{f.name: None for f in dataclasses.fields(mjwp_types.Callback) if f.init}
)

@ffi.format_args_for_warp
def _render_shim(
    # Model
    nworld: int,
    block_dim: mjwp_types.BlockDim,
    cam_distortion: wp.array2d[mjwp_types.vec8],
    cam_fovy: wp.array2d[float],
    cam_intrinsic: wp.array2d[wp.vec4],
    cam_projection: wp.array[int],
    cam_sensorsize: wp.array2d[wp.vec2],
    flex_edge: wp.array[wp.vec2i],
    flex_radius: wp.array[float],
    flex_vertadr: wp.array[int],
    geom_dataid: wp.array2d[int],
    geom_matid: wp.array2d[int],
    geom_rgba: wp.array2d[wp.vec4],
    geom_size: wp.array2d[wp.vec3],
    geom_type: wp.array[int],
    light_active: wp.array2d[bool],
    light_ambient: wp.array2d[wp.vec3],
    light_attenuation: wp.array2d[wp.vec3],
    light_castshadow: wp.array2d[bool],
    light_cutoff: wp.array2d[float],
    light_diffuse: wp.array2d[wp.vec3],
    light_exponent: wp.array2d[float],
    light_specular: wp.array2d[wp.vec3],
    light_type: wp.array2d[int],
    mat_emission: wp.array2d[float],
    mat_rgba: wp.array2d[wp.vec4],
    mat_shininess: wp.array2d[float],
    mat_specular: wp.array2d[float],
    mat_texid: wp.array3d[int],
    mat_texrepeat: wp.array2d[wp.vec2],
    mat_texuniform: wp.array2d[bool],
    mesh_faceadr: wp.array[int],
    mesh_normal: wp.array[wp.vec3],
    mesh_normaladr: wp.array[int],
    nlight: int,
    # Data
    cam_xmat: wp.array2d[wp.mat33],
    cam_xpos: wp.array2d[wp.vec3],
    flexvert_xpos: wp.array2d[wp.vec3],
    geom_xpos: wp.array2d[wp.vec3],
    geom_xquat: wp.array2d[wp.quat],
    light_xdir: wp.array2d[wp.vec3],
    light_xpos: wp.array2d[wp.vec3],
    _jax_token: wp.array[int],
    # Registry
    rc_id: int,
    rgb: wp.array2d[wp.uint32],
    depth: wp.array2d[wp.float32],
    seg: wp.array2d[wp.vec2i],
    output_token: wp.array[int],
):
  _m.opt = _o
  _m.callback = _cb
  _d.efc = _e
  _d.contact = _c
  _d.island_groups = _ig
  _m.block_dim = block_dim
  _m.cam_distortion = cam_distortion
  _m.cam_fovy = cam_fovy
  _m.cam_intrinsic = cam_intrinsic
  _m.cam_projection = cam_projection
  _m.cam_sensorsize = cam_sensorsize
  _m.flex_edge = flex_edge
  _m.flex_radius = flex_radius
  _m.flex_vertadr = flex_vertadr
  _m.geom_dataid = geom_dataid
  _m.geom_matid = geom_matid
  _m.geom_rgba = geom_rgba
  _m.geom_size = geom_size
  _m.geom_type = geom_type
  _m.light_active = light_active
  _m.light_ambient = light_ambient
  _m.light_attenuation = light_attenuation
  _m.light_castshadow = light_castshadow
  _m.light_cutoff = light_cutoff
  _m.light_diffuse = light_diffuse
  _m.light_exponent = light_exponent
  _m.light_specular = light_specular
  _m.light_type = light_type
  _m.mat_emission = mat_emission
  _m.mat_rgba = mat_rgba
  _m.mat_shininess = mat_shininess
  _m.mat_specular = mat_specular
  _m.mat_texid = mat_texid
  _m.mat_texrepeat = mat_texrepeat
  _m.mat_texuniform = mat_texuniform
  _m.mesh_faceadr = mesh_faceadr
  _m.mesh_normal = mesh_normal
  _m.mesh_normaladr = mesh_normaladr
  _m.nlight = nlight
  _d.cam_xmat = cam_xmat
  _d.cam_xpos = cam_xpos
  _d.flexvert_xpos = flexvert_xpos
  _d.geom_xpos = geom_xpos
  _d.geom_xquat = geom_xquat
  _d.light_xdir = light_xdir
  _d.light_xpos = light_xpos
  _d.nworld = nworld
  render_context = _MJX_RENDER_CONTEXT_BUFFERS[(rc_id, wp.get_device().ordinal)]
  render_context.rgb_data = rgb
  render_context.depth_data = depth
  render_context.seg_data = seg
  output_token.zero_()
  mjwarp.render(_m, _d, render_context)


def _render_jax_impl(m: types.Model, d: types.Data, ctx: RenderContextPytree):
  render_ctx = _MJX_RENDER_CONTEXT_BUFFERS[(ctx.key, None)]
  output_dims = {
      'rgb': render_ctx.rgb_data_shape,
      'depth': render_ctx.depth_data_shape,
      'seg': render_ctx.seg_data_shape,
      'output_token': (d.qpos.shape[0],),
  }
  jf = ffi.jax_callable_variadic_tuple(
      _render_shim,
      num_outputs=4,
      output_dims=output_dims,
      vmap_method=None,
      in_out_argnames=set([]),
      stage_in_argnames=set([
          'cam_distortion',
          'cam_fovy',
          'cam_intrinsic',
          'cam_sensorsize',
          'cam_xmat',
          'cam_xpos',
          'flexvert_xpos',
          'geom_matid',
          'geom_rgba',
          'geom_size',
          'geom_xpos',
          'geom_xquat',
          'light_active',
          'light_ambient',
          'light_attenuation',
          'light_castshadow',
          'light_cutoff',
          'light_diffuse',
          'light_exponent',
          'light_specular',
          'light_type',
          'light_xdir',
          'light_xpos',
          'mat_emission',
          'mat_rgba',
          'mat_shininess',
          'mat_specular',
          'mat_texid',
          'mat_texrepeat',
          'mat_texuniform',
      ]),
      stage_out_argnames=set([]),
      graph_mode=m.opt._impl.graph_mode,
      has_side_effect=True,
  )
  out = jf(
      render_ctx.nworld,
      m._impl.block_dim,
      m._impl.cam_distortion,
      m.cam_fovy,
      m.cam_intrinsic,
      m._impl.cam_projection,
      m.cam_sensorsize,
      m._impl.flex_edge,
      m._impl.flex_radius,
      m.flex_vertadr,
      jax.numpy.expand_dims(m.geom_dataid, 0),
      m.geom_matid,
      m.geom_rgba,
      m.geom_size,
      m.geom_type,
      m.light_active,
      m.light_ambient,
      m.light_attenuation,
      m.light_castshadow,
      m.light_cutoff,
      m.light_diffuse,
      m.light_exponent,
      m.light_specular,
      m.light_type,
      m.mat_emission,
      m.mat_rgba,
      m.mat_shininess,
      m.mat_specular,
      m.mat_texid,
      m._impl.mat_texrepeat,
      m._impl.mat_texuniform,
      m.mesh_faceadr,
      m.mesh_normal,
      m.mesh_normaladr,
      m.nlight,
      d.cam_xmat,
      d.cam_xpos,
      d._impl.flexvert_xpos,
      d.geom_xpos,
      d._impl.geom_xquat,
      d._impl.light_xdir,
      d._impl.light_xpos,
      d._impl._jax_token,
      ctx.key,
  )
  d = d.tree_replace({})
  return out


@jax.custom_batching.custom_vmap
@functools.partial(ffi.marshal_jax_warp_callable, tree_map_output=True)
def render(m: types.Model, d: types.Data, ctx: RenderContextPytree):
  return _render_jax_impl(m, d, ctx)


@render.def_vmap
@functools.partial(ffi.marshal_custom_vmap, tree_map_output=True)
def render_vmap(
    unused_axis_size,
    is_batched,
    m: types.Model,
    d: types.Data,
    ctx: RenderContextPytree,
):
  out = render(m, d, ctx)
  return out, [True, True, True, is_batched[1]._impl._jax_token]
