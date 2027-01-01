# Copyright 2024 DeepMind Technologies Limited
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
"""Generates table-driven bindings for the MuJoCo specs."""

from collections.abc import Sequence

from absl import app

from introspect import ast_nodes
from introspect import enums
from introspect import structs


SCALAR_FIELD_KINDS = {
    'int': 'FieldKind::kInt',
    'double': 'FieldKind::kDouble',
    'float': 'FieldKind::kFloat',
    'mjtNum': 'FieldKind::kNum',
    'mjtByte': 'FieldKind::kByte',
    'mjtBool': 'FieldKind::kBool',
    'uint64_t': 'FieldKind::kUint64',
    'mjtSize': 'FieldKind::kSize',
}

ARRAY_FIELD_KINDS = {
    'int': 'FieldKind::kIntArray',
    'float': 'FieldKind::kFloatArray',
    'double': 'FieldKind::kDoubleArray',
    'mjtNum': 'FieldKind::kNumArray',
    'char': 'FieldKind::kCharArray',
}

ADD_SCALAR_KINDS = {
    'int': ('AddFieldKind::kInt', 'int'),
    'mjtByte': ('AddFieldKind::kByte', 'int'),
    'mjtBool': ('AddFieldKind::kBool', 'int'),
    'double': ('AddFieldKind::kDouble', 'float'),
    'float': ('AddFieldKind::kFloat', 'float'),
    'mjtNum': ('AddFieldKind::kNum', 'float'),
}

ADD_ARRAY_KINDS = {
    'double': 'AddFieldKind::kArrayDouble',
    'float': 'AddFieldKind::kArrayFloat',
    'int': 'AddFieldKind::kArrayInt',
    'mjtNum': 'AddFieldKind::kArrayNum',
}

ADD_ARRAY_PADDED_KINDS = {
    'double': 'AddFieldKind::kArrayPaddedDouble',
    'float': 'AddFieldKind::kArrayPaddedFloat',
    'mjtNum': 'AddFieldKind::kArrayPaddedNum',
}

# pylint: disable=bad-whitespace
# key, parent, default, listname, objtype
SPECS = [
    ('mjsBody',     'Body', True,  'bodies',     'mjOBJ_BODY'),
    ('mjsSite',     'Body', True,  'sites',      'mjOBJ_SITE'),
    ('mjsGeom',     'Body', True,  'geoms',      'mjOBJ_GEOM'),
    ('mjsJoint',    'Body', True,  'joints',     'mjOBJ_JOINT'),
    ('mjsCamera',   'Body', True,  'cameras',    'mjOBJ_CAMERA'),
    ('mjsFrame',    'Body', True,  'frames',     'mjOBJ_FRAME'),
    ('mjsLight',    'Body', True,  'lights',     'mjOBJ_LIGHT'),
    ('mjsFlex',     'Spec', True,  'flexes',     'mjOBJ_FLEX'),
    ('mjsMesh',     'Spec', True,  'meshes',     'mjOBJ_MESH'),
    ('mjsSkin',     'Spec', False, 'skins',      'mjOBJ_SKIN'),
    ('mjsHField',   'Spec', False, 'hfields',    'mjOBJ_HFIELD'),
    ('mjsTexture',  'Spec', True,  'textures',   'mjOBJ_TEXTURE'),
    ('mjsMaterial', 'Spec', True,  'materials',  'mjOBJ_MATERIAL'),
    ('mjsPair',     'Spec', True,  'pairs',      'mjOBJ_PAIR'),
    ('mjsEquality', 'Spec', True,  'equalities', 'mjOBJ_EQUALITY'),
    ('mjsTendon',   'Spec', True,  'tendons',    'mjOBJ_TENDON'),
    ('mjsActuator', 'Spec', True,  'actuators',  'mjOBJ_ACTUATOR'),
    ('mjsSensor',   'Spec', False, 'sensors',    'mjOBJ_SENSOR'),
    ('mjsNumeric',  'Spec', False, 'numerics',   'mjOBJ_NUMERIC'),
    ('mjsText',     'Spec', False, 'texts',      'mjOBJ_TEXT'),
    ('mjsTuple',    'Spec', False, 'tuples',     'mjOBJ_TUPLE'),
    ('mjsKey',      'Spec', False, 'keys',       'mjOBJ_KEY'),
    ('mjsExclude',  'Spec', False, 'excludes',   'mjOBJ_EXCLUDE'),
    ('mjsPlugin',   'Spec', False, 'plugins',    'mjOBJ_PLUGIN'),
]
SPECS_ADD = SPECS + [
    ('mjsBody',     'Frame', True, 'bodies',     'mjOBJ_BODY'),
    ('mjsSite',     'Frame', True, 'sites',      'mjOBJ_SITE'),
    ('mjsGeom',     'Frame', True, 'geoms',      'mjOBJ_GEOM'),
    ('mjsJoint',    'Frame', True, 'joints',     'mjOBJ_JOINT'),
    ('mjsCamera',   'Frame', True, 'cameras',    'mjOBJ_CAMERA'),
    ('mjsFrame',    'Frame', True, 'frames',     'mjOBJ_FRAME'),
    ('mjsLight',    'Frame', True, 'lights',     'mjOBJ_LIGHT'),
]
# pylint: enable=bad-whitespace


def _raw_type_name(name: str) -> str:
  """Maps an introspect struct name to its C++ raw:: type name."""
  if name == 'mjSpec':
    return 'raw::MjSpec'
  if name == 'mjLROpt':
    return 'raw::MjLROpt'
  if name.startswith('mjs'):
    return name.replace('mjs', 'raw::Mjs', 1)
  if name.startswith('mjOption'):
    return name.replace('mjOption', 'raw::MjOption', 1)
  if name.startswith('mjVisual'):
    return name.replace('mjVisual', 'raw::MjVisual', 1)
  if name.startswith('mjStatistic'):
    return name.replace('mjStatistic', 'raw::MjStatistic', 1)
  return name


_STRUCTS_MODULE_TYPES = {
    'mjLROpt': 'mujoco._structs.MjLROpt',
    'mjVisualGlobal': 'mujoco._structs.MjVisual.Global',
    'mjVisualMap': 'mujoco._structs.MjVisual.Map',
    'mjVisualQuality': 'mujoco._structs.MjVisual.Quality',
    'mjVisualScale': 'mujoco._structs.MjVisual.Scale',
}


def _py_substruct_type(name: str) -> str:
  """Maps an introspect struct name to its Python type name for docstrings."""
  if name in _STRUCTS_MODULE_TYPES:
    return _STRUCTS_MODULE_TYPES[name]
  if name.startswith('mjs'):
    return 'mujoco._specs.' + name.replace('mjs', 'Mjs', 1)
  if name.startswith('mj'):
    return 'mujoco._specs.' + name.replace('mj', 'Mj', 1)
  return name


def _field_entry(
    raw_cls: str,
    varname: str,
    kind: str,
    extent: int = 0,
    py_type: str | None = None,
) -> str:
  type_arg = f', "{py_type}"' if py_type is not None else ''
  return (
      f'MakeFieldDesc<{kind}, {extent}, decltype({raw_cls}::{varname})>('
      f'"{varname}", offsetof({raw_cls}, {varname}){type_arg})'
  )


def _collect_value_entry(
    field: ast_nodes.ValueType, classname: str, varname: str
) -> str:
  """Returns a FieldDesc initializer for a value-typed field."""
  raw_cls = _raw_type_name(classname)
  if field.name in SCALAR_FIELD_KINDS:
    return _field_entry(raw_cls, varname, SCALAR_FIELD_KINDS[field.name])
  if field.name in enums.ENUMS:
    return _field_entry(
        raw_cls,
        varname,
        'FieldKind::kEnum',
        py_type=f'mujoco._enums.{field.name}',
    )
  return _field_entry(
      raw_cls,
      varname,
      'FieldKind::kSubStruct',
      py_type=_py_substruct_type(field.name),
  )


def _collect_array_entry(
    field: ast_nodes.ArrayType, classname: str, varname: str
) -> str:
  """Returns a FieldDesc initializer for an array-typed field."""
  if len(field.extents) > 1:
    raise NotImplementedError()
  raw_cls = _raw_type_name(classname)
  extent = field.extents[0]
  if classname == 'mjsFrame' and varname == 'scale':
    return _field_entry(raw_cls, varname, 'FieldKind::kFrameScale', extent)
  innertype = field.inner_type.decl()
  if innertype not in ARRAY_FIELD_KINDS:
    raise NotImplementedError(
        f'Unsupported array inner type: {innertype} in {classname}.{varname}'
    )
  return _field_entry(raw_cls, varname, ARRAY_FIELD_KINDS[innertype], extent)


def _collect_ptr_entry(
    field: ast_nodes.PointerType, classname: str, varname: str
) -> str:
  """Returns a FieldDesc initializer for a pointer-typed field."""
  raw_cls = _raw_type_name(classname)
  vartype = field.inner_type.decl()
  if vartype == 'mjsElement':
    return ''
  if vartype.startswith('mjs'):
    return _field_entry(
        raw_cls,
        varname,
        'FieldKind::kSubStructPtr',
        py_type=_py_substruct_type(vartype),
    )
  if vartype == 'mjString':
    return _field_entry(raw_cls, varname, 'FieldKind::kString')
  if vartype == 'mjDoubleVec':
    return _field_entry(raw_cls, varname, 'FieldKind::kDoubleVec')
  if vartype == 'mjFloatVec':
    return _field_entry(raw_cls, varname, 'FieldKind::kFloatVec')
  if vartype == 'mjIntVec':
    return _field_entry(raw_cls, varname, 'FieldKind::kIntVec')
  if vartype == 'mjByteVec':
    return _field_entry(raw_cls, varname, 'FieldKind::kByteVec')
  if vartype == 'mjStringVec':
    kind = (
        'FieldKind::kMaterialTextures'
        if classname == 'mjsMaterial' and varname == 'textures'
        else 'FieldKind::kStringVec'
    )
    return _field_entry(raw_cls, varname, kind)
  if vartype == 'mjIntVecVec':
    return _field_entry(raw_cls, varname, 'FieldKind::kIntVecVec')
  if vartype == 'mjFloatVecVec':
    return _field_entry(raw_cls, varname, 'FieldKind::kFloatVecVec')
  raise NotImplementedError(
      f'Unsupported pointer type: {vartype} in {classname}'
  )


def _collect_struct_entries(
    cls_tables: dict[str, list[str]],
    field: ast_nodes.StructFieldDecl,
    classname: str,
) -> None:
  """Appends FieldDesc entries for a struct field."""
  if isinstance(field.type, ast_nodes.ValueType):
    entry = _collect_value_entry(field.type, classname, field.name)
    if entry:
      cls_tables.setdefault(classname, []).append(entry)
  elif isinstance(field.type, ast_nodes.AnonymousStructDecl):
    sub_cls = classname + field.name.title()
    if any(
        isinstance(f, ast_nodes.StructFieldDecl)
        and isinstance(f.type, ast_nodes.ArrayType)
        for f in field.type.fields
    ):
      for subfield in field.type.fields:
        _collect_struct_entries(cls_tables, subfield, sub_cls)  # pyrefly: ignore[bad-argument-type]
    val_type = ast_nodes.ValueType(name=sub_cls)
    entry = _collect_value_entry(val_type, classname, field.name)
    if entry:
      cls_tables.setdefault(classname, []).append(entry)
  elif isinstance(field.type, ast_nodes.PointerType):
    entry = _collect_ptr_entry(field.type, classname, field.name)
    if entry:
      cls_tables.setdefault(classname, []).append(entry)
  elif isinstance(field.type, ast_nodes.ArrayType):
    entry = _collect_array_entry(field.type, classname, field.name)
    if entry:
      cls_tables.setdefault(classname, []).append(entry)


def generate() -> None:
  """Generates FieldDesc tables and BindSpecFields calls."""
  cls_tables: dict[str, list[str]] = {}
  for key in structs.STRUCTS.keys():
    if (
        key.startswith('mjs')
        or key in ['mjSpec', 'mjOption', 'mjVisual', 'mjStatistic']
    ) and key != 'mjsElement':
      for field in structs.STRUCTS[key].fields:
        _collect_struct_entries(cls_tables, field, key)  # pyrefly: ignore[bad-argument-type]

  for cls_name, entries in cls_tables.items():
    is_mjspec = 'true' if cls_name == 'mjSpec' else 'false'
    print(f'\n  // {cls_name}')
    print(f'  static constexpr FieldDesc kFields_{cls_name}[] = {{')
    for entry in entries:
      print(f'      {entry},')
    print('  };')
    print(
        f'  BindSpecFields({cls_name}, {is_mjspec}, kFields_{cls_name},'
        f' std::size(kFields_{cls_name}));'
    )


def _add_field_entry(
    raw_cls: str,
    argname: str,
    member: str,
    kind: str,
    extent: int = 0,
) -> str:
  return (
      f'MakeAddFieldDesc<{kind}, {extent}, decltype({raw_cls}::{member})>('
      f'"{argname}", offsetof({raw_cls}, {member}))'
  )


def _add_fields_for_struct(
    key: str,
) -> tuple[list[str], list[tuple[str, str]], list[tuple[str, str]]]:
  """Returns (AddFieldDesc entries, doc_args, sig_args) for a struct."""
  raw_cls = _raw_type_name(key)
  entries: list[str] = []
  doc_args: list[tuple[str, str]] = []
  sig_args: list[tuple[str, str]] = []

  if key != 'mjsPlugin':
    entries.append(
        _add_field_entry(raw_cls, 'name', 'element', 'AddFieldKind::kName')
    )
    doc_args.append(('name', 'str'))
    sig_args.append(('name', 'str | None'))

  for f in structs.STRUCTS[key].fields:
    if not isinstance(f, ast_nodes.StructFieldDecl):
      continue
    if f.type == ast_nodes.PointerType(
        inner_type=ast_nodes.ValueType(name='mjsElement')
    ):
      continue
    if f.type == ast_nodes.ValueType(name='mjsPlugin'):
      entries.append(
          _add_field_entry(raw_cls, f.name, f.name, 'AddFieldKind::kPlugin')
      )
      doc_args.append((f.name, 'MjsPlugin'))
      sig_args.append((f.name, 'mujoco._specs.MjsPlugin | None'))
    elif f.type == ast_nodes.ValueType(name='mjsOrientation'):
      is_ialt = f.name == 'ialt'
      group = 1 if is_ialt else 0
      prefix = 'i' if is_ialt else ''
      orient_fields = [
          (f'{prefix}axisangle', 'AddFieldKind::kOrientAxisAngle'),
          (f'{prefix}xyaxes', 'AddFieldKind::kOrientXyAxes'),
          (f'{prefix}zaxis', 'AddFieldKind::kOrientZAxis'),
          (f'{prefix}euler', 'AddFieldKind::kOrientEuler'),
      ]
      for oname, okind in orient_fields:
        entries.append(_add_field_entry(raw_cls, oname, f.name, okind, group))
        doc_args.append((oname, 'list[float]'))
        sig_args.append((oname, 'collections.abc.Sequence[float] | None'))
    elif isinstance(f.type, ast_nodes.PointerType):
      inner_name = (
          f.type.inner_type.name
          if isinstance(f.type.inner_type, ast_nodes.ValueType)
          else ''
      )
      if inner_name == 'mjString':
        entries.append(
            _add_field_entry(raw_cls, f.name, f.name, 'AddFieldKind::kString')
        )
        doc_args.append((f.name, 'str'))
        sig_args.append((f.name, 'str | None'))
      elif inner_name == 'mjStringVec':
        if key == 'mjsMaterial' and f.name == 'textures':
          kind = 'AddFieldKind::kMaterialTextures'
        else:
          kind = 'AddFieldKind::kStrVec'
        entries.append(_add_field_entry(raw_cls, f.name, f.name, kind))
        doc_args.append((f.name, 'list[str]'))
        sig_args.append((f.name, 'collections.abc.Sequence[str] | None'))
      elif inner_name == 'mjIntVec':
        entries.append(
            _add_field_entry(raw_cls, f.name, f.name, 'AddFieldKind::kIntVec')
        )
        doc_args.append((f.name, 'list[int]'))
        sig_args.append((f.name, 'collections.abc.Sequence[int] | None'))
      elif inner_name == 'mjByteVec':
        entries.append(
            _add_field_entry(raw_cls, f.name, f.name, 'AddFieldKind::kByteVec')
        )
        doc_args.append((f.name, 'list[int]'))
        sig_args.append((f.name, 'collections.abc.Sequence[int] | None'))
      elif inner_name == 'mjFloatVec':
        entries.append(
            _add_field_entry(raw_cls, f.name, f.name, 'AddFieldKind::kFloatVec')
        )
        doc_args.append((f.name, 'list[float]'))
        sig_args.append((f.name, 'collections.abc.Sequence[float] | None'))
      elif inner_name == 'mjDoubleVec':
        entries.append(
            _add_field_entry(
                raw_cls, f.name, f.name, 'AddFieldKind::kDoubleVec'
            )
        )
        doc_args.append((f.name, 'list[float]'))
        sig_args.append((f.name, 'collections.abc.Sequence[float] | None'))
      elif inner_name == 'mjIntVecVec':
        entries.append(
            _add_field_entry(
                raw_cls, f.name, f.name, 'AddFieldKind::kIntVecVec'
            )
        )
        doc_args.append((f.name, 'list[list[int]]'))
        sig_args.append(
            (f.name, 'collections.abc.Sequence[collections.abc.Sequence[int]] | None')
        )
      elif inner_name == 'mjFloatVecVec':
        entries.append(
            _add_field_entry(
                raw_cls, f.name, f.name, 'AddFieldKind::kFloatVecVec'
            )
        )
        doc_args.append((f.name, 'list[list[float]]'))
        sig_args.append(
            (
                f.name,
                'collections.abc.Sequence[collections.abc.Sequence[float]] | None',
            )
        )
      else:
        raise NotImplementedError(
            f'Unsupported pointer type {inner_name} in {key}.{f.name}'
        )
    elif isinstance(f.type, ast_nodes.ArrayType):
      inner_type = f.type.inner_type.decl()
      extent = f.type.extents[0]
      if inner_type == 'char':
        entries.append(
            _add_field_entry(
                raw_cls, f.name, f.name, 'AddFieldKind::kCharArray', extent
            )
        )
        doc_args.append((f.name, 'str | list[str]'))
        sig_args.append((f.name, 'str | list[str] | None'))
      elif key == 'mjsFrame' and f.name == 'scale':
        entries.append(
            _add_field_entry(
                raw_cls,
                f.name,
                f.name,
                'AddFieldKind::kArrayBroadcastDouble',
                extent,
            )
        )
        doc_args.append((f.name, 'float | list[float]'))
        sig_args.append(
            (f.name, 'float | collections.abc.Sequence[float] | None')
        )
      elif (
          f.name == 'size' and extent == 3 or f.name in ('stiffness', 'damping')
      ):
        kind = ADD_ARRAY_PADDED_KINDS[inner_type]
        entries.append(_add_field_entry(raw_cls, f.name, f.name, kind, extent))
        doc_args.append((f.name, 'Optional[list[float]]'))
        sig_args.append(
            (f.name, 'float | collections.abc.Sequence[float] | None')
        )
      else:
        kind = ADD_ARRAY_KINDS[inner_type]
        entries.append(_add_field_entry(raw_cls, f.name, f.name, kind, extent))
        if inner_type == 'int':
          doc_args.append((f.name, 'list[int]'))
          sig_args.append((f.name, 'collections.abc.Sequence[int] | None'))
        else:
          doc_args.append((f.name, 'list[float]'))
          sig_args.append((f.name, 'collections.abc.Sequence[float] | None'))
    elif isinstance(f.type, ast_nodes.ValueType):
      if f.type.name in ADD_SCALAR_KINDS:
        kind, doc_type = ADD_SCALAR_KINDS[f.type.name]
        sig_type = f'{doc_type} | None'
      elif f.type.name in enums.ENUMS:
        kind, doc_type = 'AddFieldKind::kEnum', 'int'
        sig_type = f'mujoco._enums.{f.type.name} | int | None'
      else:
        raise NotImplementedError(
            f'Unsupported value type {f.type.name} in {key}.{f.name}'
        )
      entries.append(_add_field_entry(raw_cls, f.name, f.name, kind))
      doc_args.append((f.name, doc_type))
      sig_args.append((f.name, sig_type))

  return entries, doc_args, sig_args


def generate_add() -> None:
  """Generates AddFieldDesc tables and BindAddMethods call."""
  doc_by_key: dict[str, str] = {}
  sig_args_by_key: dict[str, list[tuple[str, str]]] = {}
  emitted_keys: set[str] = set()

  for key, _, _, _, _ in SPECS:
    if key in emitted_keys:
      continue
    emitted_keys.add(key)
    entries, doc_args, sig_args = _add_fields_for_struct(key)
    elemlower = key.removeprefix('mjs').lower()
    docstring = f'Add {elemlower} to spec.\n\n      Args:\n'
    docstring += '\n'.join(f'        {n}: {t}' for n, t in doc_args)
    doc_by_key[key] = docstring
    sig_args_by_key[key] = sig_args

    print(f'\n  static constexpr AddFieldDesc kAddFields_{key}[] = {{')
    for entry in entries:
      print(f'      {entry},')
    print('  };')

  print('\n  static constexpr AddMethodDesc kAddMethods[] = {')
  for key, parent, default, _, _ in SPECS_ADD:
    elem = key.removeprefix('mjs')
    elemlower = elem.lower()
    titlecase = 'Mjs' + elem
    if parent == 'Spec':
      self_type = 'mujoco._specs.MjSpec'
      if default:
        parent_kind = 'AddParentKind::kSpecWithDefault'
        first_param = 'default: mujoco._specs.MjsDefault | None = None'
        if key == 'mjsFlex':
          add_call = (
              'AddFlexWithDefault(static_cast<MjSpec*>(p)->ptr,'
              ' static_cast<raw::MjsDefault*>(d))'
          )
        else:
          add_call = (
              f'mjs_add{elem}(static_cast<MjSpec*>(p)->ptr,'
              ' static_cast<raw::MjsDefault*>(d))'
          )
        creator = (
            '+[](void* p, void* d) -> std::pair<void*, raw::MjsElement*> {'
            f' auto* out = {add_call}; return {{out, out->element}}; }}'
        )
      else:
        parent_kind = 'AddParentKind::kSpecNoDefault'
        first_param = None
        creator = (
            '+[](void* p, void*) -> std::pair<void*, raw::MjsElement*> {'
            f' auto* out = mjs_add{elem}(static_cast<MjSpec*>(p)->ptr);'
            ' return {out, out->element}; }'
        )
    elif parent == 'Body':
      self_type = 'mujoco._specs.MjsBody'
      if key == 'mjsFrame':
        parent_kind = 'AddParentKind::kBodyFrame'
        first_param = 'default: mujoco._specs.MjsFrame | None = None'
        creator = (
            '+[](void* p, void* d) -> std::pair<void*, raw::MjsElement*> {'
            ' auto* body = static_cast<raw::MjsBody*>(p);'
            ' auto* pf = static_cast<raw::MjsFrame*>(d);'
            ' if (pf && (!pf->element || mjs_getParent(pf->element) != body))'
            ' { throw py::value_error('
            '"parentframe does not belong to this body."); }'
            ' auto* out = mjs_addFrame(body, pf);'
            ' return {out, out->element}; }'
        )
      else:
        parent_kind = 'AddParentKind::kBodyWithDefault'
        first_param = 'default: mujoco._specs.MjsDefault | None = None'
        creator = (
            '+[](void* p, void* d) -> std::pair<void*, raw::MjsElement*> {'
            f' auto* out = mjs_add{elem}(static_cast<raw::MjsBody*>(p),'
            ' static_cast<raw::MjsDefault*>(d)); return {out,'
            ' out->element}; }'
        )
    elif parent == 'Frame':
      self_type = 'mujoco._specs.MjsFrame'
      if key == 'mjsFrame':
        parent_kind = 'AddParentKind::kFrameFrame'
        first_param = 'default: mujoco._specs.MjsFrame | None = None'
        creator = (
            '+[](void* p, void*) -> std::pair<void*, raw::MjsElement*> {'
            ' auto* f = static_cast<raw::MjsFrame*>(p);'
            ' auto* body = f->element ? mjs_getParent(f->element) : nullptr;'
            ' if (!body) {'
            ' throw py::value_error("Frame has no parent body."); }'
            ' auto* out = mjs_addFrame(body, f);'
            ' return {out, out->element}; }'
        )
      else:
        parent_kind = 'AddParentKind::kFrameWithDefault'
        first_param = 'default: mujoco._specs.MjsDefault | None = None'
        creator = (
            '+[](void* p, void* d) -> std::pair<void*, raw::MjsElement*> {'
            ' auto* f = static_cast<raw::MjsFrame*>(p);'
            ' auto* body = f->element ? mjs_getParent(f->element) : nullptr;'
            ' if (!body) {'
            ' throw py::value_error("Frame has no parent body."); }'
            f' auto* out = mjs_add{elem}(body,'
            ' static_cast<raw::MjsDefault*>(d));'
            ' mjs_setFrame(out->element, f); return {out, out->element}; }'
        )
    else:
      raise NotImplementedError(f'{parent} parent is not implemented.')

    sig_params = [f'self: {self_type}']
    if first_param is not None:
      sig_params.append(first_param)
    sig_params.extend(f'{n}: {t} = None' for n, t in sig_args_by_key[key])
    sig_line = (
        f'add_{elemlower}({", ".join(sig_params)}) ->'
        f' mujoco._specs.{titlecase}'
    )
    full_doc = f'{sig_line}\n\n      {doc_by_key[key]}'

    print(
        f'      {{"add_{elemlower}", {parent_kind}, {creator},'
        f' &BoxElement<raw::{titlecase}, &mjs_as{elem}>,'
        f' kAddFields_{key}, std::size(kAddFields_{key}),'
        f' R"mydelimiter({full_doc}\n      )mydelimiter"}},'
    )
  print('  };')
  print(
      '  BindAddMethods(mjSpec, mjsBody, mjsFrame, kAddMethods,'
      ' std::size(kAddMethods));'
  )


def generate_find_and_list() -> None:
  """Generates find methods and list properties on mjSpec."""
  print('\n  static constexpr SpecFindListDesc kSpecFindList[] = {')
  for key, _, _, listname, objtype in SPECS:
    elem = key.removeprefix('mjs')
    elemlower = elem.lower()
    titlecase = 'Mjs' + elem
    print(
        f'      {{"{elemlower}", "{listname}", "mujoco._specs.{titlecase}",'
        f' {objtype}, &BoxElement<raw::{titlecase}, &mjs_as{elem}>}},'
    )
  print('  };')
  print(
      '  BindSpecFindAndList(mjSpec, kSpecFindList, std::size(kSpecFindList));'
  )


def generate_element_common() -> None:
  """Attaches shared signature, id, name, and compiler properties."""
  print('\n  // Shared element properties (signature, id, name, compiler).')
  for key, _, _, _, _ in SPECS:
    has_name = 'false' if key == 'mjsPlugin' else 'true'
    print(
        f'  BindElementCommon({key}, /*has_signature=*/true,'
        f' /*has_id=*/true, /*has_name=*/{has_name},'
        ' /*has_compiler=*/true, shared_elem);'
    )
  print(
      '  BindElementCommon(mjsDefault, /*has_signature=*/false,'
      ' /*has_id=*/false, /*has_name=*/true, /*has_compiler=*/false,'
      ' shared_elem);'
  )


def main(argv: Sequence[str]) -> None:
  if len(argv) > 1:
    raise app.UsageError('Too many command-line arguments.')
  generate()
  generate_add()
  generate_find_and_list()
  generate_element_common()


if __name__ == '__main__':
  app.run(main)
