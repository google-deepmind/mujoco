// Copyright 2022 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "sdf.h"

#include <cstdlib>
#include <cstring>

#include <mujoco/mujoco.h>

namespace mujoco::plugin::sdf {

bool CheckAttr(const char* name, const mjModel* m, int instance) {
  // empty or whitespace is valid (default), otherwise a number with optional
  // surrounding whitespace, as in SdfDefault::GetDefault
  const char* ws = " \t\n\v\f\r";
  const char* value = mj_getPluginConfig(m, instance, name);
  if (!value[std::strspn(value, ws)]) return true;
  char* end;
  strtod(value, &end);
  return end != value && !end[std::strspn(end, ws)];
}

}  // namespace mujoco::plugin::sdf
