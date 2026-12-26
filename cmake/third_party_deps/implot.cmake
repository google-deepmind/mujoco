# Copyright 2025 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

set(MUJOCO_DEP_VERSION_implot
    524f9fcd48d76c13fdf94c5ffbba8787a1ff7e39
    CACHE STRING "Tag/version of `implot` to be fetched."
)
mark_as_advanced(MUJOCO_DEP_VERSION_implot)

include(FindOrFetch)

if(DEFINED CMAKE_INTERPROCEDURAL_OPTIMIZATION)
    set(_IMPLOT_IPO_OLD "${CMAKE_INTERPROCEDURAL_OPTIMIZATION}")
    set(_IMPLOT_IPO_WAS_DEFINED TRUE)
else()
    set(_IMPLOT_IPO_WAS_DEFINED FALSE)
endif()
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION OFF)

fetchpackage(
    PACKAGE_NAME  implot
    GIT_REPO      https://github.com/epezent/implot.git
    GIT_TAG       ${MUJOCO_DEP_VERSION_implot}
    CUSTOM_CMAKE  "${CMAKE_SOURCE_DIR}/cmake/third_party_deps/implot/CMakeLists.txt"
)

if(_IMPLOT_IPO_WAS_DEFINED)
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION "${_IMPLOT_IPO_OLD}")
    unset(_IMPLOT_IPO_OLD)
else()
    unset(CMAKE_INTERPROCEDURAL_OPTIMIZATION)
endif()
unset(_IMPLOT_IPO_WAS_DEFINED)
