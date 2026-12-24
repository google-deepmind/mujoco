# Copyright 2026 DeepMind Technologies Limited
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

set(MUJOCO_DEP_VERSION_glfw3
    7b6aead9fb88b3623e3b3725ebb42670cbe4c579 # 3.4
    CACHE STRING "Version of `glfw` to be fetched."
)
mark_as_advanced(MUJOCO_DEP_VERSION_glfw3)

include(FindOrFetch)

option(MUJOCO_EXTRAS_STATIC_GLFW
       "Link MuJoCo sample apps and simulate libraries against GLFW statically." ON
)

if(NOT TARGET glfw)
  set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)

  if(MUJOCO_EXTRAS_STATIC_GLFW)
    if(DEFINED BUILD_SHARED_LIBS)
      set(_MUJOCO_GLFW_BUILD_SHARED_LIBS_OLD "${BUILD_SHARED_LIBS}")
      set(_MUJOCO_GLFW_BUILD_SHARED_LIBS_WAS_DEFINED TRUE)
    else()
      set(_MUJOCO_GLFW_BUILD_SHARED_LIBS_WAS_DEFINED FALSE)
    endif()
    set(BUILD_SHARED_LIBS
        OFF
        CACHE INTERNAL "Build SHARED libraries"
    )
  endif()

  set(GLFW_BUILD_EXAMPLES OFF)
  set(GLFW_BUILD_TESTS OFF)
  set(GLFW_BUILD_DOCS OFF)
  set(GLFW_INSTALL OFF)

  findorfetch(
    USE_SYSTEM_PACKAGE
    OFF
    PACKAGE_NAME
    glfw3
    LIBRARY_NAME
    glfw3
    GIT_REPO
    https://github.com/glfw/glfw.git
    GIT_TAG
    ${MUJOCO_DEP_VERSION_glfw3}
    TARGETS
    glfw
    EXCLUDE_FROM_ALL
  )

  if(MUJOCO_EXTRAS_STATIC_GLFW)
    if(_MUJOCO_GLFW_BUILD_SHARED_LIBS_WAS_DEFINED)
      set(BUILD_SHARED_LIBS
          "${_MUJOCO_GLFW_BUILD_SHARED_LIBS_OLD}"
          CACHE BOOL "Build SHARED libraries" FORCE
      )
      unset(_MUJOCO_GLFW_BUILD_SHARED_LIBS_OLD)
    else()
      unset(BUILD_SHARED_LIBS CACHE)
    endif()
    unset(_MUJOCO_GLFW_BUILD_SHARED_LIBS_WAS_DEFINED)
  endif()

  if(MUJOCO_MACOS_COMPILE_OPTIONS)
    target_compile_options(glfw PRIVATE ${MUJOCO_MACOS_COMPILE_OPTIONS})
  endif()
  if(MUJOCO_MACOS_LINK_OPTIONS)
    target_link_options(glfw PRIVATE ${MUJOCO_MACOS_LINK_OPTIONS})
  endif()
  set_target_properties(glfw PROPERTIES INTERPROCEDURAL_OPTIMIZATION OFF)
endif()
