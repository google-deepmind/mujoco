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

set(MUJOCO_STRING_INCLUDE
    ${CMAKE_CURRENT_SOURCE_DIR}/../..
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src
)

set(MUJOCO_STRING_SRCS
    register.cc
    string_element.h
    string_element.cc
)

add_library(string_element SHARED)
set_target_properties(
  string_element PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/mujoco_plugin"
)
target_sources(string_element PRIVATE ${MUJOCO_STRING_SRCS})
target_include_directories(string_element PRIVATE ${MUJOCO_STRING_INCLUDE})
target_link_libraries(string_element PRIVATE mujoco)
target_compile_options(
  string_element
  PRIVATE ${AVX_COMPILE_OPTIONS}
          ${MUJOCO_MATH_COMPILE_OPTIONS}
          ${MUJOCO_OUTLINE_ATOMICS_OPTION}
          ${MUJOCO_MACOS_COMPILE_OPTIONS}
          ${EXTRA_COMPILE_OPTIONS}
          ${MUJOCO_CXX_FLAGS}
)
target_link_options(
  string_element
  PRIVATE
  ${MUJOCO_MACOS_LINK_OPTIONS}
  ${EXTRA_LINK_OPTIONS}
)
