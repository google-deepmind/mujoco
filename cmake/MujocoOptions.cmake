# Copyright 2021 DeepMind Technologies Limited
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

# Global compilation settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(EMSCRIPTEN)
  set(CMAKE_C_EXTENSIONS ON)
else()
  set(CMAKE_C_EXTENSIONS OFF)
endif()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON) # For LLVM tooling

if(NOT CMAKE_CONFIGURATION_TYPES)
  if(NOT CMAKE_BUILD_TYPE)
    message(STATUS "Setting build type to 'Release' as none was specified.")
    set(CMAKE_BUILD_TYPE
        "Release"
        CACHE STRING "Choose the type of build, recommanded options are: Debug or Release" FORCE
    )
  endif()
  set(BUILD_TYPES
      "Debug"
      "Release"
      "MinSizeRel"
      "RelWithDebInfo"
  )
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS ${BUILD_TYPES})
endif()

include(GNUInstallDirs)

# Change the default output directory in the build structure. This is not stricly needed, but helps
# running in Windows, such that all built executables have DLLs in the same folder as the .exe
# files.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_BINDIR}")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR}")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR}")

set(OpenGL_GL_PREFERENCE GLVND)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_C_VISIBILITY_PRESET hidden)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)

if(MSVC)
  add_compile_options(/Gy /Gw /Oi)
  # Ninja already parallelizes per translation unit, and ccache skips caching
  # when /MP is passed.
  if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang" AND CMAKE_GENERATOR MATCHES "Visual Studio")
    add_compile_options(/MP)
  endif()
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-fdata-sections -ffunction-sections)
endif()

# We default to shared library.
set(BUILD_SHARED_LIBS
    ON
    CACHE BOOL "Build Mujoco as shared library."
)

option(MUJOCO_ENABLE_AVX "Build binaries that require AVX instructions, if possible." ON)
option(MUJOCO_ENABLE_AVX_INTRINSICS "Make use of hand-written AVX intrinsics, if possible." ON)
option(MUJOCO_ENABLE_RPATH "Enable RPath support when installing Mujoco." ON)
mark_as_advanced(MUJOCO_ENABLE_RPATH)

set(MUJOCO_INSTALL_PLUGIN_DIR
    "${CMAKE_INSTALL_BINDIR}/mujoco_plugin"
    CACHE STRING "Installation directory for MuJoCo plugins."
)
mark_as_advanced(MUJOCO_INSTALL_PLUGIN_DIR)

# Compute the relative INSTALL_RPATH entry so installed plugins locate libmujoco
# in the CMake install layout.
function(mujoco_get_plugin_install_rpath OUTPUT_VAR)
  if(WIN32 OR EMSCRIPTEN)
    set(${OUTPUT_VAR}
        ""
        PARENT_SCOPE
    )
    return()
  endif()
  if(APPLE)
    set(_origin "@loader_path")
  else()
    set(_origin "\$ORIGIN")
  endif()
  if(IS_ABSOLUTE "${CMAKE_INSTALL_LIBDIR}")
    set(_rpath "${CMAKE_INSTALL_LIBDIR}")
  elseif(IS_ABSOLUTE "${MUJOCO_INSTALL_PLUGIN_DIR}")
    set(_rpath "${CMAKE_INSTALL_FULL_LIBDIR}")
  else()
    file(
      RELATIVE_PATH
      _rel_libdir
      "/${MUJOCO_INSTALL_PLUGIN_DIR}"
      "/${CMAKE_INSTALL_LIBDIR}"
    )
    string(
      REGEX
      REPLACE "/$"
              ""
              _rel_libdir
              "${_rel_libdir}"
    )
    if(_rel_libdir STREQUAL "")
      set(_rpath "${_origin}")
    else()
      set(_rpath "${_origin}/${_rel_libdir}")
    endif()
  endif()
  set(${OUTPUT_VAR}
      "${_rpath}"
      PARENT_SCOPE
  )
endfunction()

if(MUJOCO_ENABLE_AVX)
  include(CheckAvxSupport)
  get_avx_compile_options(AVX_COMPILE_OPTIONS)
else()
  set(AVX_COMPILE_OPTIONS)
endif()

if(CMAKE_C_COMPILER_ID STREQUAL "GNU" OR (CMAKE_C_COMPILER_ID MATCHES "Clang" AND NOT MSVC))
  set(MUJOCO_MATH_COMPILE_OPTIONS -ffp-contract=off -fno-math-errno)
else()
  set(MUJOCO_MATH_COMPILE_OPTIONS)
endif()

# Enable LSE-dispatched outline atomics on aarch64 ELF targets (keeps armv8-a compatibility).
function(get_outline_atomics_option OUTPUT_VAR)
  if(APPLE OR WIN32 OR EMSCRIPTEN)
    set("${OUTPUT_VAR}" PARENT_SCOPE)
    return()
  endif()
  if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
    set("${OUTPUT_VAR}" PARENT_SCOPE)
    return()
  endif()
  if(NOT CMAKE_C_COMPILER_ID STREQUAL "GNU" AND NOT CMAKE_C_COMPILER_ID MATCHES "Clang")
    set("${OUTPUT_VAR}" PARENT_SCOPE)
    return()
  endif()
  include(CheckCSourceCompiles)
  set(CMAKE_REQUIRED_FLAGS "${CMAKE_REQUIRED_FLAGS} -moutline-atomics")
  check_c_source_compiles(
    "
    int main(void) {
      int x = 0;
      int expected = 0;
      __atomic_fetch_add(&x, 1, __ATOMIC_ACQ_REL);
      return __atomic_compare_exchange_n(&x, &expected, 2, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }
  "
    CAN_BUILD_OUTLINE_ATOMICS
  )
  if(CAN_BUILD_OUTLINE_ATOMICS)
    set("${OUTPUT_VAR}" -moutline-atomics PARENT_SCOPE)
  else()
    set("${OUTPUT_VAR}" PARENT_SCOPE)
  endif()
endfunction()

get_outline_atomics_option(MUJOCO_OUTLINE_ATOMICS_OPTION)

option(MUJOCO_BUILD_MACOS_FRAMEWORKS "Build libraries as macOS Frameworks" OFF)

# Get some extra link options.
include(MujocoLinkOptions)
get_mujoco_extra_link_options(EXTRA_LINK_OPTIONS)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR (CMAKE_CXX_COMPILER_ID MATCHES "Clang" AND NOT MSVC))
  set(EXTRA_COMPILE_OPTIONS
      -Werror
      -Wall
      -Wpedantic
      -Wimplicit-fallthrough
      -Wunused
      -Wvla
      -Wno-int-in-bool-context
      -Wno-psabi
      -Wno-sign-compare
      -Wno-unknown-pragmas
  )
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    # Set -Wimplicit-fallthrough=5 to only allow fallthrough annotation via __attribute__.
    set(EXTRA_COMPILE_OPTIONS ${EXTRA_COMPILE_OPTIONS} -Wimplicit-fallthrough=5
                              -Wno-maybe-uninitialized
    )
  endif()
endif()

# Provide a user-facing option to control Link-Time Optimization (LTO/IPO).
# When ON (the default), LTO is enabled for non-Debug builds unless the caller
# has already set CMAKE_INTERPROCEDURAL_OPTIMIZATION explicitly.
# Users can disable LTO entirely with -DMUJOCO_ENABLE_LTO=OFF.
option(MUJOCO_ENABLE_LTO "Enable Link-Time Optimization (LTO) for non-Debug builds." ON)

if(MUJOCO_ENABLE_LTO)
  if(NOT DEFINED CMAKE_INTERPROCEDURAL_OPTIMIZATION AND (CMAKE_BUILD_TYPE AND NOT CMAKE_BUILD_TYPE STREQUAL "Debug"))
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)
  endif()
endif()

option(MUJOCO_PGO_GENERATE "Build with Clang IR PGO instrumentation enabled." OFF)
set(MUJOCO_PGO_USE_PROFILE
    ""
    CACHE FILEPATH "Path to a merged .profdata file for Clang IR PGO."
)
mark_as_advanced(MUJOCO_PGO_GENERATE MUJOCO_PGO_USE_PROFILE)

set(MUJOCO_PGO_COMPILE_OPTIONS)
set(MUJOCO_PGO_LINK_OPTIONS)
if(MUJOCO_PGO_GENERATE AND MUJOCO_PGO_USE_PROFILE)
  message(FATAL_ERROR "MUJOCO_PGO_GENERATE and MUJOCO_PGO_USE_PROFILE are mutually exclusive.")
elseif(MUJOCO_PGO_GENERATE)
  if(MSVC OR NOT CMAKE_C_COMPILER_ID MATCHES "Clang" OR NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "MUJOCO_PGO_GENERATE requires non-MSVC Clang for C and C++.")
  endif()
  set(MUJOCO_PGO_COMPILE_OPTIONS -fprofile-generate)
  set(MUJOCO_PGO_LINK_OPTIONS -fprofile-generate)
elseif(MUJOCO_PGO_USE_PROFILE)
  if(MSVC OR NOT CMAKE_C_COMPILER_ID MATCHES "Clang" OR NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "MUJOCO_PGO_USE_PROFILE requires non-MSVC Clang for C and C++.")
  endif()
  get_filename_component(_mujoco_pgo_profile "${MUJOCO_PGO_USE_PROFILE}" ABSOLUTE)
  if(NOT EXISTS "${_mujoco_pgo_profile}" OR IS_DIRECTORY "${_mujoco_pgo_profile}")
    message(FATAL_ERROR "PGO profile not found: ${_mujoco_pgo_profile}")
  endif()
  set(MUJOCO_PGO_COMPILE_OPTIONS "-fprofile-use=${_mujoco_pgo_profile}" -Wno-backend-plugin)
  unset(_mujoco_pgo_profile)
endif()

include(MujocoHarden)
set(EXTRA_COMPILE_OPTIONS ${EXTRA_COMPILE_OPTIONS} ${MUJOCO_HARDEN_COMPILE_OPTIONS})
set(EXTRA_LINK_OPTIONS ${EXTRA_LINK_OPTIONS} ${MUJOCO_HARDEN_LINK_OPTIONS})

if(WIN32)
  add_definitions(-D_CRT_SECURE_NO_WARNINGS -D_CRT_SECURE_NO_DEPRECATE -DNOMINMAX)
endif()
