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

cmake_minimum_required(VERSION 3.16)

# INTERPROCEDURAL_OPTIMIZATION is enforced when enabled.
set(CMAKE_POLICY_DEFAULT_CMP0069 NEW)
# Default to GLVND if available.
set(CMAKE_POLICY_DEFAULT_CMP0072 NEW)
# Allow normal variables to override option() in FetchContent dependencies.
set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)

# This line has to appear before 'PROJECT' in order to be able to disable incremental linking
set(MSVC_INCREMENTAL_DEFAULT ON)

project(
  mujoco_samples
  VERSION 4.1.1
  DESCRIPTION "MuJoCo samples binaries"
  HOMEPAGE_URL "https://mujoco.org"
)

enable_language(C)
enable_language(CXX)
if(APPLE)
  enable_language(OBJC)
  enable_language(OBJCXX)
endif()

# Check if we are building as standalone project.
set(SAMPLE_STANDALONE OFF)
set(_INSTALL_SAMPLES ON)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(SAMPLE_STANDALONE ON)
  # If standalone, do not install the samples.
  set(_INSTALL_SAMPLES OFF)
endif()

find_package(Threads REQUIRED)

set(MUJOCO_SAMPLE_COMPILE_OPTIONS)
set(MUJOCO_SAMPLE_LINK_OPTIONS)

if(SAMPLE_STANDALONE)
  set(CMAKE_C_STANDARD 11)
  set(CMAKE_C_STANDARD_REQUIRED ON)
  set(CMAKE_C_EXTENSIONS OFF)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)

  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  endif()

  set(CMAKE_POSITION_INDEPENDENT_CODE ON)

  if(WIN32)
    add_compile_definitions(_CRT_SECURE_NO_WARNINGS _CRT_SECURE_NO_DEPRECATE NOMINMAX)
  endif()

  if(MSVC)
    list(APPEND MUJOCO_SAMPLE_LINK_OPTIONS /STACK:16777216)
  elseif(WIN32)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang" AND CMAKE_CXX_SIMULATE_ID STREQUAL "MSVC")
      list(APPEND MUJOCO_SAMPLE_LINK_OPTIONS -Wl,/STACK:16777216)
    else()
      list(APPEND MUJOCO_SAMPLE_LINK_OPTIONS -Wl,--stack,16777216)
    endif()
  endif()

  include(FetchContent)

  option(MUJOCO_SAMPLES_USE_SYSTEM_MUJOCO "Use installed MuJoCo version." ON)
  if(NOT TARGET mujoco::mujoco)
    if(MUJOCO_SAMPLES_USE_SYSTEM_MUJOCO)
      find_package(mujoco REQUIRED)
    else()
      set(MUJOCO_BUILD_EXAMPLES OFF)
      set(MUJOCO_BUILD_SIMULATE OFF)
      set(MUJOCO_BUILD_STUDIO OFF)
      set(MUJOCO_BUILD_TESTS OFF)
      set(MUJOCO_TEST_PYTHON_UTIL OFF)
      FetchContent_Declare(
        mujoco
        GIT_REPOSITORY https://github.com/google-deepmind/mujoco.git
        GIT_TAG main
      )
      FetchContent_MakeAvailable(mujoco)
    endif()
  endif()

  option(MUJOCO_SAMPLES_USE_SYSTEM_GLFW "Use installed GLFW version." OFF)
  if(NOT TARGET glfw)
    if(MUJOCO_SAMPLES_USE_SYSTEM_GLFW)
      find_package(glfw3 REQUIRED)
    else()
      # Keep in sync with cmake/third_party_deps/glfw.cmake.
      option(MUJOCO_EXTRAS_STATIC_GLFW "Link MuJoCo sample apps against GLFW statically." ON)
      if(MUJOCO_EXTRAS_STATIC_GLFW)
        if(DEFINED BUILD_SHARED_LIBS)
          set(_MUJOCO_GLFW_BUILD_SHARED_LIBS_OLD "${BUILD_SHARED_LIBS}")
          set(_MUJOCO_GLFW_BUILD_SHARED_LIBS_WAS_DEFINED TRUE)
        else()
          set(_MUJOCO_GLFW_BUILD_SHARED_LIBS_WAS_DEFINED FALSE)
        endif()
        set(BUILD_SHARED_LIBS OFF CACHE INTERNAL "Build SHARED libraries")
      endif()

      set(GLFW_BUILD_EXAMPLES OFF)
      set(GLFW_BUILD_TESTS OFF)
      set(GLFW_BUILD_DOCS OFF)
      set(GLFW_INSTALL OFF)
      FetchContent_Declare(
        glfw3
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG 7b6aead9fb88b3623e3b3725ebb42670cbe4c579
      )
      FetchContent_MakeAvailable(glfw3)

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
    endif()
  endif()
else()
  if(APPLE)
    add_compile_options(${MUJOCO_MACOS_COMPILE_OPTIONS})
  endif()
  include(third_party_deps/glfw)
  if(MUJOCO_USE_FILAMENT)
    include(third_party_deps/lodepng)
  endif()

  list(APPEND MUJOCO_SAMPLE_COMPILE_OPTIONS ${AVX_COMPILE_OPTIONS} ${EXTRA_COMPILE_OPTIONS})
  list(APPEND MUJOCO_SAMPLE_LINK_OPTIONS ${EXTRA_LINK_OPTIONS})

  if(MUJOCO_HARDEN)
    if(WIN32)
      list(APPEND MUJOCO_SAMPLE_LINK_OPTIONS -Wl,/DYNAMICBASE)
    else()
      list(APPEND MUJOCO_SAMPLE_COMPILE_OPTIONS -fPIE)
      if(APPLE)
        list(APPEND MUJOCO_SAMPLE_LINK_OPTIONS -Wl,-pie)
      else()
        list(APPEND MUJOCO_SAMPLE_LINK_OPTIONS -pie)
      endif()
    endif()
  endif()
endif()

# Build sample binaries
add_executable(compile compile.cc)
target_compile_options(compile PUBLIC ${MUJOCO_SAMPLE_COMPILE_OPTIONS})
target_link_libraries(compile Threads::Threads)
target_link_options(
  compile PRIVATE ${MUJOCO_SAMPLE_LINK_OPTIONS} ${MUJOCO_MACOS_LINK_OPTIONS}
)

# Build sample binaries
add_executable(dependencies dependencies.cc)
target_compile_options(dependencies PUBLIC ${MUJOCO_SAMPLE_COMPILE_OPTIONS})
target_link_libraries(dependencies Threads::Threads)
target_link_options(
  dependencies PRIVATE ${MUJOCO_SAMPLE_LINK_OPTIONS} ${MUJOCO_MACOS_LINK_OPTIONS}
)

add_executable(testspeed testspeed.cc)
target_compile_options(testspeed PUBLIC ${MUJOCO_SAMPLE_COMPILE_OPTIONS})
target_link_libraries(testspeed Threads::Threads)
target_link_options(
  testspeed PRIVATE ${MUJOCO_SAMPLE_LINK_OPTIONS} ${MUJOCO_MACOS_LINK_OPTIONS}
)

target_link_libraries(compile mujoco::mujoco)
target_link_libraries(dependencies mujoco::mujoco)
target_link_libraries(testspeed mujoco::mujoco)

# Build samples that require GLFW.

add_executable(basic basic.cc)
target_compile_options(basic PUBLIC ${MUJOCO_SAMPLE_COMPILE_OPTIONS})
target_link_libraries(
  basic
  mujoco::mujoco
  glfw
  Threads::Threads
)
target_link_options(
  basic PRIVATE ${MUJOCO_SAMPLE_LINK_OPTIONS} ${MUJOCO_MACOS_LINK_OPTIONS}
)

if(MUJOCO_USE_FILAMENT AND NOT SAMPLE_STANDALONE)
  add_executable(render render.cc)
  target_compile_options(render PUBLIC ${MUJOCO_SAMPLE_COMPILE_OPTIONS})
  if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(render PRIVATE -Wno-gnu-anonymous-struct -Wno-nested-anon-types)
  endif()
  target_link_libraries(
    render
    mujoco::mujoco
    mujoco::filament
    lodepng
    Threads::Threads
  )
  target_link_options(render PRIVATE ${MUJOCO_SAMPLE_LINK_OPTIONS})
  if(APPLE AND DEFINED MUJOCO_MACOSX_VERSION_MIN)
    # Omit -Wl,-no_weak_imports: Filament uses guarded @available(...) checks.
    target_link_options(render PRIVATE -mmacosx-version-min=${MUJOCO_MACOSX_VERSION_MIN})
  endif()

  # Filament assets (compiled shaders, IBL) are staged into
  # ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/assets by mujoco_filament_runtime_assets
  # (and into mujoco.framework/Versions/A/Resources/assets on macOS frameworks),
  # which mujoco::filament already depends on.
endif()

if(APPLE AND MUJOCO_BUILD_MACOS_FRAMEWORKS AND NOT SAMPLE_STANDALONE)
  embed_in_bundle(basic simulate)
  embed_in_bundle(compile simulate)
  embed_in_bundle(dependencies simulate)
  embed_in_bundle(testspeed simulate)
  if(MUJOCO_USE_FILAMENT)
    embed_in_bundle(render simulate)
  endif()
endif()

# Do not install if macOS Bundles are created as RPATH is managed manually there.
if(APPLE AND MUJOCO_BUILD_MACOS_FRAMEWORKS)
  set(_INSTALL_SAMPLES OFF)
endif()

if(_INSTALL_SAMPLES)

  include(TargetAddRpath)

  # Add support to RPATH for the samples.
  set(MUJOCO_INSTALL_SAMPLES
      basic
      compile
      dependencies
      testspeed
  )
  if(MUJOCO_USE_FILAMENT AND NOT SAMPLE_STANDALONE)
    list(APPEND MUJOCO_INSTALL_SAMPLES render)
  endif()

  target_add_rpath(
    TARGETS
    ${MUJOCO_INSTALL_SAMPLES}
    INSTALL_DIRECTORY
    "${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_BINDIR}"
    LIB_DIRS
    "${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBDIR}"
    DEPENDS
    MUJOCO_ENABLE_RPATH
  )

  install(
    TARGETS ${MUJOCO_INSTALL_SAMPLES}
    RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT samples
    LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT samples
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT samples
    BUNDLE DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT samples
    PUBLIC_HEADER DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} COMPONENT samples
  )

  get_target_property(MJ_GLFW_IMPORTED glfw IMPORTED)
  get_target_property(MJ_GLFW_LIBRARY_TYPE glfw TYPE)
  if(NOT MJ_GLFW_IMPORTED AND MJ_GLFW_LIBRARY_TYPE STREQUAL SHARED_LIBRARY)
    # We downloaded GLFW as a shared library, so install it alongside the samples.
    install(
      TARGETS glfw
      RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT samples
      LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT samples
      ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT samples
      PUBLIC_HEADER DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} COMPONENT samples
    )
  endif()
endif()
