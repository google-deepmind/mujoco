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

set(MUJOCO_URL_openxr
    https://github.com/KhronosGroup/OpenXR-SDK-Source/archive/refs/tags/release-1.0.34.zip
    CACHE STRING "Link to fetch `openxr`."
)

set(MUJOCO_URL_HASH_openxr
    924a94a2da0b5ef8e82154c623d88644 # 1.0.34
    CACHE STRING "URL hash to check fetched `openxr`."
)

mark_as_advanced(MUJOCO_URL_openxr)
mark_as_advanced(MUJOCO_URL_HASH_openxr)

project(
  mujoco_simulate
  VERSION 4.2.1
  DESCRIPTION "MuJoCo simulate binaries"
  HOMEPAGE_URL "https://mujoco.org"
)

enable_language(C)
enable_language(CXX)
if(APPLE)
  enable_language(OBJC)
  enable_language(OBJCXX)
endif()

option(SIMULATE_BUILD_EXECUTABLE "Build the simulate executable binary." ON)
option(SIMULATE_GLFW_DYNAMIC_SYMBOLS "Whether to resolve GLFW symbols dynamically." OFF)
# XR code only supports Windows, so it is only enabled by default there.
option(SIMULATE_BUILD_XR "Build XR-enabled simulate library and executable in addition to the normal ones." ${WIN32})

# Check if we are building as standalone project.
set(SIMULATE_STANDALONE OFF)
set(_INSTALL_SIMULATE ON)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(SIMULATE_STANDALONE ON)
  # If standalone, do not install the samples.
  set(_INSTALL_SIMULATE OFF)
endif()

find_package(Threads REQUIRED)

set(MUJOCO_SIMULATE_COMPILE_OPTIONS)
set(MUJOCO_SIMULATE_LINK_OPTIONS)

if(SIMULATE_STANDALONE)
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
    list(APPEND MUJOCO_SIMULATE_LINK_OPTIONS /STACK:16777216)
  elseif(WIN32)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang" AND CMAKE_CXX_SIMULATE_ID STREQUAL "MSVC")
      list(APPEND MUJOCO_SIMULATE_LINK_OPTIONS -Wl,/STACK:16777216)
    else()
      list(APPEND MUJOCO_SIMULATE_LINK_OPTIONS -Wl,--stack,16777216)
    endif()
  endif()

  include(FetchContent)

  option(MUJOCO_SIMULATE_USE_SYSTEM_MUJOCO "Use installed MuJoCo version." ON)
  if(NOT TARGET mujoco::mujoco)
    if(MUJOCO_SIMULATE_USE_SYSTEM_MUJOCO)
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

  option(MUJOCO_SIMULATE_USE_SYSTEM_GLFW "Use installed GLFW version." OFF)
  if(NOT TARGET glfw)
    if(MUJOCO_SIMULATE_USE_SYSTEM_GLFW)
      find_package(glfw3 REQUIRED)
    else()
      # Keep in sync with cmake/third_party_deps/glfw.cmake.
      option(MUJOCO_EXTRAS_STATIC_GLFW "Link simulate against GLFW statically." ON)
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

  if(NOT TARGET lodepng)
    # Keep in sync with cmake/third_party_deps/lodepng.cmake.
    FetchContent_Declare(
      lodepng
      GIT_REPOSITORY https://github.com/lvandeve/lodepng.git
      GIT_TAG 7b2893e35891c0c85bee5595caafaf3c2044b409
    )
    FetchContent_MakeAvailable(lodepng)
    if(NOT TARGET lodepng)
      add_library(
        lodepng OBJECT "${lodepng_SOURCE_DIR}/lodepng.cpp" "${lodepng_SOURCE_DIR}/lodepng.h"
      )
      set_target_properties(lodepng PROPERTIES POSITION_INDEPENDENT_CODE ON)
      target_include_directories(lodepng PUBLIC "${lodepng_SOURCE_DIR}")
    endif()
  endif()
else()
  enforce_mujoco_macosx_min_version()
  include(third_party_deps/glfw)
  include(third_party_deps/lodepng)

  list(APPEND MUJOCO_SIMULATE_COMPILE_OPTIONS ${AVX_COMPILE_OPTIONS} ${EXTRA_COMPILE_OPTIONS})
  list(APPEND MUJOCO_SIMULATE_LINK_OPTIONS ${EXTRA_LINK_OPTIONS})

  if(MUJOCO_HARDEN)
    if(WIN32)
      list(APPEND MUJOCO_SIMULATE_LINK_OPTIONS -Wl,/DYNAMICBASE)
    else()
      list(APPEND MUJOCO_SIMULATE_COMPILE_OPTIONS -fPIE -fPIC)
      if(APPLE)
        list(APPEND MUJOCO_SIMULATE_LINK_OPTIONS -Wl,-pie)
      else()
        list(APPEND MUJOCO_SIMULATE_LINK_OPTIONS -pie)
      endif()
    endif()
  endif()
endif()

# Simulate library
add_library(platform_ui_adapter OBJECT)
target_sources(
  platform_ui_adapter
  PUBLIC glfw_adapter.h glfw_dispatch.h platform_ui_adapter.h
  PRIVATE glfw_adapter.cc glfw_dispatch.cc platform_ui_adapter.cc
)
target_compile_options(platform_ui_adapter PRIVATE ${MUJOCO_SIMULATE_COMPILE_OPTIONS})
if(APPLE)
  target_sources(platform_ui_adapter PUBLIC glfw_corevideo.h PRIVATE glfw_corevideo.mm)
  set_source_files_properties(glfw_corevideo.mm PROPERTIES COMPILE_FLAGS -Wno-deprecated-declarations)
  target_link_libraries(platform_ui_adapter PUBLIC "-framework CoreVideo")
endif()
target_include_directories(
  platform_ui_adapter PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
                             $<TARGET_PROPERTY:glfw,INTERFACE_INCLUDE_DIRECTORIES>
)
target_link_libraries(platform_ui_adapter PUBLIC mujoco::mujoco)
if(SIMULATE_GLFW_DYNAMIC_SYMBOLS)
  target_compile_definitions(platform_ui_adapter PUBLIC mjGLFW_DYNAMIC_SYMBOLS)
endif()
add_library(mujoco::platform_ui_adapter ALIAS platform_ui_adapter)

add_library(libmujoco_simulate STATIC $<TARGET_OBJECTS:platform_ui_adapter> $<TARGET_OBJECTS:lodepng>)
set_target_properties(libmujoco_simulate PROPERTIES OUTPUT_NAME simulate)
add_library(mujoco::libmujoco_simulate ALIAS libmujoco_simulate)
set_target_properties(libmujoco_simulate PROPERTIES PUBLIC_HEADER "simulate.h;platform_ui_adapter.h;glfw_adapter.h;glfw_dispatch.h;glfw_corevideo.h;array_safety.h")


target_sources(
  libmujoco_simulate
  PRIVATE simulate.cc
)
target_include_directories(libmujoco_simulate
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
    PRIVATE
        $<TARGET_PROPERTY:lodepng,INTERFACE_INCLUDE_DIRECTORIES>
)
if(NOT SIMULATE_STANDALONE)
  target_include_directories(
    libmujoco_simulate PUBLIC $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/simulate>
  )
endif()
target_compile_options(libmujoco_simulate PRIVATE ${MUJOCO_SIMULATE_COMPILE_OPTIONS})
target_link_libraries(libmujoco_simulate PUBLIC mujoco::mujoco)
target_link_options(libmujoco_simulate PRIVATE ${MUJOCO_SIMULATE_LINK_OPTIONS})

if(APPLE)
  target_sources(libmujoco_simulate PRIVATE macos_gui.mm)
  target_link_libraries(libmujoco_simulate PUBLIC "-framework Cocoa")
endif()

# Simulate library with XR
if(SIMULATE_BUILD_XR)
  # Fetch OpenXR dependency.
  if(NOT TARGET openxr)
    FetchContent_Declare(
        openxr
        URL_HASH MD5=${MUJOCO_URL_HASH_openxr}
        URL ${MUJOCO_URL_openxr}
            SOURCE_DIR
            openxr
    )
    FetchContent_MakeAvailable(OpenXR)
  endif()

  add_library(platform_ui_adapter_xr OBJECT)
  target_sources(
    platform_ui_adapter_xr
    PUBLIC glfw_adapter.h glfw_dispatch.h platform_ui_adapter.h
    PRIVATE glfw_adapter.cc glfw_dispatch.cc platform_ui_adapter.cc
  )
  target_compile_options(platform_ui_adapter_xr PRIVATE ${MUJOCO_SIMULATE_COMPILE_OPTIONS})
  target_include_directories(
    platform_ui_adapter_xr PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
                                  $<TARGET_PROPERTY:glfw,INTERFACE_INCLUDE_DIRECTORIES>
  )
  target_link_libraries(platform_ui_adapter_xr PUBLIC mujoco::mujoco)
  if(SIMULATE_GLFW_DYNAMIC_SYMBOLS)
    target_compile_definitions(platform_ui_adapter_xr PUBLIC mjGLFW_DYNAMIC_SYMBOLS)
  endif()
  # DEFINE to change the code
  target_compile_definitions(platform_ui_adapter_xr PUBLIC mjBUILDSIMULATEXR)
  add_library(mujoco::platform_ui_adapter_xr ALIAS platform_ui_adapter_xr)

  add_library(
    libmujoco_simulate_xr STATIC $<TARGET_OBJECTS:platform_ui_adapter_xr> $<TARGET_OBJECTS:lodepng>
  )
  set_target_properties(libmujoco_simulate_xr PROPERTIES OUTPUT_NAME simulate_xr)
  add_library(mujoco::libmujoco_simulate_xr ALIAS libmujoco_simulate_xr)

  target_sources(
    libmujoco_simulate_xr
    PRIVATE simulate.cc
            simulate_xr/simulate_xr_imports.h
            simulate_xr/simulate_xr_controllers.h
            simulate_xr/simulate_xr_controllers.cc
            simulate_xr/simulate_xr.h
            simulate_xr/simulate_xr.cc
            simulate_xr/glad/glad.h
            simulate_xr/glad/glad.c
  )
  target_include_directories(
    libmujoco_simulate_xr
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
           # From OpenXR repo
           "${openxr_SOURCE_DIR}/src/common"
           "${openxr_SOURCE_DIR}/external/include"
    PRIVATE $<TARGET_PROPERTY:lodepng,INTERFACE_INCLUDE_DIRECTORIES>
            $<TARGET_PROPERTY:glfw,INTERFACE_INCLUDE_DIRECTORIES>
  )
  # DEFINE to change the code, propagates to everything that links to the XR library
  target_compile_definitions(libmujoco_simulate_xr PUBLIC mjBUILDSIMULATEXR)
  target_compile_options(libmujoco_simulate_xr PRIVATE ${MUJOCO_SIMULATE_COMPILE_OPTIONS})
  target_link_libraries(libmujoco_simulate_xr PUBLIC mujoco::mujoco openxr_loader)
  target_link_options(libmujoco_simulate_xr PRIVATE ${MUJOCO_SIMULATE_LINK_OPTIONS})
endif()

# Build simulate executable
if(SIMULATE_BUILD_EXECUTABLE)
  set(SIMULATE_RESOURCE_FILES "")
  if(APPLE AND NOT SIMULATE_STANDALONE AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../dist/mujoco.icns")
    set(SIMULATE_RESOURCE_FILES ${CMAKE_CURRENT_SOURCE_DIR}/../dist/mujoco.icns)
  elseif(WIN32 AND NOT SIMULATE_STANDALONE AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../dist/simulate.rc")
    set(SIMULATE_RESOURCE_FILES ${CMAKE_CURRENT_SOURCE_DIR}/../dist/simulate.rc)
  endif()

  add_executable(simulate main.cc array_safety.h ${SIMULATE_RESOURCE_FILES})
  target_compile_options(simulate PUBLIC ${MUJOCO_SIMULATE_COMPILE_OPTIONS})
  if(WIN32 AND NOT SIMULATE_STANDALONE AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../dist/mujoco.ico")
    add_custom_command(
      TARGET simulate
      PRE_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy ${CMAKE_CURRENT_SOURCE_DIR}/../dist/mujoco.ico
              ${CMAKE_CURRENT_SOURCE_DIR}
    )
    add_custom_command(
      TARGET simulate
      POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E rm ${CMAKE_CURRENT_SOURCE_DIR}/mujoco.ico
    )
  endif()

  target_link_libraries(
    simulate
    libmujoco_simulate
    mujoco::mujoco
    glfw
    Threads::Threads
  )

  if(APPLE)
    target_link_libraries(simulate "-framework CoreVideo")
  endif()

  target_link_options(simulate PRIVATE ${MUJOCO_SIMULATE_LINK_OPTIONS})

  set(SIMULATE_EXECUTABLES simulate)

  # Build simulate executable with XR
  if(SIMULATE_BUILD_XR)
    add_executable(simulate_xr main.cc array_safety.h ${SIMULATE_RESOURCE_FILES})
    target_compile_options(simulate_xr PUBLIC ${MUJOCO_SIMULATE_COMPILE_OPTIONS})
    target_link_libraries(
      simulate_xr
      libmujoco_simulate_xr
      mujoco::mujoco
      glfw
      Threads::Threads
    )

    target_link_options(simulate_xr PRIVATE ${MUJOCO_SIMULATE_LINK_OPTIONS})

    list(APPEND SIMULATE_EXECUTABLES simulate_xr)
  endif()

  if(APPLE AND MUJOCO_BUILD_MACOS_FRAMEWORKS AND NOT SIMULATE_STANDALONE)
    set_target_properties(
      simulate
      PROPERTIES INSTALL_RPATH @executable_path/../Frameworks
                 BUILD_WITH_INSTALL_RPATH TRUE
                 RESOURCE ${SIMULATE_RESOURCE_FILES}
                 MACOSX_BUNDLE TRUE
                 MACOSX_BUNDLE_INFO_PLIST ${CMAKE_CURRENT_SOURCE_DIR}/../dist/Info.plist.simulate.in
                 MACOSX_BUNDLE_BUNDLE_NAME "MuJoCo"
                 MACOSX_BUNDLE_GUI_IDENTIFIER "org.mujoco.mujoco"
                 MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
                 MACOSX_BUNDLE_INFO_STRING ${PROJECT_VERSION}
                 MACOSX_BUNDLE_LONG_VERSION_STRING ${PROJECT_VERSION}
                 MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION}
                 MACOSX_BUNDLE_ICON_FILE "mujoco.icns"
                 MACOSX_BUNDLE_COPYRIGHT "Copyright 2021 DeepMind Technologies Limited."
    )

    macro(embed_in_bundle target)
      add_dependencies(${target} simulate)
      set_target_properties(
        ${target}
        PROPERTIES INSTALL_RPATH @executable_path/../Frameworks
                   BUILD_WITH_INSTALL_RPATH TRUE
                   RUNTIME_OUTPUT_DIRECTORY $<TARGET_FILE_DIR:simulate>
      )
    endmacro()

    if(TARGET mujoco_filament)
      add_dependencies(simulate mujoco_filament)
    endif()

    # Embed mujoco.framework inside the App bundle ane move the icon file over too.
    add_custom_command(
      TARGET simulate
      POST_BUILD
      COMMAND mkdir -p $<TARGET_FILE_DIR:simulate>/../Frameworks
      COMMAND rm -rf $<TARGET_FILE_DIR:simulate>/../Frameworks/mujoco.framework
      COMMAND cp -a $<TARGET_FILE_DIR:mujoco::mujoco>/../../../mujoco.framework
              $<TARGET_FILE_DIR:simulate>/../Frameworks/
      # Delete the symlink and the TBD, otherwise we can't sign and notarize.
      COMMAND rm -rf $<TARGET_FILE_DIR:simulate>/../Frameworks/mujoco.framework/mujoco.tbd
      COMMAND rm -rf
              $<TARGET_FILE_DIR:simulate>/../Frameworks/mujoco.framework/Versions/A/libmujoco.dylib
    )
  endif()

  # Do not install if macOS Bundles are created as RPATH is managed manually there.
  if(APPLE AND MUJOCO_BUILD_MACOS_FRAMEWORKS AND NOT SIMULATE_STANDALONE)
    set(_INSTALL_SIMULATE OFF)
  endif()

  if(_INSTALL_SIMULATE)

    include(TargetAddRpath)

    # Add support to RPATH for the samples.
    target_add_rpath(
      TARGETS
      ${SIMULATE_EXECUTABLES}
      INSTALL_DIRECTORY
      "${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_BINDIR}"
      LIB_DIRS
      "${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBDIR}"
      DEPENDS
      MUJOCO_ENABLE_RPATH
    )

    get_target_property(MJ_GLFW_IMPORTED glfw IMPORTED)
    get_target_property(MJ_GLFW_LIBRARY_TYPE glfw TYPE)
    if(NOT MJ_GLFW_IMPORTED AND MJ_GLFW_LIBRARY_TYPE STREQUAL SHARED_LIBRARY)
      # We downloaded GLFW as a shared library, so install it alongside simulate.
      install(
        TARGETS glfw
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT simulate
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT simulate
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT simulate
        PUBLIC_HEADER DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} COMPONENT simulate
      )
    endif()

    install(
      TARGETS ${SIMULATE_EXECUTABLES}
      RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT simulate
      LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT simulate
      ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT simulate
      BUNDLE DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT simulate
      PUBLIC_HEADER DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}" COMPONENT simulate
    )

    # Specify public headers for libmujoco_simulate

    install(
      TARGETS libmujoco_simulate
      RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT simulate
      LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT simulate
      ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT simulate
      PUBLIC_HEADER DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/simulate" COMPONENT simulate
    )
  endif()
endif()
