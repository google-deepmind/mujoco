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

cmake_minimum_required(VERSION 3.16)

set(MUJOCO_FILAMENT_TARGET_NAME mujoco_filament)

if(EMSCRIPTEN)
    add_library(${MUJOCO_FILAMENT_TARGET_NAME} STATIC)
    target_compile_definitions(${MUJOCO_FILAMENT_TARGET_NAME}
        PUBLIC MJRF_STATIC
        PRIVATE MJ_STATIC
    )
else()
    add_library(${MUJOCO_FILAMENT_TARGET_NAME} SHARED)
    target_compile_definitions(${MUJOCO_FILAMENT_TARGET_NAME}
        PRIVATE MUJOCO_FILAMENT_DLL_EXPORTS
    )
endif()

target_sources(${MUJOCO_FILAMENT_TARGET_NAME}
    PRIVATE
        mjrfilament.cc
        core/builtins.cc
        core/builtins.h
        core/filament_context.cc
        core/filament_context.h
        core/filament_platform_factory.cc
        core/filament_platform_factory.h
        core/filament_resource_provider.cc
        core/filament_resource_provider.h
        core/imgui_editor.h
        core/imgui_editor.cc
        core/light.cc
        core/light.h
        core/material_manager.cc
        core/material_manager.h
        core/mesh.cc
        core/mesh.h
        core/object_manager.cc
        core/object_manager.h
        core/outliner.cc
        core/outliner.h
        core/reflection_manager.cc
        core/reflection_manager.h
        core/releaser.h
        core/render_target.cc
        core/render_target.h
        core/renderable.cc
        core/renderable.h
        core/scene_view.cc
        core/scene_view.h
        core/texture.cc
        core/texture.h
        core/vtable.cc
        support/filament_util.h
        support/filament_util.cc
        support/mesh_util.h
        support/mesh_util.cc
        support/mjrf_ptr.h
        support/model_decorations.h
        support/model_decorations.cc
        support/model_lights.h
        support/model_lights.cc
        support/model_renderables.h
        support/model_renderables.cc
        support/model_resources.h
        support/model_resources.cc
        support/renderer.h
        support/renderer.cc
        private/types.h
)

include(third_party_deps/dear_imgui)
include(third_party_deps/filament)

target_include_directories(${MUJOCO_FILAMENT_TARGET_NAME}
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>
        $<BUILD_INTERFACE:$<TARGET_PROPERTY:filament,INTERFACE_INCLUDE_DIRECTORIES>>
)

target_link_libraries(${MUJOCO_FILAMENT_TARGET_NAME}
    PUBLIC
        mujoco
    PRIVATE
        dear_imgui
        filament
        image       # provided by filament
        ktxreader   # provided by filament
)

if(NOT EMSCRIPTEN)
    target_compile_options(${MUJOCO_FILAMENT_TARGET_NAME}
        PRIVATE
            ${MUJOCO_MACOS_COMPILE_OPTIONS}
            ${MUJOCO_HARDEN_COMPILE_OPTIONS}
    )
    set(_mujoco_filament_link_opts ${EXTRA_LINK_OPTIONS})
    list(FILTER _mujoco_filament_link_opts EXCLUDE REGEX "STACK|stack")
    target_link_options(${MUJOCO_FILAMENT_TARGET_NAME} PRIVATE ${_mujoco_filament_link_opts})
    if(APPLE AND DEFINED MUJOCO_MACOSX_VERSION_MIN)
        # Omit -Wl,-no_weak_imports: Filament uses guarded @available(...) checks
        # that emit weak references (__availability_version_check, _dispatch_once_f).
        target_link_options(
            ${MUJOCO_FILAMENT_TARGET_NAME}
            PRIVATE -mmacosx-version-min=${MUJOCO_MACOSX_VERSION_MIN}
        )
    endif()
    if(UNIX AND NOT APPLE)
        target_link_options(${MUJOCO_FILAMENT_TARGET_NAME} PRIVATE "-Wl,--exclude-libs,ALL")
        set_target_properties(${MUJOCO_FILAMENT_TARGET_NAME} PROPERTIES
            BUILD_WITH_INSTALL_RPATH TRUE
            INSTALL_RPATH "$ORIGIN"
        )
    elseif(APPLE)
        if(MUJOCO_BUILD_MACOS_FRAMEWORKS)
            set_target_properties(${MUJOCO_FILAMENT_TARGET_NAME} PROPERTIES
                LIBRARY_OUTPUT_DIRECTORY "${CMAKE_LIBRARY_OUTPUT_DIRECTORY}/mujoco.framework/Versions/A"
                BUILD_WITH_INSTALL_NAME_DIR TRUE
                INSTALL_NAME_DIR "@rpath/mujoco.framework/Versions/A"
                BUILD_WITH_INSTALL_RPATH TRUE
                INSTALL_RPATH "@loader_path;@loader_path/../../.."
            )
        else()
            set_target_properties(${MUJOCO_FILAMENT_TARGET_NAME} PROPERTIES
                BUILD_WITH_INSTALL_RPATH TRUE
                INSTALL_RPATH "@loader_path"
            )
        endif()
    endif()

    if(NOT (APPLE AND MUJOCO_BUILD_MACOS_FRAMEWORKS))
        install(
            TARGETS ${MUJOCO_FILAMENT_TARGET_NAME}
            RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT runtime
            LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT runtime
            ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT dev
        )
    endif()
endif()

add_library(mujoco::filament ALIAS ${MUJOCO_FILAMENT_TARGET_NAME})

# Static Dear ImGui bridge kept outside libmujoco_filament so callers link it
# directly against their own Dear ImGui context (GImGui).
add_library(mujoco_filament_imgui_bridge STATIC
    support/imgui_bridge.cc
    support/imgui_bridge.h
)
target_include_directories(mujoco_filament_imgui_bridge
    PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>
)
target_link_libraries(mujoco_filament_imgui_bridge
    PUBLIC
        ${MUJOCO_FILAMENT_TARGET_NAME}
        dear_imgui
)
if(NOT EMSCRIPTEN)
    target_compile_options(mujoco_filament_imgui_bridge
        PRIVATE
            ${MUJOCO_MACOS_COMPILE_OPTIONS}
            ${MUJOCO_HARDEN_COMPILE_OPTIONS}
    )
endif()
add_library(mujoco::filament_imgui_bridge ALIAS mujoco_filament_imgui_bridge)

# Compile material shaders (.filamat) and stage the fallback IBL cubemap loaded
# at runtime via mujoco_filament's built-in "filament:" resource provider.
set(ASSETS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/assets")
set(OUTPUT_ASSETS_DIR "${CMAKE_CURRENT_BINARY_DIR}/assets")
file(MAKE_DIRECTORY ${OUTPUT_ASSETS_DIR})

file(COPY
    "${ASSETS_DIR}/ibl.ktx"
    DESTINATION ${OUTPUT_ASSETS_DIR}
)

set(MATC_EXECUTABLE matc)
file(GLOB MATERIAL_FILES CONFIGURE_DEPENDS "${ASSETS_DIR}/*.mat")

foreach(INPUT_FILE ${MATERIAL_FILES})
    get_filename_component(MATERIAL_NAME ${INPUT_FILE} NAME_WE)
    get_filename_component(MATERIAL_FILE ${INPUT_FILE} NAME)
    set(OUTPUT_FILE "${OUTPUT_ASSETS_DIR}/${MATERIAL_NAME}.filamat")

    if(CMAKE_SYSTEM_NAME STREQUAL "Emscripten")
        set(PRECOMPILED_FILE "${MUJOCO_NATIVE_BUILD_DIR}/src/render/filament/assets/${MATERIAL_NAME}.filamat")
        add_custom_command(
            OUTPUT ${OUTPUT_FILE}
            COMMAND ${CMAKE_COMMAND} -E copy
                ${PRECOMPILED_FILE}
                ${OUTPUT_FILE}
            DEPENDS ${PRECOMPILED_FILE}
            COMMENT "Copying precompiled material ${MATERIAL_NAME}.filamat"
        )
    else()
        add_custom_command(
            OUTPUT ${OUTPUT_FILE}
            COMMAND ${MATC_EXECUTABLE}
                --platform=all
                --api=vulkan
                --api=opengl
                --variant-filter skinning
                --optimize-size
                --output ${OUTPUT_FILE}
                ${INPUT_FILE}
            DEPENDS ${INPUT_FILE}
            DEPENDS matc
            COMMENT "Compiling ${MATERIAL_FILE}"
        )
    endif()

    list(APPEND MUJOCO_FILAMENT_ASSET_FILES ${OUTPUT_FILE})
endforeach()

list(APPEND MUJOCO_FILAMENT_ASSET_FILES "${OUTPUT_ASSETS_DIR}/ibl.ktx")

add_custom_target(mujoco_filament_assets DEPENDS ${MUJOCO_FILAMENT_ASSET_FILES})

if(APPLE AND MUJOCO_BUILD_MACOS_FRAMEWORKS)
    add_dependencies(${MUJOCO_FILAMENT_TARGET_NAME} mujoco_filament_assets)
    add_custom_command(
        TARGET ${MUJOCO_FILAMENT_TARGET_NAME}
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory
            $<TARGET_FILE_DIR:${MUJOCO_FILAMENT_TARGET_NAME}>/Resources/assets
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${MUJOCO_FILAMENT_ASSET_FILES}
            $<TARGET_FILE_DIR:${MUJOCO_FILAMENT_TARGET_NAME}>/Resources/assets
        COMMAND_EXPAND_LISTS
    )
else()
    # Stage Filament shaders and IBL once into the runtime assets directory so
    # mujoco_filament, mujoco_studio_assets, and sample/render do not race
    # writing the same files under parallel Ninja builds (especially on Windows).
    set(FILAMENT_RUNTIME_ASSETS_DIR "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/assets")
    add_custom_target(
        mujoco_filament_runtime_assets
        COMMAND ${CMAKE_COMMAND} -E make_directory "${FILAMENT_RUNTIME_ASSETS_DIR}"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            ${MUJOCO_FILAMENT_ASSET_FILES}
            "${FILAMENT_RUNTIME_ASSETS_DIR}"
        COMMAND_EXPAND_LISTS
        COMMENT "Staging Filament assets into ${FILAMENT_RUNTIME_ASSETS_DIR}"
    )
    add_dependencies(mujoco_filament_runtime_assets mujoco_filament_assets)
    if(EMSCRIPTEN)
        add_dependencies(${MUJOCO_FILAMENT_TARGET_NAME} mujoco_filament_assets)
    else()
        add_dependencies(${MUJOCO_FILAMENT_TARGET_NAME} mujoco_filament_runtime_assets)
        if(NOT WIN32)
            # On POSIX, libmujoco_filament lives under CMAKE_LIBRARY_OUTPUT_DIRECTORY
            # (which may be a multiarch subdir like lib/x86_64-linux-gnu); also stage
            # assets next to the library so module-relative lookup always succeeds.
            add_custom_command(
                TARGET ${MUJOCO_FILAMENT_TARGET_NAME}
                POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E make_directory
                    $<TARGET_FILE_DIR:${MUJOCO_FILAMENT_TARGET_NAME}>/assets
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    ${MUJOCO_FILAMENT_ASSET_FILES}
                    $<TARGET_FILE_DIR:${MUJOCO_FILAMENT_TARGET_NAME}>/assets
                COMMAND_EXPAND_LISTS
            )
        endif()
        install(
            FILES ${MUJOCO_FILAMENT_ASSET_FILES}
            DESTINATION "${CMAKE_INSTALL_BINDIR}/assets"
            COMPONENT runtime
        )
    endif()
endif()
