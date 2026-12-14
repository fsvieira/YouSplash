cmake_minimum_required(VERSION 3.24)
# SPDX-License-Identifier: MIT (own code; Qt under LGPLv3 — see THIRD-PARTY.md)
project(yousplash VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

# Portable (Windows) build: shaders are pre-compiled to SPIR-V by the host and
# shipped next to the executable, so the build must not try to run a native
# glslangValidator under the cross toolchain.
option(YOUSPLASH_PORTABLE "Portable build: use prebuilt shaders, no validation layer" OFF)

find_package(Qt6 REQUIRED COMPONENTS Gui Widgets Svg)
find_program(Qt6_LRELEASE_EXECUTABLE NAMES lrelease)
if(NOT Qt6_LRELEASE_EXECUTABLE)
    message(FATAL_ERROR "lrelease not found. Install Qt6 LinguistTools (e.g. 'sudo apt install qttools6-dev-tools').")
endif()
find_package(Vulkan REQUIRED)
find_package(Threads REQUIRED)

if(NOT YOUSPLASH_PORTABLE)
    find_program(GLSLANG_EXECUTABLE NAMES glslangValidator)
    if(NOT GLSLANG_EXECUTABLE)
        message(FATAL_ERROR "glslangValidator not found. Install glslang-tools (e.g. 'sudo apt install glslang-tools').")
    endif()
endif()

set(SHADER_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/shaders)
set(SHADER_BINARY_DIR ${CMAKE_BINARY_DIR}/shaders)

# Single source of truth: one entry per shader (name, stage, source file).
# SHADER_SOURCES and SHADER_SPV are generated from it via foreach, and the
# add_custom_command COMMAND is built from the same list.
set(YOUSPLASH_SHADERS
    "tex;vert;${SHADER_SOURCE_DIR}/tex.vert"
    "tex;frag;${SHADER_SOURCE_DIR}/tex.frag"
    "overlay;vert;${SHADER_SOURCE_DIR}/overlay.vert"
    "overlay;frag;${SHADER_SOURCE_DIR}/overlay.frag"
    "marker;vert;${SHADER_SOURCE_DIR}/marker.vert"
    "marker;frag;${SHADER_SOURCE_DIR}/marker.frag"
    "gizmo;vert;${SHADER_SOURCE_DIR}/gizmo.vert"
    "gizmo;frag;${SHADER_SOURCE_DIR}/gizmo.frag"
    "line;vert;${SHADER_SOURCE_DIR}/line.vert"
    "line;frag;${SHADER_SOURCE_DIR}/line.frag"
    "sphere;vert;${SHADER_SOURCE_DIR}/sphere.vert"
    "sphere;frag;${SHADER_SOURCE_DIR}/sphere.frag"
    "splat;vert;${SHADER_SOURCE_DIR}/splat.vert"
    "splat;frag;${SHADER_SOURCE_DIR}/splat.frag"
    "splat_init;comp;${SHADER_SOURCE_DIR}/splat_init.comp"
    "splat_sort;comp;${SHADER_SOURCE_DIR}/splat_sort.comp"
)

set(SHADER_SOURCES "")
set(SHADER_SPV "")
# Shaders are stored as flat name/ext/src triples; processed in groups of 3.
set(_shader_idx 0)
foreach(item IN LISTS YOUSPLASH_SHADERS)
    if(_shader_idx EQUAL 0)
        set(_sname "${item}")
    elseif(_shader_idx EQUAL 1)
        set(_sext "${item}")
    elseif(_shader_idx EQUAL 2)
        set(_ssrc "${item}")
        list(APPEND SHADER_SOURCES "${_ssrc}")
        list(APPEND SHADER_SPV "${SHADER_BINARY_DIR}/${_sname}.${_sext}.spv")
        if(NOT YOUSPLASH_PORTABLE)
            set(_out "${SHADER_BINARY_DIR}/${_sname}.${_sext}.spv")
            add_custom_command(
                OUTPUT "${_out}"
                COMMAND ${CMAKE_COMMAND} -E make_directory ${SHADER_BINARY_DIR}
                COMMAND ${GLSLANG_EXECUTABLE} -V "${_ssrc}" -o "${_out}"
                DEPENDS "${_ssrc}"
                COMMENT "Compiling GLSL shader ${_sname}.${_sext}"
                VERBATIM
            )
        endif()
        set(_shader_idx 0)
        continue()
    endif()
    math(EXPR _shader_idx "${_shader_idx} + 1")
endforeach()

# Translations: compile .ts into .qm with lrelease, then embed via qrc.
set(YOUSPLASH_TS_FILES "${CMAKE_CURRENT_SOURCE_DIR}/src/translations/yousplash_pt.ts")
set(YOUSPLASH_QM_FILES "")
foreach(ts_file ${YOUSPLASH_TS_FILES})
    get_filename_component(ts_name ${ts_file} NAME)
    string(REPLACE ".ts" ".qm" qm_name ${ts_name})
    set(qm_file "${CMAKE_CURRENT_SOURCE_DIR}/src/translations/${qm_name}")
    add_custom_command(
        OUTPUT "${qm_file}"
        COMMAND ${Qt6_LRELEASE_EXECUTABLE} "${ts_file}" -qm "${qm_file}"
        DEPENDS "${ts_file}"
        COMMENT "Releasing translations ${ts_name}"
        VERBATIM)
    list(APPEND YOUSPLASH_QM_FILES "${qm_file}")
endforeach()
add_custom_target(yousplash_translations ALL DEPENDS ${YOUSPLASH_QM_FILES})

add_executable(yousplash
    src/main.cpp
    src/main_window.cpp
    src/canvas.cpp
    src/sdf.cpp
    src/sdf_volume.cpp
    src/splat_volume.cpp
    src/splat_layers.cpp
    src/project_io.cpp
    src/ply_export.cpp
    src/ui/tool_strip.cpp
    src/ui/context_panel.cpp
    src/ui/slider_row.cpp
    src/ui/palette_widget.cpp
    src/ui/collapsible_section.cpp
    src/ui/layers_panel.cpp
    src/ui/icons.qrc
    src/translations/translations.qrc
    ${SHADER_SPV}
)

add_dependencies(yousplash yousplash_translations)

target_include_directories(yousplash PRIVATE src)

# Shader directory baked into the binary. Defaults to the build tree; a portable
# (Windows) build overrides it with a runtime-relative path so the shaders can
# ship next to the executable.
if(NOT DEFINED YOUSPLASH_SHADER_DIR_OVERRIDE)
    set(YOUSPLASH_SHADER_DIR_OVERRIDE "${SHADER_BINARY_DIR}")
endif()
target_compile_definitions(yousplash PRIVATE YOUSPLASH_SHADER_DIR="${YOUSPLASH_SHADER_DIR_OVERRIDE}")

if(YOUSPLASH_PORTABLE)
    target_compile_definitions(yousplash PRIVATE YOUSPLASH_PORTABLE)
endif()

target_link_libraries(yousplash PRIVATE Qt6::Gui Qt6::Widgets Qt6::Svg Vulkan::Vulkan Threads::Threads)

# Region-extrude gate: the 1:1 "surface + extrude" Add path (stampRegion). A
# synthetic full-square mask region must produce a solid slab whose footprint
# equals the drawn region (no halfWidth inflation), empty beyond the halo,
# thickness = 2*halfThick, an internal hole stays empty, ~1-Lipschitz with an
# exact-empty far halo, a thin line becomes a thin wall, and two blobs are both
# filled; deterministic.
add_executable(sdf_region_gate tests/sdf_region_gate.cpp src/sdf.cpp src/sdf_volume.cpp)
target_include_directories(sdf_region_gate PRIVATE src)
target_link_libraries(sdf_region_gate PRIVATE Threads::Threads)

# Splat-volume gate: the persistent-splat store (src/splat_volume). Emission is
# capped, buckets/dirty are correct, the AABB grows, packing round-trips and
# emission is deterministic.
add_executable(splat_volume_gate tests/splat_volume_gate.cpp src/splat_volume.cpp)
target_include_directories(splat_volume_gate PRIVATE src)

# Flatten gate: SplatVolume::modifyInRadius moves in-radius splats toward a plane,
# leaves out-of-radius splats untouched and marks touched cells dirty.
add_executable(splat_flatten_gate tests/splat_flatten_gate.cpp src/splat_volume.cpp)
target_include_directories(splat_flatten_gate PRIVATE src)

# Smooth gate: the Qt-free neighbour grid (src/splat_smooth.hpp) — one Laplacian
# pass reduces noise, an isolated point does not move (self-inclusion), points
# beyond Rn do not contribute, and the result is deterministic.
add_executable(splat_smooth_gate tests/splat_smooth_gate.cpp)
target_include_directories(splat_smooth_gate PRIVATE src)

# Eraser gate: the two-phase eraser core (src/splat_modifier.hpp) — the
# behind-front erase band selects only the in-band splats; the one-shot erase
# mutation cuts only their opacities; SplatVolume::removeCulled compacts the
# culled splats and recomputes count/AABB; deterministic.
add_executable(splat_erase_gate tests/splat_erase_gate.cpp src/splat_volume.cpp)
target_include_directories(splat_erase_gate PRIVATE src)

# Modifier gate: the Qt-free two-phase modifier core (src/splat_modifier.hpp)
# — EDT weight (0 at the edge, 1 inside the feather), the per-pixel front
# raster at a depth step, the carve scenario (front layer carved, deeper and
# back-face splats survive, re-capture carves deeper), front-layer exclusion
# for Flatten/Smooth, and determinism.
add_executable(splat_modifier_gate tests/splat_modifier_gate.cpp)
target_include_directories(splat_modifier_gate PRIVATE src)

# Splat covariance gate: Sigma = R*diag(scale^2)*R^T from quat+scale reconstructs
# via the symmetric eigen solve; combineSplats conserves the weighted centroid /
# color, uses the parallel-axis theorem and saturates opacity; deterministic.
add_executable(splat_covariance_gate tests/splat_covariance_gate.cpp)
target_include_directories(splat_covariance_gate PRIVATE src)

# Splat spray gate: the shared Qt-free generator (src/spray.hpp) keeps its anti-blob
# bounds when reused for splat emission, encodes the radius 1:1 in world units, is
# deterministic, and the emitted seeds land in the store with the expected count.
add_executable(splat_spray_gate tests/splat_spray_gate.cpp src/splat_volume.cpp src/sdf.cpp src/sdf_volume.cpp)
target_include_directories(splat_spray_gate PRIVATE src)

# Splat projection gate: CPU reference of the shader's finite-difference EWA
# projection (center + 3 axes -> 2D covariance -> eigen -> quad extents + tile AABB).
add_executable(splat_project_gate tests/splat_project_gate.cpp)
target_include_directories(splat_project_gate PRIVATE src)

# Splat frame gate: the Qt-free helpers for the splat "cola" (add-mass) brush —
# splatLocalFrame (centroid + mean-plane normal + std devs, fallback for
# degenerate clouds, deterministic) and SplatVolume::gatherInRadius.
add_executable(splat_frame_gate tests/splat_frame_gate.cpp src/splat_volume.cpp)
target_include_directories(splat_frame_gate PRIVATE src)

# SplatGlue gate: the Qt-free core of the deferred SplatGlue commit — the shared
# projection round-trip (projectToMask(maskPointOnPlane(pixel)) == pixel),
# rejection sampling that only yields points with edt <= 0, determinism, and the
# Shepard sheet (prior with no contacts, constant reproduction with contacts).
add_executable(splat_glue_gate tests/splat_glue_gate.cpp)
target_include_directories(splat_glue_gate PRIVATE src)

# Trackball gate: the Qt-free constant trackball radius (src/projection.hpp,
# trackballRadiusWorld) — reference anchor at camDist=3, zoom-invariant angular
# size (no scene input by construction), the 0.8*camera-to-pivot safety clamp
# and the degenerate-distance floor; header-only, no Qt/Vulkan.
add_executable(trackball_gate tests/trackball_gate.cpp)
target_include_directories(trackball_gate PRIVATE src)

# Splat seed gate: the advancing emission seed threaded through the Qt-free
# rejection sampler (splatglue::sampleRegion) — same seed -> identical set,
# different seed -> different set (repeated passes reshuffle and fill in).
add_executable(splat_seed_gate tests/splat_seed_gate.cpp)
target_include_directories(splat_seed_gate PRIVATE src)

# Splat coverage gate: the new sizing model (Preenchimento/Fluxo/Densidade)
# rasterised — high params -> near-solid coverage, low params -> sparse.
add_executable(splat_cover_gate tests/splat_cover_gate.cpp)
target_include_directories(splat_cover_gate PRIVATE src)

# Tool-intent gate: the Qt-free intent layer + executor helpers behind it
# (src/tool_intent.hpp, splatcfg depth/visual/footprint helpers) — Depth is
# Size-independent and proportional, legacy thickness migration is lossless,
# the visual factor mirrors the shader band, and footprint compensation
# (disk erosion + thin-shrink, medial-band sampling) is deterministic.
add_executable(tool_intent_gate tests/tool_intent_gate.cpp)
target_include_directories(tool_intent_gate PRIVATE src)

# Brush executor gate: the Qt-free execution core (src/brush_executor.hpp) —
# total Depth budget invariant, hardness-normalized visual radius, dab frame
# orthonormality + elongation policy, Density count + cap compensation,
# dab-derived spacing, EDT tangents, thin fit and glue sink fractions.
add_executable(brush_executor_gate tests/brush_executor_gate.cpp)
target_include_directories(brush_executor_gate PRIVATE src)

# Splat normal gate: the Qt-free normal helpers for splat forward shading — the
# free-spray hemisphere normal (unit, deterministic, in the view hemisphere), the
# cola sheet-gradient normal, the combineSplats merged normal, quatFromZTo
# (rotates +Z onto the surface normal), the tangent basis and the per-dab relief
# dome (centre = N, rim tilts along (t,b), unit).
add_executable(splat_normal_gate tests/splat_normal_gate.cpp)
target_include_directories(splat_normal_gate PRIVATE src)

# Splat SDF-oracle gate: the Qt-free oracle (src/splat_oracle.hpp). A point on a
# sphere surface -> true + radial normal; a far point -> false (fallback kept);
# AO ~ 1 on an open flat surface; AO < 1 in a concave corner; an INTERIOR point
# of a box -> nearest-face normal (cube regression); deterministic.
add_executable(splat_sdf_oracle_gate tests/splat_sdf_oracle_gate.cpp src/sdf.cpp src/sdf_volume.cpp)
target_include_directories(splat_sdf_oracle_gate PRIVATE src)
target_link_libraries(splat_sdf_oracle_gate PRIVATE Threads::Threads)

# Splat layers gate: the Qt-free composite-mirror model (src/splat_layers) — a
# single default layer reproduces the raw volume exactly; emissions append to the
# composite tail; the active layer is forced last; hiding a layer re-bases the
# others; dirty cells map to the active segment only; erase compaction rebuilds
# the composite; the global cap is summed across layers; determinism.
add_executable(splat_layers_gate tests/splat_layers_gate.cpp src/splat_layers.cpp
    src/splat_volume.cpp src/sdf.cpp src/sdf_volume.cpp)
target_include_directories(splat_layers_gate PRIVATE src)
target_link_libraries(splat_layers_gate PRIVATE Threads::Threads)

# Project gate: the Qt-free `.yousplash` codec (src/project_io) - round-trip of
# layers/splats/oracle with deterministic bytes, transactional CRC/length/
# version validation, and the raw restore APIs; no Qt/Vulkan.
add_executable(project_gate tests/project_gate.cpp src/project_io.cpp src/splat_layers.cpp
    src/splat_volume.cpp src/sdf.cpp src/sdf_volume.cpp)
target_include_directories(project_gate PRIVATE src)
target_link_libraries(project_gate PRIVATE Threads::Threads)

# PLY export gate: the Qt-free 3DGS PLY codec (src/ply_export) - visible-only
# collection in list order (active hidden/active-visible does not leak),
# opacity-culled splats dropped, exact header, per-field round-trip (pos,
# f_dc, logit opacity, log scale, wxyz rot, normalized normal) decoded by
# property name, degenerate quat/scale/normal edges, empty set, determinism.
add_executable(ply_export_gate tests/ply_export_gate.cpp src/ply_export.cpp src/splat_layers.cpp
    src/splat_volume.cpp src/sdf.cpp src/sdf_volume.cpp)
target_include_directories(ply_export_gate PRIVATE src)
target_link_libraries(ply_export_gate PRIVATE Threads::Threads)
