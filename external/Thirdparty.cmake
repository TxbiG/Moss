# ============================================================================
# Moss third-party dependency configuration
#
# This file discovers bundled dependencies and exposes them as CMake targets.
# It must be included from src/Moss.cmake AFTER MOSS_EXTERNAL_DIR is set.
# Call moss_configure_thirdparty(Moss) AFTER add_library(Moss ...).
#
# IMPORTANT:
#   - Do not change MOSS_ROOT here. MOSS_ROOT is the Moss source directory.
#   - MOSS_EXTERNAL_DIR is the separate external/ directory.
#   - Header-only dependencies are registered as interface targets.
#   - Compiled dependencies are only built when their feature option is ON.
# ============================================================================

include_guard(GLOBAL)

if(NOT DEFINED REPO_ROOT OR REPO_ROOT STREQUAL "")
    get_filename_component(REPO_ROOT "${CMAKE_CURRENT_LIST_DIR}" ABSOLUTE)
endif()

if(NOT DEFINED MOSS_EXTERNAL_DIR OR MOSS_EXTERNAL_DIR STREQUAL "")
    set(MOSS_EXTERNAL_DIR "${REPO_ROOT}/external" CACHE PATH "Moss external dependencies")
endif()

if(NOT IS_DIRECTORY "${MOSS_EXTERNAL_DIR}")
    message(FATAL_ERROR "Moss external directory does not exist: ${MOSS_EXTERNAL_DIR}")
endif()

# ---------------------------------------------------------------------------
# Feature options
# ---------------------------------------------------------------------------

if(NOT DEFINED MOSS_USE_OPENXR)
    option(MOSS_USE_OPENXR "Enable OpenXR support" ON)
endif()

option(MOSS_USE_OPENSSL "Enable the OpenSSL TLS backend" OFF)

if(USE_VULKAN)
    set(_MOSS_DEFAULT_VMA ON)
else()
    set(_MOSS_DEFAULT_VMA OFF)
endif()
option(MOSS_USE_VMA "Build Vulkan Memory Allocator support" ${_MOSS_DEFAULT_VMA})

if(USE_DIRECTX12)
    set(_MOSS_DEFAULT_D3D12MA ON)
else()
    set(_MOSS_DEFAULT_D3D12MA OFF)
endif()
option(MOSS_USE_D3D12MA "Build D3D12 Memory Allocator support" ${_MOSS_DEFAULT_D3D12MA})

if(MOSS_USE_OPENGL OR USE_OPENGLES)
    set(_MOSS_DEFAULT_GLAD ON)
else()
    set(_MOSS_DEFAULT_GLAD OFF)
endif()
option(MOSS_USE_GLAD "Expose the bundled GLAD headers" ${_MOSS_DEFAULT_GLAD})

option(MOSS_USE_FASTNOISELITE "Enable FastNoiseLite headers" OFF)
option(MOSS_USE_CGLTF "Build the cgltf implementation" OFF)
option(MOSS_USE_RAPIDOBJ "Enable rapidobj headers" OFF)
option(MOSS_USE_STB_IMAGE "Build the stb_image implementation" OFF)
option(MOSS_USE_STB_TRUETYPE "Build the stb_truetype implementation" OFF)
option(MOSS_USE_MESHOPTIMIZER "Build meshoptimizer" OFF)
option(MOSS_USE_PCG_C "Build the PCG C implementation" OFF)
if(MOSS_USE_PCG_C AND NOT CMAKE_C_COMPILER_LOADED)
    # Languages must be enabled at directory scope, not from a helper function.
    enable_language(C)
endif()
option(MOSS_USE_SMOLV "Build smol-v" OFF)
option(MOSS_USE_FSR1 "Expose the FSR 1 headers" OFF)

# FSR2's bundled CMake project requires its FidelityFX shader compiler. That
# executable is not present in the supplied Moss archive, so FSR2 is not
# buildable from this checkout yet. Keep its headers registered for later use.
option(MOSS_USE_FSR2 "Enable the bundled FSR2 backend (requires missing shader compiler)" OFF)

# ---------------------------------------------------------------------------
# Small helper for declaring include-only dependencies as proper CMake targets
# ---------------------------------------------------------------------------

function(_moss_register_header_dependency name include_dir)
    set(_target "MossExternal_${name}")
    set(_alias "Moss::${name}")

    set(_all_found TRUE)
    foreach(_req_file IN LISTS ARGN)
        if(NOT EXISTS "${_req_file}")
            set(_all_found FALSE)
            break()
        endif()
    endforeach()

    if(_all_found)
        if(NOT TARGET "${_target}")
            add_library("${_target}" INTERFACE)
            add_library("${_alias}" ALIAS "${_target}")
            target_include_directories("${_target}" INTERFACE
                "$<BUILD_INTERFACE:${include_dir}>"
            )
        endif()
        set("MOSS_THIRDPARTY_${name}_AVAILABLE" ON PARENT_SCOPE)
    else()
        set("MOSS_THIRDPARTY_${name}_AVAILABLE" OFF PARENT_SCOPE)
        message(STATUS "Moss third-party: ${name} headers not found; ${_alias} will not be available.")
    endif()
endfunction()
# ---------------------------------------------------------------------------
# Register all dependencies that exist in the bundled external/ directory.
# These declarations do not compile or link anything by themselves.
# ---------------------------------------------------------------------------

# Graphics / GPU memory
_moss_register_header_dependency(
    OpenXRHeaders
    "${MOSS_EXTERNAL_DIR}/OpenXR-SDK/include"
    "${MOSS_EXTERNAL_DIR}/OpenXR-SDK/include/openxr/openxr.h"
)
_moss_register_header_dependency(
    VulkanMemoryAllocator
    "${MOSS_EXTERNAL_DIR}/VulkanMemoryAllocator/include"
    "${MOSS_EXTERNAL_DIR}/VulkanMemoryAllocator/include/vk_mem_alloc.h"
)
_moss_register_header_dependency(
    D3D12MemoryAllocator
    "${MOSS_EXTERNAL_DIR}/D3D12MemoryAllocator/include"
    "${MOSS_EXTERNAL_DIR}/D3D12MemoryAllocator/include/D3D12MemAlloc.h"
)
_moss_register_header_dependency(
    GLAD
    "${MOSS_EXTERNAL_DIR}"
    "${MOSS_EXTERNAL_DIR}/glad/gl/glad.h"
    "${MOSS_EXTERNAL_DIR}/glad/gles/glad.h"
)

# FidelityFX
_moss_register_header_dependency(
    FSR1
    "${MOSS_EXTERNAL_DIR}/ffx-fsr"
    "${MOSS_EXTERNAL_DIR}/ffx-fsr/ffx_fsr1.h"
)
_moss_register_header_dependency(
    FSR2Headers
    "${MOSS_EXTERNAL_DIR}/ffx-fsr2"
    "${MOSS_EXTERNAL_DIR}/ffx-fsr2/ffx_fsr2.h"
)

# Header-only utilities and asset loaders stored directly in external/
_moss_register_header_dependency(
    FastNoiseLite
    "${MOSS_EXTERNAL_DIR}"
    "${MOSS_EXTERNAL_DIR}/FastNoiseLite.h"
)
_moss_register_header_dependency(
    Cgltf
    "${MOSS_EXTERNAL_DIR}"
    "${MOSS_EXTERNAL_DIR}/cgltf.h"
)
_moss_register_header_dependency(
    RapidObj
    "${MOSS_EXTERNAL_DIR}"
    "${MOSS_EXTERNAL_DIR}/rapidobj.hpp"
)
_moss_register_header_dependency(
    STBImage
    "${MOSS_EXTERNAL_DIR}"
    "${MOSS_EXTERNAL_DIR}/stb_image.h"
)
_moss_register_header_dependency(
    STBTrueType
    "${MOSS_EXTERNAL_DIR}"
    "${MOSS_EXTERNAL_DIR}/stb_truetype.h"
)

# Compiled utility libraries
_moss_register_header_dependency(
    MeshoptimizerHeaders
    "${MOSS_EXTERNAL_DIR}/meshoptomizer"
    "${MOSS_EXTERNAL_DIR}/meshoptomizer/meshoptimizer.h"
)
_moss_register_header_dependency(
    PCGHeaders
    "${MOSS_EXTERNAL_DIR}/pcg-c/include"
    "${MOSS_EXTERNAL_DIR}/pcg-c/include/pcg_variants.h"
)
_moss_register_header_dependency(
    SmolVHeaders
    "${MOSS_EXTERNAL_DIR}/smol-v"
    "${MOSS_EXTERNAL_DIR}/smol-v/smolv.h"
)

# ---------------------------------------------------------------------------
# OpenXR discovery happens before Moss source collection. Moss.cmake uses
# MOSS_OPENXR_AVAILABLE to decide whether src/XR/*.cpp should be compiled.
# The actual loader target is added later, after the Moss target exists.
# ---------------------------------------------------------------------------

set(MOSS_OPENXR_AVAILABLE OFF)
set(MOSS_OPENXR_DIR "${MOSS_EXTERNAL_DIR}/OpenXR-SDK")
set(MOSS_OPENXR_INCLUDE_DIR "")

if(MOSS_USE_OPENXR AND NOT EMSCRIPTEN AND NOT APPLE)
    set(_MOSS_OPENXR_INCLUDE_DIR "${MOSS_OPENXR_DIR}/include")

    if(EXISTS "${_MOSS_OPENXR_INCLUDE_DIR}/openxr/openxr.h" AND
       EXISTS "${_MOSS_OPENXR_INCLUDE_DIR}/openxr/openxr_platform.h")
        set(MOSS_OPENXR_INCLUDE_DIR "${_MOSS_OPENXR_INCLUDE_DIR}")
        set(MOSS_OPENXR_AVAILABLE ON)
        message(STATUS "Moss: OpenXR headers found: ${MOSS_OPENXR_INCLUDE_DIR}")
    else()
        message(WARNING
            "Moss: OpenXR was requested, but the bundled headers were not found under "
            "${MOSS_OPENXR_DIR}. XR support will be disabled."
        )
    endif()
endif()

# ---------------------------------------------------------------------------
# Configure dependencies on the Moss target.
# This function must be called after add_library(Moss ...).
# ---------------------------------------------------------------------------

function(moss_configure_thirdparty target)
    if(NOT TARGET "${target}")
        message(FATAL_ERROR "moss_configure_thirdparty: target '${target}' does not exist.")
    endif()

    # OpenXR SDK loader. Do not just add the headers: the XR code also calls
    # loader functions, so the loader library must be linked.
    if(MOSS_USE_OPENXR AND MOSS_OPENXR_AVAILABLE AND NOT EMSCRIPTEN AND NOT APPLE)
        set(BUILD_LOADER ON CACHE BOOL "Build the OpenXR loader" FORCE)
        set(BUILD_ALL_EXTENSIONS OFF CACHE BOOL "Build all OpenXR extensions" FORCE)
        set(BUILD_LOADER_WITH_EXCEPTION_HANDLING ON CACHE BOOL "OpenXR loader exception handling" FORCE)
        set(BUILD_API_LAYERS OFF CACHE BOOL "Build OpenXR API layers" FORCE)
        set(BUILD_TESTS OFF CACHE BOOL "Build OpenXR tests" FORCE)
        set(BUILD_CONFORMANCE_TESTS OFF CACHE BOOL "Build OpenXR conformance tests" FORCE)
        set(BUILD_SDK_TESTS OFF CACHE BOOL "Build OpenXR SDK samples" FORCE)

        if(NOT TARGET OpenXR::openxr_loader)
            add_subdirectory(
                "${MOSS_OPENXR_DIR}"
                "${CMAKE_BINARY_DIR}/_deps/openxr-sdk"
                EXCLUDE_FROM_ALL
            )
        endif()

        if(NOT TARGET OpenXR::openxr_loader)
            message(FATAL_ERROR "Moss: OpenXR SDK did not create OpenXR::openxr_loader.")
        endif()

        target_include_directories("${target}" PRIVATE "${MOSS_OPENXR_INCLUDE_DIR}")
        target_link_libraries("${target}" PRIVATE OpenXR::openxr_loader)
        target_compile_definitions("${target}" PUBLIC MOSS_USE_OPENXR)
        message(STATUS "Moss: OpenXR loader linked.")
    endif()

    # Vulkan and VMA. Moss.cmake keeps the renderer's normal Vulkan setup;
    # this block finds Vulkan here as well only when the VMA implementation is
    # being compiled before the renderer's later setup block. VmaUsage.cpp in
    # the supplied archive is VMA's one implementation translation unit.
    if(MOSS_USE_VMA)
        if(NOT USE_VULKAN OR EMSCRIPTEN)
            message(FATAL_ERROR "MOSS_USE_VMA requires the native Vulkan backend (USE_VULKAN=ON).")
        endif()
        find_package(Vulkan REQUIRED)
        if(NOT MOSS_THIRDPARTY_VulkanMemoryAllocator_AVAILABLE)
            message(FATAL_ERROR "Moss: VulkanMemoryAllocator/include/vk_mem_alloc.h is missing.")
        endif()

        target_sources("${target}" PRIVATE
            "${MOSS_EXTERNAL_DIR}/VulkanMemoryAllocator/src/VmaUsage.cpp"
        )
        target_include_directories("${target}" PRIVATE
            "${MOSS_EXTERNAL_DIR}/VulkanMemoryAllocator/include"
            "${MOSS_EXTERNAL_DIR}/VulkanMemoryAllocator/src"
        )
        target_link_libraries("${target}" PRIVATE Vulkan::Vulkan)
        target_compile_definitions("${target}" PRIVATE MOSS_USE_VMA)
        message(STATUS "Moss: Vulkan Memory Allocator enabled.")
    endif()

    # D3D12MA. Its bundled src/CMakeLists.txt is a standalone sample project,
    # so build the allocator library directly rather than add_subdirectory().
    if(MOSS_USE_D3D12MA)
        if(NOT WIN32 OR NOT USE_DIRECTX12)
            message(FATAL_ERROR "MOSS_USE_D3D12MA requires Windows and USE_DIRECTX12=ON.")
        endif()
        if(NOT MOSS_THIRDPARTY_D3D12MemoryAllocator_AVAILABLE)
            message(FATAL_ERROR "Moss: D3D12MemoryAllocator/include/D3D12MemAlloc.h is missing.")
        endif()

        if(NOT TARGET MossThirdParty_D3D12MA)
            add_library(MossThirdParty_D3D12MA STATIC
                "${MOSS_EXTERNAL_DIR}/D3D12MemoryAllocator/src/D3D12MemAlloc.cpp"
            )
            target_include_directories(MossThirdParty_D3D12MA
                PUBLIC "${MOSS_EXTERNAL_DIR}/D3D12MemoryAllocator/include"
                PRIVATE "${MOSS_EXTERNAL_DIR}/D3D12MemoryAllocator/src"
            )
            target_compile_features(MossThirdParty_D3D12MA PUBLIC cxx_std_14)
            target_link_libraries(MossThirdParty_D3D12MA PUBLIC d3d12 dxgi dxguid)
            set_target_properties(MossThirdParty_D3D12MA PROPERTIES
                CXX_EXTENSIONS OFF
                CXX_STANDARD 14
                CXX_STANDARD_REQUIRED ON
            )
            add_library(Moss::D3D12MA ALIAS MossThirdParty_D3D12MA)
        endif()

        target_link_libraries("${target}" PRIVATE Moss::D3D12MA)
        target_compile_definitions("${target}" PRIVATE MOSS_USE_D3D12MA)
        message(STATUS "Moss: D3D12 Memory Allocator enabled.")
    endif()

    # OpenSSL is deliberately optional. It is not bundled in external/.
    # Ensure tls_openssl.cpp is compiled only when this option is enabled.
    get_target_property(_MOSS_TARGET_SOURCES "${target}" SOURCES)
    set(_MOSS_TLS_SOURCE "${REPO_ROOT}/src/Network/tls_openssl.cpp")
    set(_MOSS_TLS_SOURCE_PRESENT OFF)
    foreach(_MOSS_SOURCE IN LISTS _MOSS_TARGET_SOURCES)
        get_filename_component(_MOSS_SOURCE_NAME "${_MOSS_SOURCE}" NAME)
        if(_MOSS_SOURCE_NAME STREQUAL "tls_openssl.cpp")
            set(_MOSS_TLS_SOURCE_PRESENT ON)
        endif()
    endforeach()

    if(MOSS_USE_OPENSSL)
        find_package(OpenSSL REQUIRED COMPONENTS SSL Crypto)
        if(NOT _MOSS_TLS_SOURCE_PRESENT AND EXISTS "${_MOSS_TLS_SOURCE}")
            target_sources("${target}" PRIVATE "${_MOSS_TLS_SOURCE}")
        endif()
        target_link_libraries("${target}" PRIVATE OpenSSL::SSL OpenSSL::Crypto)
        target_compile_definitions("${target}" PRIVATE MOSS_USE_OPENSSL)
        message(STATUS "Moss: OpenSSL TLS backend enabled.")
    else()
        if(_MOSS_TLS_SOURCE_PRESENT)
            set(_MOSS_FILTERED_SOURCES)
            foreach(_MOSS_SOURCE IN LISTS _MOSS_TARGET_SOURCES)
                get_filename_component(_MOSS_SOURCE_NAME "${_MOSS_SOURCE}" NAME)
                if(NOT _MOSS_SOURCE_NAME STREQUAL "tls_openssl.cpp")
                    list(APPEND _MOSS_FILTERED_SOURCES "${_MOSS_SOURCE}")
                endif()
            endforeach()
            set_property(TARGET "${target}" PROPERTY SOURCES "${_MOSS_FILTERED_SOURCES}")
        endif()
        message(STATUS "Moss: OpenSSL TLS backend disabled.")
    endif()

    # GLAD is header-only in this archive: the generated loader .c/.cpp file is
    # not present, so this registers headers only and does not create a loader.
    if(MOSS_USE_GLAD)
        if(NOT MOSS_THIRDPARTY_GLAD_AVAILABLE)
            message(FATAL_ERROR "Moss: external/glad/gl/glad.h is missing.")
        endif()
        target_include_directories("${target}" PRIVATE
            "$<BUILD_INTERFACE:$<TARGET_PROPERTY:Moss::GLAD,INTERFACE_INCLUDE_DIRECTORIES>>"
        )
    endif()

    # Header-only dependencies. cgltf and stb need one implementation TU;
    # generate those TUs only when the corresponding options are enabled.
    if(MOSS_USE_FASTNOISELITE)
        if(NOT MOSS_THIRDPARTY_FastNoiseLite_AVAILABLE)
            message(FATAL_ERROR "Moss: FastNoiseLite.h is missing.")
        endif()
        target_link_libraries("${target}" PRIVATE Moss::FastNoiseLite)
    endif()

    if(MOSS_USE_RAPIDOBJ)
        if(NOT MOSS_THIRDPARTY_RapidObj_AVAILABLE)
            message(FATAL_ERROR "Moss: rapidobj.hpp is missing.")
        endif()
        target_link_libraries("${target}" PRIVATE Moss::RapidObj)
    endif()

    set(_MOSS_GENERATED_THIRDPARTY_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated/moss-thirdparty")
    file(MAKE_DIRECTORY "${_MOSS_GENERATED_THIRDPARTY_DIR}")

    if(MOSS_USE_CGLTF)
        if(NOT MOSS_THIRDPARTY_Cgltf_AVAILABLE)
            message(FATAL_ERROR "Moss: cgltf.h is missing.")
        endif()
        file(WRITE "${_MOSS_GENERATED_THIRDPARTY_DIR}/cgltf_implementation.cpp"
            "#define CGLTF_IMPLEMENTATION\n#include <cgltf.h>\n"
        )
        target_sources("${target}" PRIVATE
            "${_MOSS_GENERATED_THIRDPARTY_DIR}/cgltf_implementation.cpp"
        )
        target_link_libraries("${target}" PRIVATE Moss::Cgltf)
    endif()

    if(MOSS_USE_STB_IMAGE)
        if(NOT MOSS_THIRDPARTY_STBImage_AVAILABLE)
            message(FATAL_ERROR "Moss: stb_image.h is missing.")
        endif()
        file(WRITE "${_MOSS_GENERATED_THIRDPARTY_DIR}/stb_image_implementation.cpp"
            "#define STB_IMAGE_IMPLEMENTATION\n#include <stb_image.h>\n"
        )
        target_sources("${target}" PRIVATE
            "${_MOSS_GENERATED_THIRDPARTY_DIR}/stb_image_implementation.cpp"
        )
        target_link_libraries("${target}" PRIVATE Moss::STBImage)
    endif()

    if(MOSS_USE_STB_TRUETYPE)
        if(NOT MOSS_THIRDPARTY_STBTrueType_AVAILABLE)
            message(FATAL_ERROR "Moss: stb_truetype.h is missing.")
        endif()
        file(WRITE "${_MOSS_GENERATED_THIRDPARTY_DIR}/stb_truetype_implementation.cpp"
            "#define STB_TRUETYPE_IMPLEMENTATION\n#include <stb_truetype.h>\n"
        )
        target_sources("${target}" PRIVATE
            "${_MOSS_GENERATED_THIRDPARTY_DIR}/stb_truetype_implementation.cpp"
        )
        target_link_libraries("${target}" PRIVATE Moss::STBTrueType)
    endif()

    # Meshoptimizer headers are registered above, but the bundled implementation
    # sources are not build-ready in this ZIP: indexgenerator.cpp contains a
    # malformed ##include, and the source/header set is inconsistent. Do not
    # compile that vendor snapshot until it has been replaced or repaired.
    if(MOSS_USE_MESHOPTIMIZER)
        message(FATAL_ERROR
            "Moss: MOSS_USE_MESHOPTIMIZER was requested, but the bundled "
            "external/meshoptomizer source snapshot is currently inconsistent. "
            "In particular, indexgenerator.cpp line 2 contains '##include', "
            "and the other sources do not match the supplied meshoptimizer.h. "
            "Repair or replace this dependency before enabling it."
        )
    endif()

    # PCG-C has C implementation files, so enable C only if the option is used.
    if(MOSS_USE_PCG_C)
        if(NOT MOSS_THIRDPARTY_PCGHeaders_AVAILABLE)
            message(FATAL_ERROR "Moss: pcg-c/include/pcg_variants.h is missing.")
        endif()
        file(GLOB _MOSS_PCG_SOURCES CONFIGURE_DEPENDS
            "${MOSS_EXTERNAL_DIR}/pcg-c/src/*.c"
        )
        if(NOT _MOSS_PCG_SOURCES)
            message(FATAL_ERROR "Moss: no PCG-C source files found.")
        endif()
        if(NOT TARGET MossThirdParty_PCG)
            add_library(MossThirdParty_PCG STATIC ${_MOSS_PCG_SOURCES})
            target_include_directories(MossThirdParty_PCG PUBLIC
                "${MOSS_EXTERNAL_DIR}/pcg-c/include"
            )
            set_target_properties(MossThirdParty_PCG PROPERTIES
                C_STANDARD 99
                C_STANDARD_REQUIRED ON
            )
            add_library(Moss::PCG ALIAS MossThirdParty_PCG)
        endif()
        target_link_libraries("${target}" PRIVATE Moss::PCG)
    endif()

    # smol-v is a compiled C++ source file.
    if(MOSS_USE_SMOLV)
        if(NOT MOSS_THIRDPARTY_SmolVHeaders_AVAILABLE)
            message(FATAL_ERROR "Moss: smol-v/smolv.h is missing.")
        endif()
        if(NOT TARGET MossThirdParty_SmolV)
            add_library(MossThirdParty_SmolV STATIC
                "${MOSS_EXTERNAL_DIR}/smol-v/smolv.cpp"
            )
            target_include_directories(MossThirdParty_SmolV PUBLIC
                "${MOSS_EXTERNAL_DIR}/smol-v"
            )
            target_compile_features(MossThirdParty_SmolV PUBLIC cxx_std_11)
            add_library(Moss::SmolV ALIAS MossThirdParty_SmolV)
        endif()
        target_link_libraries("${target}" PRIVATE Moss::SmolV)
    endif()

    if(MOSS_USE_FSR1)
        if(NOT MOSS_THIRDPARTY_FSR1_AVAILABLE)
            message(FATAL_ERROR "Moss: ffx-fsr/ffx_fsr1.h is missing.")
        endif()
        target_link_libraries("${target}" PRIVATE Moss::FSR1)
    endif()

    if(MOSS_USE_FSR2)
        message(FATAL_ERROR
            "Moss: FSR2 cannot be built from the supplied archive yet. "
            "external/ffx-fsr2/CMakeLists.txt requires tools/sc/FidelityFX_SC.exe, "
            "but that shader compiler is not present in the ZIP. Keep MOSS_USE_FSR2=OFF "
            "until the compiler/toolchain is supplied and the DX12/Vulkan backend is configured."
        )
    endif()

endfunction()
