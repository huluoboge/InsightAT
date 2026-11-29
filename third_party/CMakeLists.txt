#---------------------
#Third party libraries
#---------------------

if (MSVC)
  # Disable warning about size_t conversions for all third_party libraries.
  add_compile_options(
    "$<$<COMPILE_LANGUAGE:C>:/wd4267>"
    "$<$<COMPILE_LANGUAGE:CXX>:/wd4267>"
  )
endif()


# Basic filesystem utils
set(STLPLUS_INCLUDE_INSTALL_DIR ${CMAKE_INSTALL_PREFIX}/include/InsightAT/third_party/stlplus3)
add_subdirectory(stlplus3)
set(STLPLUS_LIBRARY stlplus3 PARENT_SCOPE)

add_subdirectory(ImageIO)

# SiftGPU for optional backend.
if(INSIGHTAT_BUILD_GUI_ONLY)
  message(STATUS "Third-party: GUI-only mode, skipping SiftGPU")
elseif(INSIGHTAT_ENABLE_SIFTGPU)
  message(STATUS "Third-party: enabling optional SiftGPU build")
  add_subdirectory(SiftGPU)
else()
  message(STATUS "Third-party: SiftGPU disabled")
endif()

# PopSift for default SIFT extraction/matching backend.
# Only build PopSift when CUDA is available (CPU version not supported).
if(INSIGHTAT_BUILD_GUI_ONLY)
  message(STATUS "Third-party: GUI-only mode, skipping PopSift")
elseif(CUDAToolkit_FOUND AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/popsift/CMakeLists.txt")
  message(STATUS "Third-party: enabling PopSift build (CUDA backend available)")
  add_subdirectory(popsift)
  # Ensure a stable namespaced target for downstream links even when PopSift
  # examples are disabled.
  if(TARGET popsift AND NOT TARGET PopSift::popsift)
    add_library(PopSift::popsift ALIAS popsift)
  endif()
else()
  message(STATUS "Third-party: PopSift skipped (CUDA not available or popsift directory not found)")
endif()

# cuda-ba's graph-controlled FP32 solver needs CUDA Toolkit 12.4+ and CMake
# 3.24+. Keep Ceres available for fallback and for other Ceres-based algorithms.
if(NOT INSIGHTAT_BUILD_GUI_ONLY AND INSIGHTAT_ENABLE_CUDA_BA)
  if(NOT CUDAToolkit_FOUND)
    message(STATUS "Third-party: cuda-ba disabled (CUDA Toolkit not found); BA will use Ceres")
  elseif(CUDAToolkit_VERSION VERSION_LESS 12.4)
    message(STATUS "Third-party: cuda-ba disabled (CUDA Graph backend requires CUDA 12.4+); BA will use Ceres")
  elseif(CMAKE_VERSION VERSION_LESS 3.24)
    message(STATUS "Third-party: cuda-ba disabled (requires CMake 3.24+); BA will use Ceres")
  elseif(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cuda-ba/CMakeLists.txt")
    message(WARNING "Third-party: cuda-ba submodule is not initialized; BA will use Ceres")
  else()
    set(CBA_BUILD_BENCHMARK OFF CACHE BOOL "Build cuda-ba benchmarks" FORCE)
    set(CBA_ENABLE_CLASSIC_PBA OFF CACHE BOOL "Build the GPLv3 Classic PBA library" FORCE)
    set(CBA_ENABLE_CERES OFF CACHE BOOL "Build the optional Ceres comparison" FORCE)
    if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES OR CMAKE_CUDA_ARCHITECTURES STREQUAL "")
      if(CUDAToolkit_VERSION VERSION_GREATER_EQUAL 11.8)
        set(CMAKE_CUDA_ARCHITECTURES "60;70;75;80;86;89;90" CACHE STRING
            "CUDA architectures (semicolon-separated)")
      elseif(CUDAToolkit_VERSION VERSION_GREATER_EQUAL 11.1)
        set(CMAKE_CUDA_ARCHITECTURES "60;70;75;80;86" CACHE STRING
            "CUDA architectures (semicolon-separated)")
      else()
        set(CMAKE_CUDA_ARCHITECTURES "60;70;75;80" CACHE STRING
            "CUDA architectures (semicolon-separated)")
      endif()
    endif()
    add_subdirectory(cuda-ba)
    set(INSIGHTAT_HAS_CUDA_BA TRUE PARENT_SCOPE)
    message(STATUS "Third-party: cuda-ba enabled (FP32 + CUDA Graph; Ceres remains fallback)")
  endif()
endif()

# PoseLib for alternate resection / absolute-pose backend
set(_INSIGHTAT_BUILD_SHARED_LIBS ${BUILD_SHARED_LIBS})
set(BUILD_SHARED_LIBS OFF CACHE BOOL "Build shared libraries" FORCE)
add_subdirectory(PoseLib)
set(BUILD_SHARED_LIBS ${_INSIGHTAT_BUILD_SHARED_LIBS} CACHE BOOL "Build shared libraries" FORCE)
unset(_INSIGHTAT_BUILD_SHARED_LIBS)

list(APPEND directories cereal cmdLine progress stlplus3) 
foreach(inDirectory ${directories})
install(
  DIRECTORY ./${inDirectory}
  DESTINATION include/InsightAT/third_party/
  COMPONENT headers
  FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h"
)
endforeach(inDirectory)

