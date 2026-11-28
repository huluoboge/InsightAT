# ─────────────────────────────────────────────────────────────────────────────
# InsightAT – SfM primitives module
# ─────────────────────────────────────────────────────────────────────────────
#
# Targets:
#   sfm_module   – static library:
#                    • two_view_reconstruction  – focal estimation, E decomposition, DLT (CPU/Eigen)
#                    • gpu_twoview_sfm          – triangulation + BA residuals (GPU/EGL)
#
# Dependencies:
#   Eigen3       – linear algebra (SVD, LM)
#   glog         – logging
#   OpenGL 4.3   – compute shaders
#   GLEW         – GL extension loader
#   EGL          – headless surfaceless context
# ─────────────────────────────────────────────────────────────────────────────

cmake_minimum_required(VERSION 3.16)

# Enable CUDA language only if CUDA is available
find_package(CUDAToolkit QUIET)
if(CUDAToolkit_FOUND)
    enable_language(CUDA)
endif()

find_package(Eigen3 REQUIRED)
# Ceres is required by the top-level project and its imported cuDSS targets
# must remain in the directory where the package was first loaded. Reusing the
# existing target avoids re-running CeresConfig.cmake in this subdirectory.
if(NOT Ceres_FOUND)
    find_package(Ceres QUIET)
endif()
if(CUDAToolkit_FOUND)
    find_package(CUDA QUIET)
endif()
find_package(OpenMP REQUIRED)

if(NOT OPENGL_FOUND)
    find_package(OpenGL REQUIRED)
endif()
if(NOT GLEW_FOUND)
    find_package(Glew REQUIRED)
endif()
find_package(EGL REQUIRED)
if(NOT EGL_FOUND)
    message(FATAL_ERROR "EGL not found. sfm_module requires EGL for GPU triangulation.")
endif()

# Set CUDA architecture (volta, turing, ampere)
if(CUDAToolkit_FOUND AND NOT CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 75 80 86)  # Turing, Ampere, RTX 3000
endif()

add_library(sfm_module STATIC
    two_view_reconstruction.cpp
    two_view_reconstruction.h
    focal_from_view_graph.cpp
    focal_from_view_graph.h
    gpu_twoview_sfm.cpp
    gpu_twoview_sfm.h
    track_store.cpp
    track_store.h
    scene_normalization.cpp
    scene_normalization.h
    view_graph.cpp
    view_graph.h
    bundle_adjustment_analytic.cpp
    bundle_adjustment_analytic.h
    ba_snapshot.cpp
    ba_snapshot.h
    # Incremental SfM helpers excluded (used only by incremental_sfm; files kept)
    # incremental_sfm_helpers.cpp
    # incremental_sfm_helpers.h
)
target_link_libraries(sfm_module PUBLIC insightat_io)

# Add CUDA kernels only if CUDA is available
if(CUDAToolkit_FOUND)
    target_sources(sfm_module PRIVATE gpu_twoview_sfm_cuda.cu)
endif()

# ── Unit test: focal_from_view_graph (GLOMAP-style) ───────────────────────
add_executable(test_focal_from_view_graph test_focal_from_view_graph.cpp)
target_link_libraries(test_focal_from_view_graph
    PRIVATE
        sfm_module
        Eigen3::Eigen
        ceres
        glog::glog
)
set_property(TARGET test_focal_from_view_graph PROPERTY FOLDER InsightAT/Tests)

# ── Unit test: analytic BA ─────────────────────────────────────────────────
add_executable(test_ba_analytic bundle_adjustment_analytic_test.cpp)
target_link_libraries(test_ba_analytic
    PRIVATE
        sfm_module
        algorithm_camera
        Eigen3::Eigen
        ceres
        glog::glog
)
set_property(TARGET test_ba_analytic PROPERTY FOLDER InsightAT/Tests)

# ── Unit test: solver-independent BA snapshot round-trip ────────────────────
add_executable(test_ba_snapshot ba_snapshot_test.cpp)
target_link_libraries(test_ba_snapshot
    PRIVATE
        sfm_module
        insightat_io
        algorithm_camera
        Eigen3::Eigen
        glog::glog
)
set_property(TARGET test_ba_snapshot PROPERTY FOLDER InsightAT/Tests)

# ── Unit test: GLOMAP-style ray + λ per track (Ceres) ─────────────────────
add_executable(test_track_ray_lambda_ceres test_track_ray_lambda_ceres.cpp)
target_link_libraries(test_track_ray_lambda_ceres
    PRIVATE
        sfm_module
        algorithm_camera
        Eigen3::Eigen
        ceres
        glog::glog
)
set_property(TARGET test_track_ray_lambda_ceres PROPERTY FOLDER InsightAT/Tests)

# ── Unit test: TrackStore incremental state helpers ───────────────────────
add_executable(test_track_store_state_cache test_track_store_state_cache.cpp)
target_link_libraries(test_track_store_state_cache
    PRIVATE
        sfm_module
        glog::glog
)
set_property(TARGET test_track_store_state_cache PROPERTY FOLDER InsightAT/Tests)

# ── Unit test: PnP resection ──────────────────────────────────────────────
# add_executable(test_pnp_resection test_pnp_resection.cpp resection.cpp resection.h)
# target_link_libraries(test_pnp_resection
#     PRIVATE
#         sfm_module
#         geo_ransac
#         algorithm_camera
#         Eigen3::Eigen
#         Ceres::ceres
#         glog::glog
# )
# set_property(TARGET test_pnp_resection PROPERTY FOLDER InsightAT/Tests)

target_include_directories(sfm_module
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}       # callers: #include "two_view_reconstruction.h"
                                          #          #include "gpu_twoview_sfm.h"
        ${EIGEN3_INCLUDE_DIR}
    PRIVATE
        ${EGL_INCLUDE_DIR}
)

target_link_libraries(sfm_module
    PUBLIC
        Eigen3::Eigen
        EGL::EGL
        ceres
        algorithm_camera
        ${OPENGL_LIBRARIES}
        ${GLEW_LIBRARIES}
    PRIVATE
        glog::glog
        OpenMP::OpenMP_CXX
)

# Link CUDA libraries only if CUDA is available
if(CUDAToolkit_FOUND AND DEFINED CUDA_LIBRARIES)
    target_link_libraries(sfm_module PUBLIC ${CUDA_LIBRARIES})
endif()

target_compile_features(sfm_module PUBLIC cxx_std_17)
set_property(TARGET sfm_module PROPERTY FOLDER "InsightAT/Modules")

message(STATUS "sfm_module: Eigen3 ${EIGEN3_VERSION_STRING}")
