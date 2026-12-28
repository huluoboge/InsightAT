cmake_minimum_required(VERSION 3.16)

project(InsightATAlgorithm)

# ─────────────────────────────────────────────────────────────
# 设置编译选项
# ─────────────────────────────────────────────────────────────

# ─────────────────────────────────────────────────────────────
# 查找依赖
# ─────────────────────────────────────────────────────────────

find_package(Glog REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)

# Optional CUDA for PCA training (cuBLAS + cuSOLVER)
set(INSIGHTAT_USE_CUDA_PCA FALSE)
set(CUDA_PCA_LIBS "")
find_package(CUDAToolkit QUIET)
if(CUDAToolkit_FOUND)
  enable_language(CUDA)
  # Default: multiple archs so one build runs on Pascal→Ada (60=Pascal, 70=Volta, 75=Turing, 80=Ampere, 86=RTX30, 89=RTX40).
  # Override with -DCMAKE_CUDA_ARCHITECTURES=native to build only for current GPU, or e.g. "86" for RTX 30xx.
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES OR CMAKE_CUDA_ARCHITECTURES STREQUAL "")
    if(CUDAToolkit_VERSION VERSION_GREATER_EQUAL "11.8")
      set(CMAKE_CUDA_ARCHITECTURES "60;70;75;80;86;89;90" CACHE STRING "CUDA architectures (semicolon-separated)")
    elseif(CUDAToolkit_VERSION VERSION_GREATER_EQUAL "11.1")
      set(CMAKE_CUDA_ARCHITECTURES "60;70;75;80;86" CACHE STRING "CUDA architectures (semicolon-separated)")
    else()
      set(CMAKE_CUDA_ARCHITECTURES "60;70;75;80" CACHE STRING "CUDA architectures (semicolon-separated)")
    endif()
  endif()
  find_library(CUDA_PCA_CUBLAS cublas HINTS ${CUDAToolkit_LIBRARY_DIR} ${CUDAToolkit_ROOT})
  find_library(CUDA_PCA_CUSOLVER cusolver HINTS ${CUDAToolkit_LIBRARY_DIR} ${CUDAToolkit_ROOT})
  if(CUDA_PCA_CUBLAS AND CUDA_PCA_CUSOLVER)
    set(INSIGHTAT_USE_CUDA_PCA TRUE)
    set(CUDA_PCA_LIBS ${CUDA_PCA_CUBLAS} ${CUDA_PCA_CUSOLVER})
    message(STATUS "InsightATAlgorithm: CUDA PCA training enabled (cuBLAS + cuSOLVER)")
  else()
    message(STATUS "InsightATAlgorithm: CUDA found but cublas/cusolver not found, PCA on CPU")
  endif()
else()
    message(STATUS "InsightATAlgorithm: CUDA not found, PCA on CPU")
endif()

# ─────────────────────────────────────────────────────────────
# 源文件
# ─────────────────────────────────────────────────────────────

set(ALGORITHM_SOURCES
    # Export
    export/ColmapExporter.h
    export/ColmapExporter.cpp
    export/colmap_camera_model.h
    export/colmap_camera_model.cpp
    export/point_color_utils.h
    export/point_color_utils.cpp
    
    # I/O
    io/geopack_index.h
    io/geopack_index.cpp
    io/track_store_idc.h
    io/track_store_idc.cpp
    io/exif/exif.h
    io/exif/exif.cpp
    io/exif/exif_IO.hpp
    io/exif/exif_IO_EasyExif.hpp
    
    # Modules - Feature Extraction
    modules/extraction/sift_gpu_extractor.h
    modules/extraction/sift_gpu_extractor.cpp
    modules/extraction/sift_input_image.h
    modules/extraction/sift_input_image.cpp
    modules/extraction/feature_distribution.h
    modules/extraction/feature_distribution.cpp
    modules/extraction/key_points_node.h
    modules/extraction/key_points_node.cpp
    modules/extraction/fisheye_feature_mask.h
    modules/extraction/fisheye_feature_mask.cpp
    
    # Modules - Feature Matching
    modules/matching/sift_matcher.h
    modules/matching/sift_matcher.cpp
    modules/cpu_cascade_hash/cpu_cascade_hash.h
    modules/cpu_cascade_hash/cpu_cascade_hash.cpp
    
    # Modules - Image Retrieval
    modules/retrieval/retrieval_types.h
    modules/retrieval/retrieval_types.cpp
    modules/retrieval/spatial_retrieval.h
    modules/retrieval/spatial_retrieval.cpp
    modules/retrieval/vlad_encoding.h
    modules/retrieval/vlad_encoding.cpp
    modules/retrieval/vlad_retrieval.h
    modules/retrieval/vlad_retrieval.cpp
    modules/retrieval/pca_whitening.h
    modules/retrieval/pca_whitening.cpp
    modules/sfm/view_graph_loader.h
    modules/sfm/view_graph_loader.cpp
    modules/sfm/intrinsics_bootstrap.h
    modules/sfm/intrinsics_bootstrap.cpp
    modules/sfm/resection.h
    modules/sfm/resection.cpp
    modules/sfm/incremental_sfm_pipeline.h
    modules/sfm/incremental_sfm_pipeline.cpp
    modules/sfm/resection_batch.h
    modules/sfm/resection_batch.cpp
    modules/sfm/visibility_pyramid.h
    modules/sfm/visibility_pyramid.cpp
    modules/sfm/incremental_triangulation.h
    modules/sfm/incremental_triangulation.cpp
    modules/sfm/calibrated_fisheye_geometry.h
    modules/sfm/calibrated_fisheye_geometry.cpp
    modules/sfm/calibrated_pinhole_geometry.h
    modules/sfm/calibrated_pinhole_geometry.cpp
    modules/sfm/verified_matches.h
    modules/sfm/verified_matches.cpp
    modules/sfm/fisheye_final_refinement.h
    modules/sfm/fisheye_final_refinement_options.h
    modules/sfm/fisheye_final_refinement.cpp
    modules/sfm/direct_match_support.h
    modules/sfm/direct_match_support.cpp
    modules/sfm/track_mode.h
    modules/sfm/track_mode.cpp
    modules/sfm/track_strategy.h
    modules/sfm/prebuilt_track_strategy.h
    modules/sfm/prebuilt_track_strategy.cpp
    modules/sfm/feature_catalog.h
    modules/sfm/feature_catalog.cpp
    modules/sfm/incremental_track_strategy.h
    modules/sfm/incremental_track_strategy.cpp
    # Incremental SfM excluded from build (files kept); to be re-integrated after stepwise implementation
    # modules/sfm/incremental_sfm.h
    # modules/sfm/incremental_sfm.cpp
    # modules/sfm/incremental_sfm_engine.h
    # modules/sfm/incremental_sfm_engine.cpp
)

# ─────────────────────────────────────────────────────────────────────────────
# Camera module (intrinsics + distortion) – shared by sfm_module and InsightATAlgorithm
# ─────────────────────────────────────────────────────────────────────────────
if(NOT TARGET Eigen3::Eigen)
  find_package(Eigen3 REQUIRED)
endif()
add_library(algorithm_camera STATIC
    modules/camera/camera_types.h
    modules/camera/camera_utils.h
    modules/camera/camera_utils.cpp
    modules/camera/pinhole_tiles.h
    modules/camera/pinhole_tiles.cpp
)
target_include_directories(algorithm_camera
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/..
        ${EIGEN3_INCLUDE_DIRS}
        ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(algorithm_camera PUBLIC Eigen3::Eigen)
set_property(TARGET algorithm_camera PROPERTY FOLDER InsightAT/Modules)

# Camera projection contract tests are deliberately independent of the full
# SfM pipeline. They are the first gate for Brown/fisheye model correctness.
find_package(GTest QUIET)
if(GTest_FOUND)
  add_executable(test_camera_utils
      modules/camera/camera_utils_test.cpp
      modules/camera/equirectangular_camera_test.cpp)
  target_link_libraries(test_camera_utils
      PRIVATE
          algorithm_camera
          GTest::gtest_main
          Eigen3::Eigen
          ${OpenCV_LIBS}
  )
  target_include_directories(test_camera_utils
      PRIVATE
          ${CMAKE_CURRENT_SOURCE_DIR}/..
  )
  add_test(NAME CameraProjectionTests COMMAND test_camera_utils)
  set_property(TARGET test_camera_utils PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_pinhole_tiles
      modules/camera/pinhole_tiles_test.cpp)
  target_link_libraries(test_pinhole_tiles
      PRIVATE
          algorithm_camera
          GTest::gtest_main
          Eigen3::Eigen
  )
  target_include_directories(test_pinhole_tiles
      PRIVATE
          ${CMAKE_CURRENT_SOURCE_DIR}/..
  )
  add_test(NAME PinholeTileTests COMMAND test_pinhole_tiles)
  set_property(TARGET test_pinhole_tiles PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_fisheye_feature_mask
      modules/extraction/fisheye_feature_mask_test.cpp
      modules/extraction/fisheye_feature_mask.cpp)
  target_link_libraries(test_fisheye_feature_mask
      PRIVATE
          algorithm_camera
          GTest::gtest_main
          Eigen3::Eigen
  )
  target_include_directories(test_fisheye_feature_mask
      PRIVATE
          ${CMAKE_CURRENT_SOURCE_DIR}/..
          ${CMAKE_SOURCE_DIR}/third_party
  )
  add_test(NAME FisheyeFeatureMaskTests COMMAND test_fisheye_feature_mask)
  set_property(TARGET test_fisheye_feature_mask PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_sift_input_image
      modules/extraction/sift_input_image_test.cpp
      modules/extraction/sift_input_image.cpp)
  target_link_libraries(test_sift_input_image
      PRIVATE
          GTest::gtest_main
          ${OpenCV_LIBS}
  )
  target_include_directories(test_sift_input_image
      PRIVATE
          ${CMAKE_CURRENT_SOURCE_DIR}/..
  )
  add_test(NAME SiftInputImageTests COMMAND test_sift_input_image)
  set_property(TARGET test_sift_input_image PROPERTY FOLDER InsightAT/Tests)
endif()

# Add CUDA PCA source when CUDA toolkit is available
if(INSIGHTAT_USE_CUDA_PCA)
    list(APPEND ALGORITHM_SOURCES
        modules/retrieval/pca_whitening_cuda.h
        modules/retrieval/pca_whitening_cuda.cu
    )
endif()

# Add SfM CUDA kernels when CUDAToolkit is present
if(CUDAToolkit_FOUND)
    list(APPEND ALGORITHM_SOURCES
        modules/gpu_cascade_hash/gpu_cascade_hash.h
        modules/gpu_cascade_hash/gpu_cascade_hash.cpp
        modules/gpu_cascade_hash/cuda_cascade_hash_kernel.h
        modules/gpu_cascade_hash/cuda_cascade_hash_kernel.cu
        modules/sfm/cuda/cuda_sfm_common.cuh
        modules/sfm/cuda/cuda_triangulation.cuh
        modules/sfm/cuda/cuda_triangulation.cu
        modules/sfm/cuda/cuda_reproj.cuh
        modules/sfm/cuda/cuda_reproj.cu
        modules/sfm/cuda/cuda_resection.cuh
        modules/sfm/cuda/cuda_resection.cu
    )
    message(STATUS "InsightATAlgorithm: CUDA kernels enabled (cascade_hash / triangulation / reproj / resection)")
else()
    message(STATUS "InsightATAlgorithm: CUDA kernels disabled (CUDAToolkit not found)")
endif()

# ─────────────────────────────────────────────────────────────
# 创建库目标
# ─────────────────────────────────────────────────────────────

include_directories(
    ${CMAKE_SOURCE_DIR}/third_party/PoseLib
    ${CMAKE_BINARY_DIR}/third_party/PoseLib/generated_headers
)

add_library(InsightATAlgorithm STATIC ${ALGORITHM_SOURCES})

# Enable the audited SfM loops without changing OpenMP behavior in other modules
# or passing host compiler flags to CUDA sources.
separate_arguments(INSIGHTAT_SFM_OPENMP_OPTIONS NATIVE_COMMAND "${OpenMP_CXX_FLAGS}")
set_property(SOURCE
    modules/sfm/incremental_sfm_pipeline.cpp
    modules/sfm/incremental_triangulation.cpp
    modules/sfm/fisheye_final_refinement.cpp
    APPEND PROPERTY COMPILE_OPTIONS ${INSIGHTAT_SFM_OPENMP_OPTIONS})
set_property(SOURCE
    modules/sfm/incremental_sfm_pipeline.cpp
    modules/sfm/incremental_triangulation.cpp
    modules/sfm/fisheye_final_refinement.cpp
    APPEND PROPERTY INCLUDE_DIRECTORIES ${OpenMP_CXX_INCLUDE_DIRS})

# Project-native IDC container implementation. Keep it independent from the
# higher-level algorithm library so sfm_module can serialize BA cases without
# introducing a dependency cycle.
add_library(insightat_io STATIC
    io/idc_writer.h
    io/idc_writer.cpp
    io/idc_reader.h
    io/idc_reader.cpp
)
target_include_directories(insightat_io
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/..
)
target_link_libraries(insightat_io PUBLIC glog::glog Eigen3::Eigen)

# ─────────────────────────────────────────────────────────────
# 链接依赖
# ─────────────────────────────────────────────────────────────

target_include_directories(InsightATAlgorithm
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/..
        ${CMAKE_SOURCE_DIR}/third_party
        ${CMAKE_SOURCE_DIR}/third_party/PoseLib
)

target_link_libraries(InsightATAlgorithm
    PUBLIC
        glog::glog
        insightat_io
        InsightATDatabase
        util
        algorithm_camera
        sfm_module
        PoseLib
        PoseLib::PoseLib
        ${OpenCV_LIBS}
    PRIVATE
        Threads::Threads
        ${OpenMP_CXX_LIBRARIES}
)

if(TARGET sift_gpu)
    target_link_libraries(InsightATAlgorithm
        PUBLIC
            sift_gpu
            ${GLEW_LIBRARIES}
            ${OPENGL_LIBRARIES}
    )
    target_compile_definitions(InsightATAlgorithm PUBLIC INSIGHTAT_ENABLE_SIFTGPU=1)
    message(STATUS "InsightATAlgorithm: optional SiftGPU backend enabled")
else()
    target_compile_definitions(InsightATAlgorithm PUBLIC INSIGHTAT_ENABLE_SIFTGPU=0)
    message(STATUS "InsightATAlgorithm: SiftGPU backend disabled")
endif()

# Optional PopSift backend for SIFT extraction (CUDA required).
# If PopSift is not available, fall back to SiftGPU (EGL+GLSL).
if(TARGET PopSift::popsift)
    target_link_libraries(InsightATAlgorithm PUBLIC PopSift::popsift)
    target_compile_definitions(InsightATAlgorithm PUBLIC HAVE_CUDA)
    message(STATUS "InsightATAlgorithm: PopSift backend enabled (CUDA SIFT extraction)")
elseif(TARGET sift_gpu)
    message(STATUS "InsightATAlgorithm: PopSift not available, using SiftGPU backend (GLSL SIFT extraction)")
else()
    message(FATAL_ERROR
        "InsightATAlgorithm: Neither PopSift::popsift nor sift_gpu target is available. "
        "Either enable CUDA+PopSift or enable SiftGPU.")
endif()

# CUDA PCA: compile definition + link cuBLAS/cuSOLVER so all consumers resolve the .cu symbols
if(INSIGHTAT_USE_CUDA_PCA)
    target_compile_definitions(InsightATAlgorithm PUBLIC INSIGHTAT_USE_CUDA_PCA)
    target_link_libraries(InsightATAlgorithm PUBLIC ${CUDA_PCA_LIBS})
endif()

# Link CUDA runtime library when CUDA is available
if(CUDAToolkit_FOUND)
    target_link_libraries(InsightATAlgorithm PUBLIC CUDA::cudart)
endif()

# ── Unit test: incremental triangulation (strategy B) ──
add_executable(test_incremental_triangulation modules/sfm/incremental_triangulation_test.cpp)
target_link_libraries(test_incremental_triangulation
    PRIVATE
        InsightATAlgorithm
        glog::glog
)
target_include_directories(test_incremental_triangulation
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/..
        ${CMAKE_SOURCE_DIR}/third_party
)
set_property(TARGET test_incremental_triangulation PROPERTY FOLDER InsightAT/Tests)
if(BUILD_TESTING)
  add_test(NAME IncrementalTriangulationTests COMMAND test_incremental_triangulation)
endif()

# ── SfM diagnosis tool: analyze unregistered images after a SfM run ─────────
add_executable(test_sfm_diagnosis modules/sfm/test_sfm_diagnosis.cpp)
target_link_libraries(test_sfm_diagnosis
    PRIVATE
        InsightATAlgorithm
        PoseLib
        glog::glog
)
target_include_directories(test_sfm_diagnosis
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/..
        ${CMAKE_SOURCE_DIR}/third_party
)
set_property(TARGET test_sfm_diagnosis PROPERTY FOLDER InsightAT/Tests)

# ── SfM diagnosis – clean from-scratch triangulation (no incremental_triangulation dependency) ──
add_executable(test_sfm_diag2 modules/sfm/test_sfm_diag2.cpp)
target_link_libraries(test_sfm_diag2
    PRIVATE
        InsightATAlgorithm
        PoseLib
        glog::glog
)
target_include_directories(test_sfm_diag2
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/..
        ${CMAKE_SOURCE_DIR}/third_party
)
set_property(TARGET test_sfm_diag2 PROPERTY FOLDER InsightAT/Tests)

# ── Unit tests: camera-model storage and geometry ──────────────────────────
if(GTest_FOUND)
  add_executable(test_intrinsics_bootstrap
      modules/sfm/intrinsics_bootstrap_test.cpp)
  target_link_libraries(test_intrinsics_bootstrap
      PRIVATE InsightATAlgorithm GTest::gtest_main Eigen3::Eigen glog::glog)
  target_include_directories(test_intrinsics_bootstrap
      PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME IntrinsicsBootstrapTests COMMAND test_intrinsics_bootstrap)
  set_property(TARGET test_intrinsics_bootstrap PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_intrinsics_schedule
      modules/sfm/intrinsics_schedule_test.cpp)
  target_link_libraries(test_intrinsics_schedule
      PRIVATE InsightATAlgorithm GTest::gtest_main Eigen3::Eigen glog::glog)
  target_include_directories(test_intrinsics_schedule
      PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME IntrinsicsScheduleTests COMMAND test_intrinsics_schedule)
  set_property(TARGET test_intrinsics_schedule PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_radial_f_synthetic
      modules/sfm/radial_f_synthetic_test.cpp)
  target_link_libraries(test_radial_f_synthetic
      PRIVATE InsightATAlgorithm PoseLib GTest::gtest_main Eigen3::Eigen glog::glog)
  target_include_directories(test_radial_f_synthetic
      PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME RadialFSyntheticTests COMMAND test_radial_f_synthetic)
  set_property(TARGET test_radial_f_synthetic PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_ba_resection_regression
      modules/sfm/ba_resection_regression_test.cpp)
  target_link_libraries(test_ba_resection_regression
      PRIVATE InsightATAlgorithm PoseLib GTest::gtest_main Eigen3::Eigen glog::glog)
  target_include_directories(test_ba_resection_regression
      PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME BAResectionRegressionTests COMMAND test_ba_resection_regression)
  set_property(TARGET test_ba_resection_regression PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_resection_fisheye
      modules/sfm/resection_fisheye_test.cpp)
  target_link_libraries(test_resection_fisheye
      PRIVATE InsightATAlgorithm GTest::gtest_main Eigen3::Eigen glog::glog)
  target_include_directories(test_resection_fisheye
      PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME FisheyeResectionTests COMMAND test_resection_fisheye)
  set_property(TARGET test_resection_fisheye PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_view_graph_loader
      modules/sfm/view_graph_loader_test.cpp)
  target_link_libraries(test_view_graph_loader
      PRIVATE InsightATAlgorithm GTest::gtest_main Eigen3::Eigen glog::glog)
  target_include_directories(test_view_graph_loader
      PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME ViewGraphGeometryTests COMMAND test_view_graph_loader)
  set_property(TARGET test_view_graph_loader PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_calibrated_fisheye_geometry
      modules/sfm/calibrated_fisheye_geometry_test.cpp)
  target_link_libraries(test_calibrated_fisheye_geometry
      PRIVATE InsightATAlgorithm PoseLib GTest::gtest_main Eigen3::Eigen glog::glog)
  target_include_directories(test_calibrated_fisheye_geometry
      PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME CalibratedFisheyeGeometryTests COMMAND test_calibrated_fisheye_geometry)
  set_property(TARGET test_calibrated_fisheye_geometry PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_calibrated_pinhole_geometry
      modules/sfm/calibrated_pinhole_geometry_test.cpp)
  target_link_libraries(test_calibrated_pinhole_geometry
      PRIVATE InsightATAlgorithm PoseLib GTest::gtest_main Eigen3::Eigen glog::glog)
  target_include_directories(test_calibrated_pinhole_geometry
      PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME CalibratedPinholeGeometryTests COMMAND test_calibrated_pinhole_geometry)
  set_property(TARGET test_calibrated_pinhole_geometry PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_track_store_idc
      io/track_store_idc_test.cpp)
  target_link_libraries(test_track_store_idc
      PRIVATE
          InsightATAlgorithm
          GTest::gtest_main
          Eigen3::Eigen
          glog::glog)
  target_include_directories(test_track_store_idc
      PRIVATE
          ${CMAKE_CURRENT_SOURCE_DIR}/..
          ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME TrackStoreIdcTests COMMAND test_track_store_idc)
  set_property(TARGET test_track_store_idc PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_colmap_exporter
      export/colmap_exporter_test.cpp)
  target_link_libraries(test_colmap_exporter
      PRIVATE
          InsightATAlgorithm
          GTest::gtest_main
          Eigen3::Eigen
          glog::glog)
  target_include_directories(test_colmap_exporter
      PRIVATE
          ${CMAKE_CURRENT_SOURCE_DIR}/..
          ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME ColmapExporterTests COMMAND test_colmap_exporter)
  set_property(TARGET test_colmap_exporter PROPERTY FOLDER InsightAT/Tests)

  add_executable(test_incremental_triangulation_fisheye
      modules/sfm/incremental_triangulation_fisheye_test.cpp)
  target_link_libraries(test_incremental_triangulation_fisheye
      PRIVATE
          InsightATAlgorithm
          GTest::gtest_main
          Eigen3::Eigen
          glog::glog)
  target_include_directories(test_incremental_triangulation_fisheye
      PRIVATE
          ${CMAKE_CURRENT_SOURCE_DIR}/..
          ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME FisheyeIncrementalTriangulationTests
           COMMAND test_incremental_triangulation_fisheye)
  set_property(TARGET test_incremental_triangulation_fisheye PROPERTY FOLDER InsightAT/Tests)
endif()

# ── Resection candidate cache unit test ────────────────────────────────────
add_executable(test_resection_candidate_cache modules/sfm/test_resection_candidate_cache.cpp)
target_link_libraries(test_resection_candidate_cache
    PRIVATE
        InsightATAlgorithm
        PoseLib
        glog::glog
)
target_include_directories(test_resection_candidate_cache
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/..
        ${CMAKE_SOURCE_DIR}/third_party
)
set_property(TARGET test_resection_candidate_cache PROPERTY FOLDER InsightAT/Tests)
if(BUILD_TESTING)
  add_test(NAME ResectionCandidateCacheTests COMMAND test_resection_candidate_cache)
endif()

add_executable(test_fisheye_final_refinement modules/sfm/test_fisheye_final_refinement.cpp)
target_link_libraries(test_fisheye_final_refinement
    PRIVATE
        InsightATAlgorithm
        glog::glog
)
target_include_directories(test_fisheye_final_refinement
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/..
        ${CMAKE_SOURCE_DIR}/third_party
)
set_property(TARGET test_fisheye_final_refinement PROPERTY FOLDER InsightAT/Tests)
if(BUILD_TESTING)
  add_test(NAME FisheyeFinalRefinementTests COMMAND test_fisheye_final_refinement)
endif()

add_executable(test_direct_match_support modules/sfm/test_direct_match_support.cpp)
target_link_libraries(test_direct_match_support
    PRIVATE
        InsightATAlgorithm
        glog::glog
)
target_include_directories(test_direct_match_support
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/..
        ${CMAKE_SOURCE_DIR}/third_party
)
set_property(TARGET test_direct_match_support PROPERTY FOLDER InsightAT/Tests)
if(BUILD_TESTING)
  add_test(NAME DirectMatchSupportTests COMMAND test_direct_match_support)
endif()

if(BUILD_TESTING)
    add_executable(test_poselib_parallel_resection modules/sfm/test_poselib_parallel_resection.cpp)
    target_link_libraries(test_poselib_parallel_resection
        PRIVATE InsightATAlgorithm Threads::Threads
    )
    add_test(NAME poselib_parallel_resection COMMAND test_poselib_parallel_resection)
    set_property(TARGET test_poselib_parallel_resection PROPERTY FOLDER InsightAT/Tests)

    add_executable(test_sfm_parallel_postprocess modules/sfm/test_sfm_parallel_postprocess.cpp)
    target_link_libraries(test_sfm_parallel_postprocess
        PRIVATE InsightATAlgorithm OpenMP::OpenMP_CXX)
    add_test(NAME sfm_parallel_postprocess COMMAND test_sfm_parallel_postprocess)
    set_property(TARGET test_sfm_parallel_postprocess PROPERTY FOLDER InsightAT/Tests)
    add_executable(test_sfm_ba_input modules/sfm/test_sfm_ba_input.cpp)
    target_link_libraries(test_sfm_ba_input PRIVATE InsightATAlgorithm)
    add_test(NAME sfm_ba_input COMMAND test_sfm_ba_input)
    set_property(TARGET test_sfm_ba_input PROPERTY FOLDER InsightAT/Tests)
endif()

# ── CPU cascade hash test ──
add_executable(test_cpu_cascade_hash
    modules/cpu_cascade_hash/cpu_cascade_hash_test.cpp
)
target_link_libraries(test_cpu_cascade_hash
    PRIVATE
        InsightATAlgorithm
        glog::glog
)
target_include_directories(test_cpu_cascade_hash
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/..
        ${CMAKE_SOURCE_DIR}/third_party
)
set_property(TARGET test_cpu_cascade_hash PROPERTY FOLDER InsightAT/Tests)
if(BUILD_TESTING)
  add_test(NAME CpuCascadeHashTests COMMAND test_cpu_cascade_hash)
endif()

# CLI tools live in src/cli/ (added from src/CMakeLists.txt after this directory).

# ─────────────────────────────────────────────────────────────
# 编译选项
# ─────────────────────────────────────────────────────────────

if(MSVC)
    target_compile_options(InsightATAlgorithm PRIVATE
        "$<$<COMPILE_LANGUAGE:C>:/W4>"
        "$<$<COMPILE_LANGUAGE:CXX>:/W4>"
    )
else()
    target_compile_options(InsightATAlgorithm PRIVATE
        "$<$<COMPILE_LANGUAGE:C>:-Wall;-Wextra;-Wpedantic>"
        "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wpedantic>"
    )
endif()

set_property(TARGET InsightATAlgorithm PROPERTY FOLDER InsightAT/Algorithm)
# ─────────────────────────────────────────────────────────────
# Geometry module – GPU RANSAC (H / F / E)
# ─────────────────────────────────────────────────────────────
# geo_ransac is built unconditionally; it only needs OpenGL 4.3 + EGL.
# InsightATAlgorithm links against it so that the two-view geometry
# solver is available to all downstream tools and the main application.

add_subdirectory(modules/geometry)

target_link_libraries(InsightATAlgorithm
    PUBLIC
        geo_ransac
)

# CUDA geo is available project-wide when cuda_geo_ransac target exists.
# isat_geo / isat_geo_cuda linkage is handled in src/cli/CMakeLists.txt.
if(TARGET cuda_geo_ransac)
  add_compile_definitions(INSIGHTAT_HAS_CUDA_GEO=1)
  message(STATUS "InsightATAlgorithm: INSIGHTAT_HAS_CUDA_GEO=1 (global)")
endif()

if(TARGET cuda_geo_ransac AND TARGET GTest::gtest_main)
  add_executable(test_cuda_bearing_ransac modules/sfm/cuda_bearing_ransac_test.cpp)
  target_link_libraries(test_cuda_bearing_ransac
      PRIVATE InsightATAlgorithm cuda_geo_ransac PoseLib GTest::gtest_main Eigen3::Eigen glog::glog)
  target_include_directories(test_cuda_bearing_ransac
      PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
  add_test(NAME CudaBearingRansacTests COMMAND test_cuda_bearing_ransac)
  set_property(TARGET test_cuda_bearing_ransac PROPERTY FOLDER InsightAT/Tests)
endif()

# ─────────────────────────────────────────────────────────────
# SfM module – two-view reconstruction (CPU/Eigen)
# ─────────────────────────────────────────────────────────────

add_subdirectory(modules/sfm)

target_link_libraries(InsightATAlgorithm
    PUBLIC
        sfm_module
)

add_executable(test_feature_catalog modules/sfm/test_feature_catalog.cpp)
target_link_libraries(test_feature_catalog PRIVATE InsightATAlgorithm glog::glog)
target_include_directories(test_feature_catalog PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
set_property(TARGET test_feature_catalog PROPERTY FOLDER InsightAT/Tests)
if(BUILD_TESTING)
  add_test(NAME FeatureCatalogTests COMMAND test_feature_catalog)
endif()

add_executable(test_incremental_track_strategy modules/sfm/test_incremental_track_strategy.cpp)
target_link_libraries(test_incremental_track_strategy PRIVATE InsightATAlgorithm glog::glog)
target_include_directories(test_incremental_track_strategy PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/.. ${CMAKE_SOURCE_DIR}/third_party)
set_property(TARGET test_incremental_track_strategy PROPERTY FOLDER InsightAT/Tests)
if(BUILD_TESTING)
  add_test(NAME IncrementalTrackStrategyTests COMMAND test_incremental_track_strategy)
endif()
