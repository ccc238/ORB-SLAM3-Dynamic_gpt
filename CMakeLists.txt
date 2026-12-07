cmake_minimum_required(VERSION 3.10)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
project(ORB_SLAM3)

execute_process(COMMAND git -C ${PROJECT_SOURCE_DIR} rev-parse HEAD
    OUTPUT_VARIABLE ORB_SLAM3_GIT_COMMIT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
if(NOT ORB_SLAM3_GIT_COMMIT)
    set(ORB_SLAM3_GIT_COMMIT "unknown")
endif()

IF(NOT CMAKE_BUILD_TYPE)
  SET(CMAKE_BUILD_TYPE Release)
ENDIF()

MESSAGE("Build type: " ${CMAKE_BUILD_TYPE})

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}  -Wall   -O3")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall   -O3")
set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -march=native")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -march=native")

set(CMAKE_CXX_EXTENSIONS OFF)
add_definitions(-DCOMPILEDWITHC11)

LIST(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake_modules)

find_package(OpenCV 4.4)
   if(NOT OpenCV_FOUND)
      message(FATAL_ERROR "OpenCV > 4.4 not found.")
   endif()

MESSAGE("OPENCV VERSION:")
MESSAGE(${OpenCV_VERSION})

find_package(Eigen3 3.1.0 REQUIRED)
find_package(Pangolin REQUIRED)
find_package(realsense2)

include_directories(
${PROJECT_SOURCE_DIR}
${PROJECT_SOURCE_DIR}/include
${PROJECT_SOURCE_DIR}/include/CameraModels
${PROJECT_SOURCE_DIR}/Thirdparty/Sophus
${EIGEN3_INCLUDE_DIR}
${Pangolin_INCLUDE_DIRS}
)

if(CMAKE_BINARY_DIR STREQUAL PROJECT_SOURCE_DIR OR
   CMAKE_BINARY_DIR STREQUAL "${PROJECT_SOURCE_DIR}/build")
    message(FATAL_ERROR "Use a separate directory, e.g. -B build_yolo11; preserve original build")
endif()
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(ONNXRUNTIME_ROOT "${PROJECT_SOURCE_DIR}/third_party_ort/onnxruntime-linux-x64-1.17.3" CACHE PATH "ORT C++ SDK")
find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h HINTS "${ONNXRUNTIME_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
find_library(ONNXRUNTIME_LIBRARY onnxruntime HINTS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)
include_directories(${ONNXRUNTIME_INCLUDE_DIR})

add_library(${PROJECT_NAME} SHARED
src/YOLOSeg.cpp
src/B2MotionEvidence.cc
src/Stage2BackgroundSupport.cc
src/B3SemanticGeometryFusion.cc
src/B4TemporalStateMachine.cc
src/Deep/DynamicDetector.cc
src/Deep/InstanceTrackManager.cc
src/Deep/MaskPostProcessor.cc
src/Deep/MaskPreview.cc
src/System.cc
src/Tracking.cc
src/TrackingDiagnostics.cc
src/FrontendDiagnosticLog.cc
src/LocalMapping.cc
src/LoopClosing.cc
src/ORBextractor.cc
src/ORBmatcher.cc
src/FrameDrawer.cc
src/Converter.cc
src/MapPoint.cc
src/KeyFrame.cc
src/Atlas.cc
src/Map.cc
src/MapDrawer.cc
src/Optimizer.cc
src/Frame.cc
src/FrameSemanticAnnotator.cc
src/FeaturePolicyEvaluator.cc
src/FineFeaturePolicy.cc
src/StaticQuality.cc
src/MapAdmission.cc
src/KeyFrameDatabase.cc
src/Sim3Solver.cc
src/Viewer.cc
src/ImuTypes.cc
src/G2oTypes.cc
src/CameraModels/Pinhole.cpp
src/CameraModels/KannalaBrandt8.cpp
src/OptimizableTypes.cpp
src/MLPnPsolver.cpp
src/GeometricTools.cc
src/TwoViewReconstruction.cc
src/Config.cc
src/Settings.cc
include/System.h
include/Tracking.h
include/LocalMapping.h
include/LoopClosing.h
include/ORBextractor.h
include/ORBmatcher.h
include/FrameDrawer.h
include/Converter.h
include/MapPoint.h
include/KeyFrame.h
include/Atlas.h
include/Map.h
include/MapDrawer.h
include/Optimizer.h
include/Frame.h
include/KeyFrameDatabase.h
include/Sim3Solver.h
include/Viewer.h
include/ImuTypes.h
include/G2oTypes.h
include/CameraModels/GeometricCamera.h
include/CameraModels/Pinhole.h
include/CameraModels/KannalaBrandt8.h
include/OptimizableTypes.h
include/MLPnPsolver.h
include/GeometricTools.h
include/TwoViewReconstruction.h
include/SerializationUtils.h
include/Config.h
include/Settings.h)
target_compile_definitions(${PROJECT_NAME} PRIVATE ORB_SLAM3_GIT_COMMIT="${ORB_SLAM3_GIT_COMMIT}")
option(POINT_POLICY_DIAGNOSTICS "Read-only main-ORB snapshots before policy filtering" OFF)
if(POINT_POLICY_DIAGNOSTICS)
    target_sources(${PROJECT_NAME} PRIVATE src/PointPolicyDiagnostics.cc)
    target_compile_definitions(${PROJECT_NAME} PRIVATE POINT_POLICY_DIAGNOSTICS)
endif()

option(STAGE1_DIAGNOSTICS "Read-only P classification and pose trial sidecars" OFF)
if(STAGE1_DIAGNOSTICS)
    target_sources(${PROJECT_NAME} PRIVATE src/Stage1Diagnostics.cc)
    target_compile_definitions(${PROJECT_NAME} PRIVATE STAGE1_DIAGNOSTICS)
endif()

# Reuse the proven dependencies. Their own CMake writes into source lib/.
foreach(DEPENDENCY Thirdparty/g2o/lib/libg2o.so Thirdparty/DBoW2/lib/libDBoW2.so)
    if(NOT EXISTS "${PROJECT_SOURCE_DIR}/${DEPENDENCY}")
        message(FATAL_ERROR "Required existing dependency missing: ${DEPENDENCY}")
    endif()
endforeach()

target_link_libraries(${PROJECT_NAME}
${ONNXRUNTIME_LIBRARY}
${OpenCV_LIBS}
${EIGEN3_LIBS}
${Pangolin_LIBRARIES}
${PROJECT_SOURCE_DIR}/Thirdparty/DBoW2/lib/libDBoW2.so
${PROJECT_SOURCE_DIR}/Thirdparty/g2o/lib/libg2o.so
-lboost_serialization
-lcrypto
)

# If RealSense SDK is found the library is added and its examples compiled
if(realsense2_FOUND)
    include_directories(${PROJECT_NAME}
    ${realsense_INCLUDE_DIR}
    )
    target_link_libraries(${PROJECT_NAME}
    ${realsense2_LIBRARY}
    )
endif()


# Build examples

# RGB-D examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples/RGB-D)

add_executable(rgbd_tum
        Examples/RGB-D/rgbd_tum.cc)
target_link_libraries(rgbd_tum ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(rgbd_realsense_D435i
            Examples/RGB-D/rgbd_realsense_D435i.cc)
    target_link_libraries(rgbd_realsense_D435i ${PROJECT_NAME})
endif()


# RGB-D inertial examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples/RGB-D-Inertial)

if(realsense2_FOUND)
    add_executable(rgbd_inertial_realsense_D435i
            Examples/RGB-D-Inertial/rgbd_inertial_realsense_D435i.cc)
    target_link_libraries(rgbd_inertial_realsense_D435i ${PROJECT_NAME})
endif()

#Stereo examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples/Stereo)

add_executable(stereo_kitti
        Examples/Stereo/stereo_kitti.cc)
target_link_libraries(stereo_kitti ${PROJECT_NAME})

add_executable(stereo_euroc
        Examples/Stereo/stereo_euroc.cc)
target_link_libraries(stereo_euroc ${PROJECT_NAME})

add_executable(stereo_tum_vi
        Examples/Stereo/stereo_tum_vi.cc)
target_link_libraries(stereo_tum_vi ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(stereo_realsense_t265
            Examples/Stereo/stereo_realsense_t265.cc)
    target_link_libraries(stereo_realsense_t265 ${PROJECT_NAME})

    add_executable(stereo_realsense_D435i
            Examples/Stereo/stereo_realsense_D435i.cc)
    target_link_libraries(stereo_realsense_D435i ${PROJECT_NAME})
endif()

#Monocular examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples/Monocular)

add_executable(mono_tum
        Examples/Monocular/mono_tum.cc)
target_link_libraries(mono_tum ${PROJECT_NAME})

add_executable(mono_kitti
        Examples/Monocular/mono_kitti.cc)
target_link_libraries(mono_kitti ${PROJECT_NAME})

add_executable(mono_euroc
        Examples/Monocular/mono_euroc.cc)
target_link_libraries(mono_euroc ${PROJECT_NAME})

add_executable(mono_tum_vi
        Examples/Monocular/mono_tum_vi.cc)
target_link_libraries(mono_tum_vi ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(mono_realsense_t265
            Examples/Monocular/mono_realsense_t265.cc)
    target_link_libraries(mono_realsense_t265 ${PROJECT_NAME})

    add_executable(mono_realsense_D435i
            Examples/Monocular/mono_realsense_D435i.cc)
    target_link_libraries(mono_realsense_D435i ${PROJECT_NAME})
endif()

#Monocular inertial examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples/Monocular-Inertial)

add_executable(mono_inertial_euroc
        Examples/Monocular-Inertial/mono_inertial_euroc.cc)
target_link_libraries(mono_inertial_euroc ${PROJECT_NAME})

add_executable(mono_inertial_tum_vi
        Examples/Monocular-Inertial/mono_inertial_tum_vi.cc)
target_link_libraries(mono_inertial_tum_vi ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(mono_inertial_realsense_t265
            Examples/Monocular-Inertial/mono_inertial_realsense_t265.cc)
    target_link_libraries(mono_inertial_realsense_t265 ${PROJECT_NAME})

    add_executable(mono_inertial_realsense_D435i
            Examples/Monocular-Inertial/mono_inertial_realsense_D435i.cc)
    target_link_libraries(mono_inertial_realsense_D435i ${PROJECT_NAME})
endif()

#Stereo Inertial examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples/Stereo-Inertial)

add_executable(stereo_inertial_euroc
        Examples/Stereo-Inertial/stereo_inertial_euroc.cc)
target_link_libraries(stereo_inertial_euroc ${PROJECT_NAME})

add_executable(stereo_inertial_tum_vi
        Examples/Stereo-Inertial/stereo_inertial_tum_vi.cc)
target_link_libraries(stereo_inertial_tum_vi ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(stereo_inertial_realsense_t265
            Examples/Stereo-Inertial/stereo_inertial_realsense_t265.cc)
    target_link_libraries(stereo_inertial_realsense_t265 ${PROJECT_NAME})

    add_executable(stereo_inertial_realsense_D435i
            Examples/Stereo-Inertial/stereo_inertial_realsense_D435i.cc)
    target_link_libraries(stereo_inertial_realsense_D435i ${PROJECT_NAME})
endif()

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples/Calibration)
if(realsense2_FOUND)
    add_executable(recorder_realsense_D435i
            Examples/Calibration/recorder_realsense_D435i.cc)
    target_link_libraries(recorder_realsense_D435i ${PROJECT_NAME})

    add_executable(recorder_realsense_T265
            Examples/Calibration/recorder_realsense_T265.cc)
    target_link_libraries(recorder_realsense_T265 ${PROJECT_NAME})
endif()

#Old examples

# RGB-D examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples_old/RGB-D)

add_executable(rgbd_tum_old
        Examples_old/RGB-D/rgbd_tum.cc)
target_link_libraries(rgbd_tum_old ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(rgbd_realsense_D435i_old
            Examples_old/RGB-D/rgbd_realsense_D435i.cc)
    target_link_libraries(rgbd_realsense_D435i_old ${PROJECT_NAME})
endif()


# RGB-D inertial examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples_old/RGB-D-Inertial)

if(realsense2_FOUND)
    add_executable(rgbd_inertial_realsense_D435i_old
            Examples_old/RGB-D-Inertial/rgbd_inertial_realsense_D435i.cc)
    target_link_libraries(rgbd_inertial_realsense_D435i_old ${PROJECT_NAME})
endif()

#Stereo examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples_old/Stereo)

add_executable(stereo_kitti_old
        Examples_old/Stereo/stereo_kitti.cc)
target_link_libraries(stereo_kitti_old ${PROJECT_NAME})

add_executable(stereo_euroc_old
        Examples_old/Stereo/stereo_euroc.cc)
target_link_libraries(stereo_euroc_old ${PROJECT_NAME})

add_executable(stereo_tum_vi_old
        Examples_old/Stereo/stereo_tum_vi.cc)
target_link_libraries(stereo_tum_vi_old ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(stereo_realsense_t265_old
            Examples_old/Stereo/stereo_realsense_t265.cc)
    target_link_libraries(stereo_realsense_t265_old ${PROJECT_NAME})

    add_executable(stereo_realsense_D435i_old
            Examples_old/Stereo/stereo_realsense_D435i.cc)
    target_link_libraries(stereo_realsense_D435i_old ${PROJECT_NAME})
endif()

#Monocular examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples_old/Monocular)

add_executable(mono_tum_old
        Examples_old/Monocular/mono_tum.cc)
target_link_libraries(mono_tum_old ${PROJECT_NAME})

add_executable(mono_kitti_old
        Examples_old/Monocular/mono_kitti.cc)
target_link_libraries(mono_kitti_old ${PROJECT_NAME})

add_executable(mono_euroc_old
        Examples_old/Monocular/mono_euroc.cc)
target_link_libraries(mono_euroc_old ${PROJECT_NAME})

add_executable(mono_tum_vi_old
        Examples_old/Monocular/mono_tum_vi.cc)
target_link_libraries(mono_tum_vi_old ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(mono_realsense_t265_old
            Examples_old/Monocular/mono_realsense_t265.cc)
    target_link_libraries(mono_realsense_t265_old ${PROJECT_NAME})

    add_executable(mono_realsense_D435i_old
            Examples_old/Monocular/mono_realsense_D435i.cc)
    target_link_libraries(mono_realsense_D435i_old ${PROJECT_NAME})
endif()

#Monocular inertial examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples_old/Monocular-Inertial)

add_executable(mono_inertial_euroc_old
        Examples_old/Monocular-Inertial/mono_inertial_euroc.cc)
target_link_libraries(mono_inertial_euroc_old ${PROJECT_NAME})

add_executable(mono_inertial_tum_vi_old
        Examples_old/Monocular-Inertial/mono_inertial_tum_vi.cc)
target_link_libraries(mono_inertial_tum_vi_old ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(mono_inertial_realsense_t265_old
            Examples_old/Monocular-Inertial/mono_inertial_realsense_t265.cc)
    target_link_libraries(mono_inertial_realsense_t265_old ${PROJECT_NAME})

    add_executable(mono_inertial_realsense_D435i_old
            Examples_old/Monocular-Inertial/mono_inertial_realsense_D435i.cc)
    target_link_libraries(mono_inertial_realsense_D435i_old ${PROJECT_NAME})
endif()

#Stereo Inertial examples
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples_old/Stereo-Inertial)

add_executable(stereo_inertial_euroc_old
        Examples_old/Stereo-Inertial/stereo_inertial_euroc.cc)
target_link_libraries(stereo_inertial_euroc_old ${PROJECT_NAME})

add_executable(stereo_inertial_tum_vi_old
        Examples_old/Stereo-Inertial/stereo_inertial_tum_vi.cc)
target_link_libraries(stereo_inertial_tum_vi_old ${PROJECT_NAME})

if(realsense2_FOUND)
    add_executable(stereo_inertial_realsense_t265_old
            Examples_old/Stereo-Inertial/stereo_inertial_realsense_t265.cc)
    target_link_libraries(stereo_inertial_realsense_t265_old ${PROJECT_NAME})

    add_executable(stereo_inertial_realsense_D435i_old
            Examples_old/Stereo-Inertial/stereo_inertial_realsense_D435i.cc)
    target_link_libraries(stereo_inertial_realsense_D435i_old ${PROJECT_NAME})
endif()

add_executable(ablation_sequence tools/ablation_sequence.cc)
target_link_libraries(ablation_sequence ${PROJECT_NAME})
add_executable(frontend_mask_test tools/frontend_mask_test.cc)
target_link_libraries(frontend_mask_test ${PROJECT_NAME})
add_executable(b2_candidate_test tools/b2_candidate_test.cc)
target_link_libraries(b2_candidate_test ${PROJECT_NAME})
add_executable(b4_state_machine_test tools/b4_state_machine_test.cc)
target_link_libraries(b4_state_machine_test ${PROJECT_NAME})
add_executable(replay_b4_evidence tools/replay_b4_evidence.cc)
target_link_libraries(replay_b4_evidence ${PROJECT_NAME})
add_executable(b4_evidence_expiry_test tools/b4_evidence_expiry_test.cc)
target_link_libraries(b4_evidence_expiry_test ${PROJECT_NAME})
add_executable(instance_track_lifecycle_test tools/instance_track_lifecycle_test.cc)
target_link_libraries(instance_track_lifecycle_test ${PROJECT_NAME})
add_executable(instance_association_test tools/instance_association_test.cc)
target_link_libraries(instance_association_test ${PROJECT_NAME})
add_executable(identity_state_integration_test tools/identity_state_integration_test.cc)
target_link_libraries(identity_state_integration_test ${PROJECT_NAME})
add_executable(identity_system_reset_test tools/identity_system_reset_test.cc)
target_link_libraries(identity_system_reset_test ${PROJECT_NAME})
add_executable(feature_semantic_test tools/feature_semantic_test.cc)
target_link_libraries(feature_semantic_test ${PROJECT_NAME})
add_executable(multiclass_frontend_test tools/multiclass_frontend_test.cc)
target_link_libraries(multiclass_frontend_test ${PROJECT_NAME})
add_executable(b2_reliability_test tools/b2_reliability_test.cc)
target_link_libraries(b2_reliability_test ${PROJECT_NAME})
add_executable(depth_matched_auc_test tools/depth_matched_auc_test.cc)
target_include_directories(depth_matched_auc_test PRIVATE ${PROJECT_SOURCE_DIR}/include)
add_executable(static_quality_test tools/static_quality_test.cc)
target_link_libraries(static_quality_test ${PROJECT_NAME})
add_executable(feature_policy_test tools/feature_policy_test.cc)
target_link_libraries(feature_policy_test ${PROJECT_NAME})
add_executable(coarse_pose_quality_test tools/coarse_pose_quality_test.cc)
target_include_directories(coarse_pose_quality_test PRIVATE ${OpenCV_INCLUDE_DIRS})
add_executable(coarse_feature_filter_test tools/coarse_feature_filter_test.cc)
target_link_libraries(coarse_feature_filter_test ${PROJECT_NAME})
add_executable(fine_feature_policy_test tools/fine_feature_policy_test.cc)
target_link_libraries(fine_feature_policy_test ${PROJECT_NAME})

add_executable(map_admission_test tools/map_admission_test.cc)
target_link_libraries(map_admission_test ${PROJECT_NAME})
add_executable(keyframe_decision_guard_test tools/keyframe_decision_guard_test.cc)
add_executable(frontend_diagnostics_test tools/frontend_diagnostics_test.cc)
target_link_libraries(frontend_diagnostics_test ${PROJECT_NAME})
add_executable(yolo_seg_smoke tools/yolo_seg_smoke.cc src/YOLOSeg.cpp
    src/Deep/DynamicDetector.cc src/Deep/MaskPostProcessor.cc src/Deep/MaskPreview.cc)
target_link_libraries(yolo_seg_smoke ${OpenCV_LIBS} ${ONNXRUNTIME_LIBRARY})

# Override every target, including the unchanged mono / old examples, so no
# target in this build can overwrite a baseline executable or shared library.
get_property(ISOLATED_TARGETS DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
foreach(ISOLATED_TARGET ${ISOLATED_TARGETS})
    set_target_properties(${ISOLATED_TARGET} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
        ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
        BUILD_RPATH "${CMAKE_BINARY_DIR}/lib;${ONNXRUNTIME_ROOT}/lib")
endforeach()

if(STAGE1_DIAGNOSTICS)
    add_executable(stage1_diagnostics_test EXCLUDE_FROM_ALL tools/stage1_diagnostics_test.cc)
    target_link_libraries(stage1_diagnostics_test ${PROJECT_NAME})
    set_target_properties(stage1_diagnostics_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
        BUILD_RPATH "${CMAKE_BINARY_DIR}/lib;${ONNXRUNTIME_ROOT}/lib")
endif()

if(STAGE1_DIAGNOSTICS)
    add_executable(stage2_background_support_test EXCLUDE_FROM_ALL tools/stage2_background_support_test.cc)
    target_link_libraries(stage2_background_support_test ${PROJECT_NAME})
    set_target_properties(stage2_background_support_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
        BUILD_RPATH "${CMAKE_BINARY_DIR}/lib;${ONNXRUNTIME_ROOT}/lib")
endif()
