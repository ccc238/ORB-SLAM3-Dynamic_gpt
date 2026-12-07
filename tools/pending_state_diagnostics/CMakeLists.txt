cmake_minimum_required(VERSION 3.10)
project(pending_state_diagnostics LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
get_filename_component(ORB_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(ORB_RUNTIME_BUILD "" CACHE PATH "Existing ORB-SLAM3 build whose production B4 is replayed")
if(NOT EXISTS "${ORB_RUNTIME_BUILD}/lib/libORB_SLAM3.so")
    message(FATAL_ERROR "Set ORB_RUNTIME_BUILD to the captured runtime build")
endif()
find_package(OpenCV 4.4 REQUIRED)
find_package(Eigen3 REQUIRED)
add_executable(replay_pending_evidence ../replay_pending_evidence.cc)
target_include_directories(replay_pending_evidence PRIVATE
    "${ORB_ROOT}/include" "${ORB_ROOT}/Thirdparty/Sophus"
    "${ORB_ROOT}/third_party_ort/onnxruntime-linux-x64-1.17.3/include"
    ${OpenCV_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
target_link_libraries(replay_pending_evidence PRIVATE
    "${ORB_RUNTIME_BUILD}/lib/libORB_SLAM3.so"
    "${ORB_ROOT}/third_party_ort/onnxruntime-linux-x64-1.17.3/lib/libonnxruntime.so" ${OpenCV_LIBS})
set_target_properties(replay_pending_evidence PROPERTIES BUILD_RPATH
    "${ORB_RUNTIME_BUILD}/lib;${ORB_ROOT}/third_party_ort/onnxruntime-linux-x64-1.17.3/lib")
