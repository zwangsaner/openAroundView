cmake_minimum_required(VERSION 3.22)

if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(OpenSurroundViewCore LANGUAGES CXX)
    include(CTest)
endif()

add_subdirectory(geometry)

if(NOT TARGET opencv_core OR NOT TARGET opencv_imgproc)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc)
endif()

add_library(osv_avm_views OBJECT algorithm/Types.cpp algorithm/CameraViews.cpp)
set_target_properties(osv_avm_views PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(osv_avm_views PUBLIC cxx_std_11)
target_link_libraries(osv_avm_views PUBLIC osv_surround_view_geometry opencv_core opencv_imgproc)

add_library(osv_avm_core
    algorithm/calibration/CalibrationMatches.cpp
    algorithm/calibration/GroundCalibration.cpp
    algorithm/calibration/GroundEstimator.cpp
    algorithm/calibration/MarkingCalibration.cpp
    algorithm/calibration/MarkingEstimator.cpp
    algorithm/calibration/MarkingEvidence.cpp
    algorithm/calibration/ObservationWindow.cpp
    algorithm/calibration/OnlineCalibration.cpp
    algorithm/calibration/SceneReference.cpp
    algorithm/history/HistoryClock.cpp
    algorithm/history/TerrainAtlas.cpp
    algorithm/parking/ParkingMode.cpp
    algorithm/parking/ParkingTrajectory.cpp
    algorithm/pipeline/Processor.cpp
    algorithm/projection/BlendMap.cpp
    algorithm/projection/ExposureBalance.cpp
    algorithm/projection/Panorama.cpp
    algorithm/projection/ProjectionBuilder.cpp
    algorithm/projection/ProjectionCache.cpp
    algorithm/projection/ProjectionExecutor.cpp
    algorithm/projection/SeamSelection.cpp
    algorithm/projection/SurroundProjector.cpp
    algorithm/scene/GroundEvidence.cpp
    algorithm/scene/GroundScene.cpp
    algorithm/tracking/Assistance.cpp
    algorithm/tracking/LaneTracker.cpp
    algorithm/tracking/MotionDetector.cpp
    algorithm/tracking/Odometry.cpp
)
set_target_properties(osv_avm_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(BUILD_SHARED_LIBS)
    set_target_properties(osv_avm_core PROPERTIES OUTPUT_NAME avm_core)
endif()
target_link_libraries(osv_avm_core PUBLIC osv_avm_views)

set(core_test "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/avm/core_test.cpp")
if(BUILD_TESTING AND EXISTS "${core_test}")
    add_executable(osv_avm_core_test "${core_test}")
    target_include_directories(osv_avm_core_test PRIVATE algorithm)
    target_link_libraries(osv_avm_core_test PRIVATE osv_avm_core)
    add_test(NAME avm_core_profiles COMMAND osv_avm_core_test)
endif()

set(observability_test "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/avm/calibration_observability_test.cpp")
if(BUILD_TESTING AND EXISTS "${observability_test}")
    add_executable(osv_avm_observability_test "${observability_test}")
    target_include_directories(osv_avm_observability_test PRIVATE algorithm)
    target_link_libraries(osv_avm_observability_test PRIVATE osv_avm_core)
    add_test(NAME avm_calibration_observability COMMAND osv_avm_observability_test)
endif()
