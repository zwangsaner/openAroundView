if(NOT TARGET opencv_imgcodecs)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
endif()
add_library(osv_avm_transport STATIC
    BoardClient.cpp
    Channel.cpp
    Protocol.cpp
    ServiceClient.cpp
    protocol/Configuration.cpp
    protocol/Input.cpp
    protocol/Jpeg.cpp
    protocol/Result.cpp
    protocol/Signals.cpp
    protocol/Video.cpp
)
set_target_properties(osv_avm_transport PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(osv_avm_transport PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../..")
target_link_libraries(osv_avm_transport PUBLIC osv_avm_core PRIVATE opencv_imgcodecs)

# Encoding on the board only needs CANN. A board-stream receiver can
# optionally link FFmpeg for low-delay H.264 software or NVDEC decoding.
if(OSV_BUILD_COCKPIT OR OSV_BUILD_AVM_BENCHMARK)
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(OSV_VIDEO QUIET IMPORTED_TARGET libavcodec libavutil libswscale)
    endif()
    if(TARGET PkgConfig::OSV_VIDEO)
        target_link_libraries(osv_avm_transport PRIVATE PkgConfig::OSV_VIDEO)
        target_compile_definitions(osv_avm_transport PRIVATE OSV_VIDEO_FFMPEG)
        if(TARGET osv_cuda_gl)
            target_include_directories(osv_avm_transport SYSTEM PRIVATE ${CUDAToolkit_INCLUDE_DIRS})
            target_compile_definitions(osv_avm_transport PRIVATE OSV_VIDEO_NVDEC)
            message(STATUS "Board-stream client supports NVDEC")
        endif()
    else()
        message(STATUS "FFmpeg development libraries unavailable. Board-stream client supports JPEG only.")
    endif()
endif()

if(BUILD_TESTING AND OSV_BUILD_AVM_SERVICE)
    add_executable(osv_transport_test "${PROJECT_SOURCE_DIR}/tests/avm/transport_test.cpp")
    target_link_libraries(osv_transport_test PRIVATE osv_avm_transport osv_avm_calibration)
    add_test(NAME avm_transport COMMAND osv_transport_test)
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        add_test(NAME avm_service_session COMMAND "${Python3_EXECUTABLE}"
            "${PROJECT_SOURCE_DIR}/tests/avm/service_test.py" $<TARGET_FILE:avm_service> $<TARGET_FILE:osv_transport_test>)
        add_test(NAME avm_board_stream COMMAND "${Python3_EXECUTABLE}"
            "${PROJECT_SOURCE_DIR}/tests/avm/board_stream_test.py" $<TARGET_FILE:avm_service> $<TARGET_FILE:osv_transport_test>)
        set_tests_properties(avm_service_session avm_board_stream PROPERTIES TIMEOUT 30)
    endif()
endif()
