find_package(Qt5 5.12 REQUIRED COMPONENTS Core)
find_package(PkgConfig REQUIRED)
pkg_check_modules(OSV_HIL REQUIRED IMPORTED_TARGET libavcodec libavutil libswscale)

add_library(osv_isaac_bridge STATIC IsaacLiveFeed.cpp)
target_include_directories(osv_isaac_bridge PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(osv_isaac_bridge PUBLIC Qt5::Core osv_avm_views)

add_executable(osv-isaac-hil SensorSender.cpp)
target_link_libraries(osv-isaac-hil PRIVATE osv_isaac_bridge osv_avm_transport osv_avm_calibration PkgConfig::OSV_HIL)
if(TARGET osv_cuda_gl)
    target_link_libraries(osv-isaac-hil PRIVATE osv_cuda_gl)
endif()
set_target_properties(osv-isaac-hil PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
                                            INSTALL_RPATH "$ORIGIN/../lib")
install(TARGETS osv-isaac-hil RUNTIME DESTINATION bin COMPONENT avm_simulation)
if(BUILD_SHARED_LIBS)
    install(TARGETS osv_avm_core LIBRARY DESTINATION lib COMPONENT avm_simulation)
endif()

if(BUILD_TESTING)
    add_executable(osv_live_feed_test "${PROJECT_SOURCE_DIR}/tests/isaac_sim/live_feed_test.cpp")
    target_link_libraries(osv_live_feed_test PRIVATE osv_isaac_bridge)
    add_test(NAME isaac_live_feed COMMAND osv_live_feed_test)

    if(TARGET avm_service AND TARGET osv_transport_test)
        find_package(Python3 QUIET COMPONENTS Interpreter)
        if(Python3_Interpreter_FOUND)
            add_test(NAME avm_hil_stream COMMAND "${Python3_EXECUTABLE}"
                "${PROJECT_SOURCE_DIR}/tests/avm/hil_test.py" $<TARGET_FILE:avm_service>
                $<TARGET_FILE:osv-isaac-hil> $<TARGET_FILE:osv_transport_test>)
            set_tests_properties(avm_hil_stream PROPERTIES TIMEOUT 30)
        endif()
    endif()
endif()
