find_package(Threads REQUIRED)
add_executable(avm_service main.cpp Session.cpp BoardStream.cpp SensorInput.cpp)
target_link_libraries(avm_service PRIVATE osv_avm_transport osv_avm_io Threads::Threads opencv_imgcodecs)
if(TARGET osv_avm_ascend)
    target_link_libraries(avm_service PRIVATE osv_avm_ascend)
endif()
set_target_properties(avm_service PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
    INSTALL_RPATH "$ORIGIN/../lib"
)
install(TARGETS avm_service RUNTIME DESTINATION bin COMPONENT avm_service)
if(BUILD_SHARED_LIBS)
    install(TARGETS osv_avm_core LIBRARY DESTINATION lib COMPONENT avm_service)
endif()
