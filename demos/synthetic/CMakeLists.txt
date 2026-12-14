add_library(osv_demo_source STATIC DemoSource.cpp)
target_include_directories(osv_demo_source PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/../../src")
target_link_libraries(osv_demo_source PUBLIC osv_avm_core)
