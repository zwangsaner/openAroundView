find_package(SDL2 CONFIG REQUIRED)

add_library(osv_avm_audio STATIC AlertTone.cpp)
target_include_directories(osv_avm_audio PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../..")
target_link_libraries(osv_avm_audio PUBLIC SDL2::SDL2)
