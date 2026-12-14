if(NOT TARGET glm::glm)
    find_package(glm CONFIG REQUIRED)
endif()

add_library(osv_surround_view_geometry STATIC BowlMesh.cpp CameraModel.cpp)
set_target_properties(osv_surround_view_geometry PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(osv_surround_view_geometry PUBLIC cxx_std_11)
target_include_directories(osv_surround_view_geometry PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../include")
target_link_libraries(osv_surround_view_geometry PUBLIC glm::glm)
