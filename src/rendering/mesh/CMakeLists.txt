# GLB decoding is only needed when compiling a scene.
find_package(Qt5 5.12 REQUIRED COMPONENTS Gui)
find_package(assimp REQUIRED)
add_library(osv_vehicle_mesh STATIC VehicleMesh.cpp)
set_target_properties(osv_vehicle_mesh PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(osv_vehicle_mesh PUBLIC "${PROJECT_SOURCE_DIR}/src")
target_link_libraries(osv_vehicle_mesh PUBLIC Qt5::Gui osv_avm_views PRIVATE assimp::assimp)

if(BUILD_TESTING)
    add_executable(osv_vehicle_mesh_test "${PROJECT_SOURCE_DIR}/tests/rendering/vehicle_mesh_test.cpp")
    target_link_libraries(osv_vehicle_mesh_test PRIVATE osv_vehicle_mesh)
    add_test(NAME cockpit_vehicle_mesh COMMAND osv_vehicle_mesh_test "${OSV_COCKPIT_MODEL_DIR}/model.glb")
endif()
