# Keep the scene compiler and the packaged attribution on the same vehicle.
set(OSV_COCKPIT_MODEL "xiaomi-yu7" CACHE STRING "Bundled cockpit vehicle")
set_property(CACHE OSV_COCKPIT_MODEL PROPERTY STRINGS xiaomi-yu7 taycan-turbo-s)
if(NOT OSV_COCKPIT_MODEL STREQUAL "xiaomi-yu7" AND NOT OSV_COCKPIT_MODEL STREQUAL "taycan-turbo-s")
    message(FATAL_ERROR "OSV_COCKPIT_MODEL must be xiaomi-yu7 or taycan-turbo-s")
endif()
get_filename_component(OSV_COCKPIT_MODEL_DIR
    "${CMAKE_CURRENT_LIST_DIR}/../resources/cockpit/models/${OSV_COCKPIT_MODEL}" ABSOLUTE)
