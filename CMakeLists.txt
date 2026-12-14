cmake_minimum_required(VERSION 3.22)
project(OpenSurroundView LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(OSV_BUILD_AVM "Build the headless four-camera AVM replay and capture tool" OFF)
option(OSV_AVM_DEMO "Include synthetic input in the AVM tool" ON)
option(OSV_BUILD_AVM_CORE "Build the reusable four-camera AVM core library" ON)
option(OSV_BUILD_AVM_SERVICE "Build the standalone AVM algorithm service" OFF)
option(OSV_BUILD_AVM_BENCHMARK "Build the headless AVM replay benchmark" OFF)
option(OSV_BUILD_AVM_TOOLS "Build the AVM map exporter and vehicle profile tools" OFF)
option(OSV_BUILD_CALIBRATION "Build the offline fisheye calibration solver (Ceres)" OFF)
include(CTest)
option(OSV_BUILD_ISAAC_VALIDATION "Build the bowl and UV exporter for Isaac Sim comparisons" OFF)
option(OSV_BUILD_ISAAC_BRIDGE "Build the Isaac Sim HIL sensor sender" OFF)
option(OSV_BUILD_COCKPIT "Build the Flutter cockpit runtime and scene compiler" OFF)
set(OSV_PREPACKED_SCENE "" CACHE FILEPATH "Use a compatible scene.bin without Qt or Assimp")

include(cmake/AvmHardware.cmake)
if(OSV_BUILD_COCKPIT)
    include(cmake/CockpitModel.cmake)
endif()

find_package(glm CONFIG REQUIRED)

if(OSV_BUILD_COCKPIT OR OSV_BUILD_AVM OR OSV_BUILD_AVM_BENCHMARK OR OSV_BUILD_AVM_SERVICE OR
   OSV_BUILD_AVM_TOOLS OR OSV_BUILD_ISAAC_VALIDATION OR OSV_BUILD_CALIBRATION OR
   OSV_BUILD_ISAAC_BRIDGE)
    set(OSV_NEEDS_AVM_ADAPTERS ON)
endif()

if(OSV_BUILD_AVM_CORE OR OSV_BUILD_ASCEND OR OSV_NEEDS_AVM_ADAPTERS)
    add_subdirectory(src/core)
endif()

if(OSV_BUILD_ASCEND)
    add_subdirectory(src/backends/ascend)
endif()

if(OSV_NEEDS_AVM_ADAPTERS)
    add_subdirectory(src/adapters/avm)
endif()

if(OSV_BUILD_COCKPIT OR OSV_BUILD_AVM_SERVICE OR OSV_BUILD_ISAAC_BRIDGE OR OSV_BUILD_AVM_BENCHMARK)
    add_subdirectory(src/adapters/transport)
endif()

if(OSV_BUILD_COCKPIT)
    if(NOT OSV_PREPACKED_SCENE)
        add_subdirectory(src/rendering/mesh)
    endif()
    add_subdirectory(src/runtime)
endif()

if(OSV_BUILD_AVM_SERVICE)
    add_subdirectory(src/app/avm_service)
endif()

if(OSV_BUILD_ISAAC_BRIDGE)
    add_subdirectory(simulation/isaac/bridge)
endif()

if(OSV_BUILD_AVM_BENCHMARK OR OSV_BUILD_AVM_TOOLS OR OSV_BUILD_ISAAC_VALIDATION OR OSV_BUILD_CALIBRATION)
    add_subdirectory(tools/avm)
endif()

if(OSV_BUILD_AVM)
    if(OSV_AVM_DEMO OR BUILD_TESTING)
        add_subdirectory(demos/synthetic)
    endif()
    add_subdirectory(src/platform/sdl)
    add_subdirectory(src/app/avm)
endif()
