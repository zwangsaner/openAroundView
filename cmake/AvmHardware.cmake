option(OSV_BUILD_ASCEND "Enable the Ascend DVPP remap backend" OFF)
option(OSV_USE_MXVISION_OPENCV "Use the OpenCV world library bundled with Ascend mxVision" OFF)
# Optional GPU video support stays out of the algorithm core and board service.
if(OSV_BUILD_COCKPIT OR OSV_BUILD_ISAAC_BRIDGE OR OSV_BUILD_AVM_BENCHMARK)
    option(OSV_ENABLE_NVDEC "Use NVDEC and CUDA/OpenGL interoperability when available" ON)
    if(OSV_ENABLE_NVDEC)
        find_package(CUDAToolkit QUIET)
        if(TARGET CUDA::cuda_driver)
            add_library(osv_cuda_gl INTERFACE)
            target_link_libraries(osv_cuda_gl INTERFACE CUDA::cuda_driver)
            target_compile_definitions(osv_cuda_gl INTERFACE OSV_VIDEO_NVDEC)
        endif()
    endif()
endif()

if(NOT OSV_USE_MXVISION_OPENCV)
    return()
endif()

# The bundled OpenCV config points to the SDK build machine. Use the installed
# world library and its libstdc++ ABI consistently, including camera geometry.
set(MXVISION_OPENCV_ROOT "/usr/local/Ascend/mxVision/opensource" CACHE PATH "mxVision OpenCV prefix")
add_compile_definitions(_GLIBCXX_USE_CXX11_ABI=0)
find_path(MXVISION_CV_INCLUDE opencv2/core.hpp PATHS "${MXVISION_OPENCV_ROOT}/include/opencv4"
          NO_DEFAULT_PATH REQUIRED)
find_library(MXVISION_CV_WORLD opencv_world PATHS "${MXVISION_OPENCV_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)
add_library(opencv_world SHARED IMPORTED GLOBAL)
set_target_properties(opencv_world PROPERTIES
    IMPORTED_LOCATION "${MXVISION_CV_WORLD}"
    INTERFACE_INCLUDE_DIRECTORIES "${MXVISION_CV_INCLUDE}")
foreach(component core imgproc imgcodecs videoio)
    add_library(opencv_${component} ALIAS opencv_world)
endforeach()
