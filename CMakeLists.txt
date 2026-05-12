cmake_minimum_required(VERSION 3.16)
project(nifti_raytracer CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Disable unnecessary libigl modules
set(LIBIGL_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(LIBIGL_BUILD_TUTORIALS OFF CACHE BOOL "" FORCE)
set(LIBIGL_USE_STATIC_LIBRARY ON CACHE BOOL "" FORCE)
set(LIBIGL_OPENGL OFF CACHE BOOL "" FORCE)
set(LIBIGL_GLFW OFF CACHE BOOL "" FORCE)
set(LIBIGL_IMGUI OFF CACHE BOOL "" FORCE)
set(LIBIGL_EMBREE OFF CACHE BOOL "" FORCE)
set(LIBIGL_STB ON CACHE BOOL "" FORCE)
set(LIBIGL_PREDICATES OFF CACHE BOOL "" FORCE)
set(LIBIGL_SPECTRA OFF CACHE BOOL "" FORCE)
set(LIBIGL_XML OFF CACHE BOOL "" FORCE)
set(LIBIGL_COPYLEFT_CORE OFF CACHE BOOL "" FORCE)
set(LIBIGL_COPYLEFT_CGAL OFF CACHE BOOL "" FORCE)
set(LIBIGL_COPYLEFT_COMISO OFF CACHE BOOL "" FORCE)
set(LIBIGL_COPYLEFT_TETGEN OFF CACHE BOOL "" FORCE)
set(LIBIGL_RESTRICTED_MATLAB OFF CACHE BOOL "" FORCE)
set(LIBIGL_RESTRICTED_MOSEK OFF CACHE BOOL "" FORCE)
set(LIBIGL_RESTRICTED_TRIANGLE OFF CACHE BOOL "" FORCE)
set(LIBIGL_CYCODEBASE OFF CACHE BOOL "" FORCE)

# Add libigl
add_subdirectory(libigl)

# Find zlib
find_package(ZLIB REQUIRED)

# Add nifti library
add_library(nifti_lib STATIC
    nifti/nifti1_io.c
    nifti/znzlib.c
)
target_include_directories(nifti_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/nifti)
target_link_libraries(nifti_lib PUBLIC ZLIB::ZLIB)

# Main executable
add_executable(nifti_raytracer main.cpp)
target_link_libraries(nifti_raytracer PRIVATE igl::core igl::stb nifti_lib)
target_include_directories(nifti_raytracer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/nifti)