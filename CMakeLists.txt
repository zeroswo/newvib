cmake_minimum_required(VERSION 3.20)

# =====================================================
# Project
# =====================================================
add_definitions(-DUSECUDA)
set(USECUDA ON)

project(vibration VERSION 0.1.0 LANGUAGES C CXX CUDA)

# =====================================================
# CUDA
# =====================================================
if(USECUDA)
    set(CMAKE_CUDA_ARCHITECTURES 86)
    set(CUDAToolkit_ROOT "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.4")
    find_package(CUDAToolkit REQUIRED)
endif()

# =====================================================
# Qt
# =====================================================
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(Qt5 REQUIRED COMPONENTS Widgets Xml OpenGL Core Gui Charts SerialPort)
find_package(OpenGL REQUIRED)

# =====================================================
# OpenCV
# =====================================================
set(OpenCV_INCLUDE_DIR "D:/opencv_vs/install/include")
set(OpenCV_LIB_DIR     "D:/opencv_vs/install/x64/vc17/lib")
set(OpenCV_BIN_DIR     "D:/opencv_vs/install/x64/vc17/bin")

include_directories(${OpenCV_INCLUDE_DIR})

set(OpenCV_LIB_DEBUG   "${OpenCV_LIB_DIR}/opencv_world4100d.lib")
set(OpenCV_LIB_RELEASE "${OpenCV_LIB_DIR}/opencv_world4100.lib")

# =====================================================
# vcpkg
# =====================================================
include(D:/src/vcpkg/scripts/buildsystems/vcpkg.cmake)
include_directories("D:/src/vcpkg/installed/x64-windows/include")

# =====================================================
# PCL / Boost（vcpkg）
# =====================================================
find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})
find_package(Boost REQUIRED COMPONENTS thread)
include_directories(${Boost_INCLUDE_DIRS})
include_directories(${OPENGL_INCLUDE_DIR})
# =====================================================
# QGLViewer
# =====================================================
set(QGLViewer_LIBS_PATH D:/libQGLViewer-main/libQGLViewer-main/QGLViewer)
file(GLOB QGLViewer_LIBS   "${QGLViewer_LIBS_PATH}/QGLViewer2.lib")
file(GLOB QGLViewer_LIBS_D "${QGLViewer_LIBS_PATH}/QGLViewerd2.lib")
include_directories("D:/libQGLViewer-main/libQGLViewer-main")

# =====================================================
# 模块
# =====================================================
add_subdirectory(modules/camera)
add_subdirectory(modules/lens)
add_subdirectory(modules/serial)
add_subdirectory(modules/autofocus)
add_subdirectory(modules/marker)
add_subdirectory(modules/workflow)
add_subdirectory(modules/ui)

# =====================================================
# App
# =====================================================
add_executable(vibration
    app/main.cpp
)

target_link_libraries(vibration PRIVATE
    Qt5::Widgets
    Qt5::Xml
    Qt5::OpenGL
    Qt5::Charts

    camera
    lens
    autofocus
    marker
    ui
)

# =====================================================
# OpenCV / CUDA / PCL / Boost（保持你的 Debug/Release 逻辑）
# =====================================================
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_link_libraries(vibration PRIVATE
        ${OpenCV_LIB_DEBUG}
        ${PCL_LIBRARIES}
        Boost::thread
        ${QGLViewer_LIBS_D}
        ${OPENGL_LIBRARIES}
        CUDA::cudart
        CUDA::cufft
        CUDA::cublas
    )
else()
    target_link_libraries(vibration PRIVATE
        ${OpenCV_LIB_RELEASE}
        ${PCL_LIBRARIES}
        Boost::thread
        ${QGLViewer_LIBS}
        ${OPENGL_LIBRARIES}
        CUDA::cudart
        CUDA::cufft
        CUDA::cublas
    )
endif()
