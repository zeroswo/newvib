cmake_minimum_required(VERSION 3.20)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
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
    find_package(CUDAToolkit 12.4 REQUIRED)
endif()
# =====================================================
# Qt
# =====================================================
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(Qt5 REQUIRED COMPONENTS Widgets Xml OpenGL Core Gui Charts SerialPort Concurrent)
find_package(OpenGL REQUIRED)

# =====================================================
# OpenCV
# =====================================================
set(OpenCV_INCLUDE_DIR "D:/opencv/install/include")
set(OpenCV_LIB_DIR     "D:/opencv/install/x64/vc17/lib")
set(OpenCV_BIN_DIR     "D:/opencv/install/x64/vc17/bin")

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
# 模块
# =====================================================
add_subdirectory(modules/camera)
add_subdirectory(modules/lens)
add_subdirectory(modules/serial)
add_subdirectory(modules/autoimaging)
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
        ${OPENGL_LIBRARIES}
        CUDA::cudart
        CUDA::cufft
        CUDA::cublas
    )
endif()

# Place the desktop runtime next to the executable so Explorer launches with
# the same libraries as VS Code. CUDA and Galaxy use their installed runtimes.
if(WIN32)
    add_custom_command(TARGET vibration POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:Qt5::Core>"
            "$<TARGET_FILE:Qt5::Gui>"
            "$<TARGET_FILE:Qt5::Widgets>"
            "$<TARGET_FILE:Qt5::Charts>"
            "$<TARGET_FILE:Qt5::SerialPort>"
            "${OpenCV_BIN_DIR}/opencv_world4100$<$<CONFIG:Debug>:d>.dll"
            "${CMAKE_CURRENT_SOURCE_DIR}/modules/lens/vendor/SLABHIDDevice.dll"
            "${CMAKE_CURRENT_SOURCE_DIR}/modules/lens/vendor/SLABHIDtoSMBus.dll"
            "$<TARGET_FILE_DIR:vibration>"
        COMMAND ${CMAKE_COMMAND} -E make_directory
            "$<TARGET_FILE_DIR:vibration>/platforms" "$<TARGET_FILE_DIR:vibration>/imageformats"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:Qt5::QWindowsIntegrationPlugin>" "$<TARGET_FILE_DIR:vibration>/platforms"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:Qt5::QJpegPlugin>" "$<TARGET_FILE:Qt5::QTiffPlugin>"
            "$<TARGET_FILE_DIR:vibration>/imageformats"
        VERBATIM
    )
endif()
