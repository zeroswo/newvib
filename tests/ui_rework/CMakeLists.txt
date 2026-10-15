cmake_minimum_required(VERSION 3.20)
project(ui_rework_smoke LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
find_package(Qt5 5.15 REQUIRED COMPONENTS Widgets Charts SerialPort)
find_package(CUDAToolkit 12.4 REQUIRED)
set(WORKSTATION_BUILD_DIR "" CACHE PATH "Directory containing the built workstation module libraries")
set(OPENCV_ROOT "D:/opencv/install" CACHE PATH "OpenCV installation")
get_filename_component(WORKSTATION_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
add_executable(ui_rework_smoke
    smoke.cpp
    camera_stub.cpp
    ${WORKSTATION_ROOT}/modules/camera/src/cameracontroller.h
)
target_compile_options(ui_rework_smoke PRIVATE /utf-8)
target_include_directories(ui_rework_smoke PRIVATE
    ${WORKSTATION_ROOT}/modules/ui
    ${WORKSTATION_ROOT}/modules/workflow
    ${WORKSTATION_ROOT}/modules/marker
    ${WORKSTATION_ROOT}/modules/autoimaging
    ${WORKSTATION_ROOT}/modules/camera/src
    ${OPENCV_ROOT}/include
)
target_compile_definitions(ui_rework_smoke PRIVATE WORKSTATION_ROOT="${WORKSTATION_ROOT}")
target_link_libraries(ui_rework_smoke PRIVATE
    ${WORKSTATION_BUILD_DIR}/modules/ui/ui.lib
    ${WORKSTATION_BUILD_DIR}/modules/workflow/workflow.lib
    ${WORKSTATION_BUILD_DIR}/modules/autoimaging/autoimaging.lib
    ${WORKSTATION_BUILD_DIR}/modules/serial/serial.lib
    ${WORKSTATION_BUILD_DIR}/modules/lens/lens.lib
    ${WORKSTATION_BUILD_DIR}/modules/marker/marker.lib
    ${WORKSTATION_ROOT}/modules/lens/vendor/SLABHIDtoSMBus.lib
    ${OPENCV_ROOT}/x64/vc17/lib/opencv_world4100d.lib
    Qt5::Widgets Qt5::Charts Qt5::SerialPort CUDA::cudart CUDA::cublas
)
