#lens 模块：做成库 target
add_library(lens STATIC
)
#源文件
target_sources(lens PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/vendor/UsbCtrl.c
    ${CMAKE_CURRENT_SOURCE_DIR}/vendor/LensCtrl.c
    ${CMAKE_CURRENT_SOURCE_DIR}/len.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/lenscontroller.cpp
)
# 自动生成的 moc 文件也会包含 lenscontroller.h，因此 UTF-8 必须应用到整个 target。
target_compile_options(lens
    PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
)
#头文件
target_sources(lens PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/len.h
    ${CMAKE_CURRENT_SOURCE_DIR}/lenscontroller.h
)
#头文件外部声明
target_include_directories(lens
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/vendor
        ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(lens
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/vendor/SLABHIDtoSMBus.lib
    PUBLIC
        Qt5::Core
)
