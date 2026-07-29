# camera 模块：做成库 target
add_library(camera STATIC
)

# 1) 模块源码
target_sources(camera PRIVATE
    src/cam.cpp
    src/cameracontroller.cpp
    #src/camapp.cpp
    #待定应用文件
    Common/GXBitmap.cpp
    #Common/FileVersion.cpp
    #Common/Fps.cpp
    #这两个会涉及其他文件，文件不全
)

# 如果你想在 IDE 里也看到头文件（非必须）
target_sources(camera PRIVATE
    src/cam.h
    src/cameracontroller.h
    #src/camapp.h
    #待定应用文件
    Common/GXBitmap.h
    Common/threadpool.h
    #Common/FileVersion.h
    #Common/Fps.h
)

# 新控制器源文件使用 UTF-8；旧 Galaxy 示例源码仍保留原编码，避免整目标切换编码。
set_source_files_properties(src/cameracontroller.cpp PROPERTIES
    COMPILE_OPTIONS "$<$<CXX_COMPILER_ID:MSVC>:/utf-8;/wd4828>"
)


# 头文件目录
target_include_directories(camera
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/inc
        ${CMAKE_CURRENT_SOURCE_DIR}/Common
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# 链接相机所需的库文件（如 GxIAPICPPEx.lib）
target_link_libraries(camera
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/x64/GxIAPICPPEx.lib
    PUBLIC
        Qt5::Core
        Qt5::Gui
        Qt5::Widgets#主要是GXBitmap用
)
