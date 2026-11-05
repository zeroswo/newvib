# =====================================================
# UI module (Qt Widgets)
# =====================================================

# ui 是一个库，不是可执行程序
add_library(ui STATIC
    algorithmparameterpanel.h
    algorithmparameterpanel.cpp
    imagingoptimizationpage.h
    imagingoptimizationpage.cpp
    optimizationfields.inc
    mainwindow.h
    mainwindow.cpp
    offlinepage.h
    offlinepage.cpp
    onlinepage.h
    onlinepage.cpp
    developerpage.h
    developerpage.cpp
    imagingoptimizationwidget.h
    imagingoptimizationwidget.cpp
    imagingoptimizationworker.h
    imagingoptimizationworker.cpp
    roiimageview.h
    roiimageview.cpp
)

# Qt 的 automoc / autouic / autorcc
# 你已经在主 CMake 里打开了，这里不用再写
# set(CMAKE_AUTOMOC ON)
# set(CMAKE_AUTOUIC ON)
# set(CMAKE_AUTORCC ON)

# 头文件可被 app / 其他模块 include
target_include_directories(ui
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(ui
    PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
)

# 链接 Qt和moudules
target_link_libraries(ui
    PRIVATE
        Qt5::Widgets
        Qt5::Charts
        Qt5::Concurrent
        workflow
        autoimaging
        camera
        lens
        marker
)
