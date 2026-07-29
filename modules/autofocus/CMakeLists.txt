#包装成autofocus模块
add_library(autofocus STATIC
)
#源文件
target_sources(autofocus PRIVATE
    autoroi.cpp
    afcore.cpp
)
#头文件
target_sources(autofocus PRIVATE
    autoroi.h
    afcore.h
)
target_include_directories(autofocus
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)
