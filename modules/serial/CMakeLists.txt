add_library(serial STATIC
    gimbalcontroller.h
    gimbalcontroller.cpp
    synchronizercontroller.h
    synchronizercontroller.cpp
)

target_include_directories(serial
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(serial
    PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
)

# 两个控制器的公开头文件包含 QSerialPort，因此 SerialPort 作为 PUBLIC 依赖导出。
target_link_libraries(serial
    PUBLIC
        Qt5::Core
        Qt5::SerialPort
)
