add_library(marker STATIC)

target_sources(marker PRIVATE
    findcircle.cu
    findcircle_arc.cpp
    findcircle_fit.cpp
    markermatcher.cpp
    stereocalibration.cpp
    stereotriangulation.cpp
    templatematch.cu
    findcircle.h
    findcircle_internal.h
    markermatcher.h
    reconstruct.h
    templatematch.h
)

target_include_directories(marker
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(marker
    PRIVATE
        $<$<COMPILE_LANGUAGE:CXX>:/utf-8>
        # findcircle.cu 包含用于解释算法流程的中文注释。NVCC 会先调用
        # MSVC 预处理；显式指定 UTF-8，避免系统代码页把注释字节误解析
        # 成源代码并产生级联语法错误。
        $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=/utf-8>
)

# 添加 CUDA 头文件路径
target_include_directories(marker PRIVATE
    "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.4/include"
)

target_link_libraries(marker PRIVATE
    CUDA::cudart
    CUDA::cublas
)
