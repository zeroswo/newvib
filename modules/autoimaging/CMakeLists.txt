# =====================================================
# Auto-imaging algorithm module
# =====================================================

add_library(autoimaging STATIC
    autoimaging.h
    autoimaging.cpp
)

target_include_directories(autoimaging
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${OpenCV_INCLUDE_DIR}
)

target_link_libraries(autoimaging
    PRIVATE
        $<$<CONFIG:Debug>:${OpenCV_LIB_DEBUG}>
        $<$<NOT:$<CONFIG:Debug>>:${OpenCV_LIB_RELEASE}>
)

target_compile_options(autoimaging
    PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
)
