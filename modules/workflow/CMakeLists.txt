# =====================================================
# Workflow module
# =====================================================

add_library(workflow STATIC
    algorithmsettings.h
    offlineworkflow.h
    offlineworkflow.cpp
    onlineworkflow.h
    onlineworkflow.cpp
)

target_include_directories(workflow
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(workflow
    PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
)

target_link_libraries(workflow
    PUBLIC
        Qt5::Core
        Qt5::Gui
        marker
    PRIVATE
        camera
        lens
        serial
)
