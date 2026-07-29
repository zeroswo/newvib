# =====================================================
# Application (vibration)
# =====================================================

add_executable(vibration
    main.cpp
)

# vibration 是最终程序
# 它只关心“我用哪些模块”
target_link_libraries(vibration
    PRIVATE
        Qt5::Widgets      # QApplication 在这里
        ui                # MainWindow 在这里

        # 业务模块（以后加）
        camera
        lens
        serial
        autofocus
        marker_tracking
)
