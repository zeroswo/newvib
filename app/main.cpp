#include "mainwindow.h"

#include <QApplication>
#include <QFont>
#include <QStyleFactory>

int main(int argc, char *argv[])
{
    QApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
    QApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);
    QGuiApplication::setHighDpiScaleFactorRoundingPolicy(Qt::HighDpiScaleFactorRoundingPolicy::PassThrough);
    QApplication a(argc, argv);
    QCoreApplication::setOrganizationName("VisualInspection");
    QCoreApplication::setApplicationName("VibrationWorkstation");
    a.setStyle(QStyleFactory::create("Fusion"));
    a.setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 12));
    a.setStyleSheet(QStringLiteral(
        "QWidget { color: #243447; }"
        "QMainWindow, QStackedWidget, QWidget#pageSurface { background: #f3f6fa; }"
        "QLabel#pageTitle { font-size: 26px; font-weight: 600; color: #132b45; }"
        "QLabel#sectionTitle { font-size: 18px; font-weight: 600; }"
        "QLabel#resultSummary { padding: 14px; background: #e6f0fc; border: 1px solid #c4daf4; border-radius: 6px; }"
        "QGroupBox { background: #ffffff; border: 1px solid #dbe3ed; border-radius: 6px; margin-top: 16px; padding: 14px 8px 8px; font-weight: 600; }"
        "QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top left; left: 12px; padding: 0 5px; }"
        "QPushButton { min-height: 26px; padding: 5px 12px; background: #ffffff; border: 1px solid #c3cfdd; border-radius: 4px; }"
        "QPushButton:hover { background: #edf4fe; border-color: #3b82cf; }"
        "QPushButton:disabled { color: #8793a3; background: #f0f3f7; border-color: #dce3eb; }"
        "QPushButton#primaryButton { background: #2169b8; color: white; border-color: #2169b8; }"
        "QPushButton#primaryButton:disabled { background: #cad5e2; color: #6d7d90; }"
        "QPushButton:focus, QLineEdit:focus, QComboBox:focus, QAbstractSpinBox:focus { border: 2px solid #2169b8; }"
        "QLineEdit, QComboBox, QAbstractSpinBox { min-height: 28px; background: #ffffff; border: 1px solid #c3cfdd; border-radius: 4px; padding: 2px 5px; }"
        "QTabWidget::pane { border: 1px solid #dbe3ed; background: #ffffff; border-radius: 4px; }"
        "QTabBar::tab { padding: 9px 14px; background: #e8edf4; border-bottom: 2px solid transparent; }"
        "QTabBar::tab:selected { background: #ffffff; color: #2169b8; border-bottom: 2px solid #2169b8; }"
        "QToolBox::tab { padding: 8px; background: #edf2f8; border-radius: 4px; text-align: left; }"
        "QToolBox::tab:selected { color: #2169b8; font-weight: 600; }"
        "QTableWidget, QListWidget, QTextEdit, QPlainTextEdit { background: #ffffff; border: 1px solid #dbe3ed; selection-background-color: #d9eaff; selection-color: #143c68; }"
        "QHeaderView::section { background: #edf2f8; border: 0; padding: 7px; }"
        "QSplitter::handle { background: #dde5ef; }"
    ));
    MainWindow w;
    w.show();
    return a.exec();
}
