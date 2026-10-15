#include "mainwindow.h"

#include "developerpage.h"
#include "imagingoptimizationpage.h"
#include "algorithmparameterpanel.h"
#include "offlinepage.h"
#include "onlinepage.h"

#include <QApplication>
#include <array>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScreen>
#include <QStackedWidget>
#include <QStatusBar>
#include <QVBoxLayout>

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
{
    // 构造函数里只做一件事：调用 buildUi() 把整个主界面搭起来。
    buildUi();
}

void MainWindow::buildUi()
{
    setWindowTitle("电站智能巡检视觉测振系统");

    // 防止窗口被缩得太小，导致按钮、图片区和结果表互相挤压。
    setMinimumSize(1180, 720);

    // 针对 2560x1440 屏幕给一个更大的默认窗口尺寸。
    const QScreen *screen = QApplication::primaryScreen();
    const QRect availableGeometry = screen ? screen->availableGeometry() : QRect(0, 0, 1600, 900);
    if (availableGeometry.width() >= 2400 && availableGeometry.height() >= 1300) {
        resize(2100, 1180);
    } else {
        resize(qMin(1600, availableGeometry.width()), qMin(940, availableGeometry.height()));
    }

    auto *root = new QWidget(this);

    // 主窗口最外层是水平布局：左侧导航栏 + 右侧页面区。
    auto *rootLayout = new QHBoxLayout(root);
    rootLayout->setContentsMargins(0, 0, 0, 0);
    rootLayout->setSpacing(0);

    rootLayout->addWidget(createNavigationPanel());

    // QStackedWidget 是多页面容器，同一时间只显示一个页面。
    pages_ = new QStackedWidget(root);
    auto* offline = new OfflinePage(pages_);
    pages_->addWidget(offline);
    pages_->addWidget(new OnlinePage(pages_));
    pages_->addWidget(new ImagingOptimizationPage(pages_));
    auto* developer = new DeveloperPage(pages_);
    pages_->addWidget(developer);
    auto* offlineParameters = offline->findChild<AlgorithmParameterPanel*>();
    auto* developerParameters = developer->findChild<AlgorithmParameterPanel*>();
    auto* optimizationParameters = pages_->widget(2)->findChild<AlgorithmParameterPanel*>();
    const std::array<AlgorithmParameterPanel*, 3> panels{{offlineParameters, developerParameters, optimizationParameters}};
    for (auto* source : panels) {
        connect(source, &AlgorithmParameterPanel::settingsApplied, this, [source, panels] {
            for (auto* target : panels) if (target != source) target->synchronizeSettings(source->settings());
        });
    }
    rootLayout->addWidget(pages_, 1);

    setCentralWidget(root);
    statusBar()->setStyleSheet("QStatusBar { min-height: 30px; font-size: 14px; color: #52606d; }");
    statusBar()->showMessage("就绪");

    switchPage(1);
}

QWidget *MainWindow::createNavigationPanel()
{
    auto *panel = new QFrame(this);
    panel->setObjectName("navigationPanel");
    panel->setFixedWidth(196);

    auto *layout = new QVBoxLayout(panel);
    layout->setContentsMargins(16, 24, 16, 20);
    layout->setSpacing(12);

    auto *title = new QLabel("电站智能巡检\n视觉测振系统", panel);
    title->setObjectName("appTitle");
    title->setWordWrap(true);
    layout->addWidget(title);

    auto *subtitle = new QLabel("工业视觉测量工作站", panel);
    subtitle->setObjectName("appSubtitle");
    layout->addWidget(subtitle);
    layout->addSpacing(28);

    offlineButton_ = createNavigationButton("离线测量");
    onlineButton_ = createNavigationButton("在线测量");
    optimizationButton_ = createNavigationButton("成像优化模块");
    developerButton_ = createNavigationButton("开发者测试");

    layout->addWidget(onlineButton_);
    layout->addWidget(optimizationButton_);
    layout->addWidget(offlineButton_);
    layout->addWidget(developerButton_);
    layout->addStretch();

    connect(offlineButton_, &QPushButton::clicked, this, [this]() { switchPage(0); });
    connect(onlineButton_, &QPushButton::clicked, this, [this]() { switchPage(1); });
    connect(optimizationButton_, &QPushButton::clicked, this, [this]() { switchPage(2); });
    connect(developerButton_, &QPushButton::clicked, this, [this]() { switchPage(3); });

    panel->setStyleSheet(
        "#navigationPanel { background: #1f2933; }"
        "#appTitle { color: #f8fafc; font-size: 21px; font-weight: 600; line-height: 1.35; }"
        "#appSubtitle { color: #b8c2cc; font-size: 15px; }"
        "QPushButton {"
        "  min-height: 48px;"
        "  padding: 10px 14px;"
        "  border: none;"
        "  border-radius: 4px;"
        "  color: #d9e2ec;"
        "  background: transparent;"
        "  text-align: left;"
        "  font-size: 17px;"
        "}"
        "QPushButton:hover { background: #334e68; }"
        "QPushButton:checked { background: #2f80ed; color: white; }");

    return panel;
}

QPushButton *MainWindow::createNavigationButton(const QString &text)
{
    auto *button = new QPushButton(text, this);
    button->setCheckable(true);
    button->setCursor(Qt::PointingHandCursor);
    return button;
}

void MainWindow::switchPage(int index)
{
    if (!pages_ || index < 0 || index >= pages_->count()) {
        return;
    }

    pages_->setCurrentIndex(index);

    offlineButton_->setChecked(index == 0);
    onlineButton_->setChecked(index == 1);
    optimizationButton_->setChecked(index == 2);
    developerButton_->setChecked(index == 3);

    switch (index) {
    case 0:
        statusBar()->showMessage("离线测量：请选择包含 L/R 子目录的左右图数据目录");
        break;
    case 1:
        statusBar()->showMessage("在线测量：选择一台或两台设备并配置独立参数");
        break;
    case 2:
        statusBar()->showMessage("成像优化模块：独立配置相机与镜头，执行粗 AE、AF 和细 AE");
        break;
    case 3:
        statusBar()->showMessage("开发者测试：相机、镜头、检测与重建功能调试入口");
        break;
    default:
        statusBar()->showMessage("就绪");
        break;
    }
}
