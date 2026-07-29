#include "roiimageview.h"

#include <QMouseEvent>
#include <QPainter>
#include <QPen>
#include <QResizeEvent>
#include <QtMath>

RoiImageView::RoiImageView(QWidget *parent)
    : QWidget(parent)
{
    // 这个控件就是“图片画板”。
    // 最小尺寸只是防止它被布局压得太小，导致用户没法拖框。
    setMinimumSize(400, 300);

    // 打开鼠标追踪后，控件更积极地接收鼠标移动事件。
    // 拖 ROI 时主要靠按下后的 move 事件，这里开启是为了后续扩展光标提示。
    setMouseTracking(true);
}

void RoiImageView::setImage(const QPixmap &pixmap)
{
    // 外部传进来一张新图时，旧 ROI 必须清空。
    // 否则用户切换图片后，旧红框还留在新图上，会造成误解。
    pixmap_ = pixmap;
    selectedImageRoi_ = QRect();
    dragOriginalImageRoi_ = QRect();
    selectionWidgetRect_ = QRect();
    dragging_ = false;
    update();
}

void RoiImageView::updateImagePreservingSelection(const QPixmap &pixmap)
{
    const QSize previousSize = pixmap_.size();
    pixmap_ = pixmap;

    if (pixmap_.isNull()) {
        selectedImageRoi_ = QRect();
        dragOriginalImageRoi_ = QRect();
        selectionWidgetRect_ = QRect();
        dragging_ = false;
    } else if (dragging_ && previousSize != pixmap_.size()) {
        // 拖框期间图像分辨率改变后，旧控件坐标已无法可靠映射，宁可取消本次选择。
        selectedImageRoi_ = dragOriginalImageRoi_.intersected(
            QRect(QPoint(0, 0), pixmap_.size()));
        selectionWidgetRect_ = imageRectToWidgetRect(selectedImageRoi_);
        dragOriginalImageRoi_ = QRect();
        dragging_ = false;
    } else if (!dragging_ && selectedImageRoi_.isValid()) {
        const QRect imageBounds(QPoint(0, 0), pixmap_.size());
        selectedImageRoi_ = selectedImageRoi_.intersected(imageBounds);
        selectionWidgetRect_ = imageRectToWidgetRect(selectedImageRoi_);
    }
    update();
}

void RoiImageView::setSelectedImageRoi(const QRect &roi)
{
    // 外部传进来的是“原始图片坐标 ROI”。
    // 这里把它保存下来，并换算成控件里的红框位置，方便切换左右图后还能看到之前选过的 ROI。
    selectedImageRoi_ = roi.normalized();
    dragOriginalImageRoi_ = QRect();
    if (!pixmap_.isNull() && selectedImageRoi_.isValid()) {
        selectedImageRoi_ = selectedImageRoi_.intersected(
            QRect(QPoint(0, 0), pixmap_.size()));
    }
    selectionWidgetRect_ = imageRectToWidgetRect(selectedImageRoi_);
    dragging_ = false;
    update();
}

QRect RoiImageView::selectedImageRoi() const
{
    // 返回的是“原始图片坐标系”里的 ROI，不是屏幕上红框的坐标。
    return selectedImageRoi_;
}

void RoiImageView::setSelectionEnabled(bool enabled)
{
    selectionEnabled_ = enabled;
    if (!selectionEnabled_) {
        if (dragging_) {
            selectedImageRoi_ = dragOriginalImageRoi_;
            dragOriginalImageRoi_ = QRect();
        }
        dragging_ = false;
        selectionWidgetRect_ = imageRectToWidgetRect(selectedImageRoi_);
    }
    setCursor(selectionEnabled_ ? Qt::CrossCursor : Qt::ArrowCursor);
    update();
}

bool RoiImageView::isSelectionEnabled() const
{
    return selectionEnabled_;
}

void RoiImageView::setPlaceholderText(const QString &text)
{
    placeholderText_ = text;
    update();
}

void RoiImageView::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event)

    QPainter painter(this);
    painter.fillRect(rect(), QColor("#eef2f7"));

    if (pixmap_.isNull()) {
        painter.setPen(QColor("#52606d"));
        painter.drawText(rect(), Qt::AlignCenter, placeholderText_);
        return;
    }

    // drawRect 是图片在控件里真正画出来的位置。
    // 因为图片保持比例显示，所以它不一定等于整个控件 rect()。
    const QRect drawRect = imageDrawRect();
    painter.drawPixmap(drawRect, pixmap_);

    // selectionWidgetRect_ 是用户在控件坐标系里拖出来的红框。
    // 它只负责显示；真正给算法用的是 selectedImageRoi_。
    if (!selectionWidgetRect_.isNull()) {
        QPen pen(QColor("#e11d48"));
        pen.setWidth(2);
        painter.setPen(pen);
        painter.setBrush(QColor(225, 29, 72, 35));
        painter.drawRect(selectionWidgetRect_);
    }
}

void RoiImageView::mousePressEvent(QMouseEvent *event)
{
    // 只有图片存在，并且用户按下鼠标左键，才开始框选。
    if (!selectionEnabled_ || pixmap_.isNull() || event->button() != Qt::LeftButton) {
        return;
    }

    const QRect drawRect = imageDrawRect();
    if (!drawRect.contains(event->pos())) {
        return;
    }

    dragging_ = true;
    dragStart_ = event->pos();
    selectionWidgetRect_ = QRect(dragStart_, dragStart_);
    dragOriginalImageRoi_ = selectedImageRoi_;
    selectedImageRoi_ = QRect();
    update();
}

void RoiImageView::mouseMoveEvent(QMouseEvent *event)
{
    if (!dragging_) {
        return;
    }

    const QRect drawRect = imageDrawRect();

    // 用户可能拖到图片外面。
    // qBound 把鼠标位置夹在图片显示区域内，避免 ROI 超出图片。
    const QPoint currentPoint(
        qBound(drawRect.left(), event->pos().x(), drawRect.right()),
        qBound(drawRect.top(), event->pos().y(), drawRect.bottom())
    );

    selectionWidgetRect_ = QRect(dragStart_, currentPoint).normalized();
    update();
}

void RoiImageView::mouseReleaseEvent(QMouseEvent *event)
{
    if (!dragging_ || event->button() != Qt::LeftButton) {
        return;
    }

    dragging_ = false;

    // 太小的框通常是误点击，不当作有效 ROI。
    if (selectionWidgetRect_.width() < 4 || selectionWidgetRect_.height() < 4) {
        // 误点击不应悄悄改变 0/1/2 ROI 算法分支；恢复拖动前的有效选区。
        selectedImageRoi_ = dragOriginalImageRoi_;
        dragOriginalImageRoi_ = QRect();
        selectionWidgetRect_ = imageRectToWidgetRect(selectedImageRoi_);
        update();
        return;
    }

    selectedImageRoi_ = widgetRectToImageRect(selectionWidgetRect_);
    dragOriginalImageRoi_ = QRect();
    update();

    if (selectedImageRoi_.isValid()) {
        emit roiSelected(selectedImageRoi_);
    }
}

void RoiImageView::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    // ROI 保存的是原图坐标；控件大小变化后只重算显示红框，不改变算法输入。
    if (!dragging_) {
        selectionWidgetRect_ = imageRectToWidgetRect(selectedImageRoi_);
    }
}

QRect RoiImageView::imageDrawRect() const
{
    if (pixmap_.isNull()) {
        return QRect();
    }

    // scaledSize 是图片保持原比例后，在当前控件里能占据的最大尺寸。
    QSize scaledSize = pixmap_.size();
    scaledSize.scale(size(), Qt::KeepAspectRatio);

    // 图片居中显示，所以要算左上角偏移。
    const int x = (width() - scaledSize.width()) / 2;
    const int y = (height() - scaledSize.height()) / 2;

    return QRect(QPoint(x, y), scaledSize);
}

QPoint RoiImageView::widgetPointToImagePoint(const QPoint &point) const
{
    const QRect drawRect = imageDrawRect();
    if (pixmap_.isNull() || drawRect.isEmpty()) {
        return QPoint();
    }

    // 先把控件坐标限制在图片显示区域里。
    const int clampedX = qBound(drawRect.left(), point.x(), drawRect.right());
    const int clampedY = qBound(drawRect.top(), point.y(), drawRect.bottom());

    // 再算这个点处于显示图片的百分之几位置。
    const double xRatio = double(clampedX - drawRect.left()) / double(drawRect.width());
    const double yRatio = double(clampedY - drawRect.top()) / double(drawRect.height());

    // 最后把百分比映射回原始图片尺寸。
    const int imageX = qRound(xRatio * pixmap_.width());
    const int imageY = qRound(yRatio * pixmap_.height());

    return QPoint(
        qBound(0, imageX, pixmap_.width() - 1),
        qBound(0, imageY, pixmap_.height() - 1)
    );
}

QRect RoiImageView::widgetRectToImageRect(const QRect &rect) const
{
    if (pixmap_.isNull() || rect.isEmpty()) {
        return QRect();
    }

    const QPoint topLeft = widgetPointToImagePoint(rect.topLeft());
    const QPoint bottomRight = widgetPointToImagePoint(rect.bottomRight());

    return QRect(topLeft, bottomRight).normalized();
}

QRect RoiImageView::imageRectToWidgetRect(const QRect &rect) const
{
    if (pixmap_.isNull() || rect.isEmpty()) {
        return QRect();
    }

    const QRect drawRect = imageDrawRect();
    if (drawRect.isEmpty()) {
        return QRect();
    }

    // 原始图片坐标 -> 控件显示坐标。
    // 图片在界面中通常被缩放显示，所以要乘以缩放比例，再加上显示区域左上角偏移。
    const double xScale = double(drawRect.width()) / double(pixmap_.width());
    const double yScale = double(drawRect.height()) / double(pixmap_.height());

    const QPoint topLeft(
        drawRect.left() + qRound(rect.left() * xScale),
        drawRect.top() + qRound(rect.top() * yScale)
    );
    const QPoint bottomRight(
        drawRect.left() + qRound(rect.right() * xScale),
        drawRect.top() + qRound(rect.bottom() * yScale)
    );

    return QRect(topLeft, bottomRight).normalized();
}
