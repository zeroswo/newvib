#ifndef ROIIMAGEVIEW_H
#define ROIIMAGEVIEW_H

#include <QPixmap>
#include <QPoint>
#include <QRect>
#include <QString>
#include <QWidget>

class QResizeEvent;

class RoiImageView : public QWidget
{
    Q_OBJECT

public:
    explicit RoiImageView(QWidget *parent = nullptr);

    void setImage(const QPixmap &pixmap);
    // 在线预览每帧调用这个接口：只替换图像，不清除用户正在使用的 ROI。
    void updateImagePreservingSelection(const QPixmap &pixmap);
    void setSelectedImageRoi(const QRect &roi);
    QRect selectedImageRoi() const;
    void setSelectionEnabled(bool enabled);
    bool isSelectionEnabled() const;
    void setPlaceholderText(const QString &text);

signals:
    void roiSelected(const QRect &roi);

protected:
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private:
    QRect imageDrawRect() const;
    QPoint widgetPointToImagePoint(const QPoint &point) const;
    QRect widgetRectToImageRect(const QRect &rect) const;
    QRect imageRectToWidgetRect(const QRect &rect) const;

    QPixmap pixmap_;
    QRect selectedImageRoi_;
    QRect dragOriginalImageRoi_;
    QRect selectionWidgetRect_;
    QPoint dragStart_;
    bool dragging_ = false;
    bool selectionEnabled_ = true;
    QString placeholderText_ = QStringLiteral("未加载图片");
};

#endif // ROIIMAGEVIEW_H
