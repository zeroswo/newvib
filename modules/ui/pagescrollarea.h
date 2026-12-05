#ifndef PAGESCROLLAREA_H
#define PAGESCROLLAREA_H

#include <QScrollArea>
#include <QSplitter>
#include <QVBoxLayout>

// Use the scroll area's width, even if the old side-by-side layout is wider.
class PageScrollArea : public QScrollArea
{
public:
    explicit PageScrollArea(QWidget *page) : QScrollArea(page)
    {
        auto *outer = new QVBoxLayout(page);
        outer->setContentsMargins(0, 0, 0, 0);
        outer->addWidget(this);
        setWidgetResizable(true);
        setFrameShape(QFrame::NoFrame);
        auto *content = new QWidget;
        content->setObjectName("pageSurface");
        new QVBoxLayout(content);
        setWidget(content);
    }

    void setWorkspace(QSplitter *workspace, const QList<int> &compactHeights)
    {
        workspace_ = workspace;
        compactHeights_ = compactHeights;
        Q_ASSERT(compactHeights.size() == workspace->count());
        for (int i = 0; i < workspace->count(); ++i)
            wideMinimums_.append(workspace->widget(i)->minimumHeight());
        workspace->setChildrenCollapsible(false);
        updateOrientation();
    }

protected:
    void resizeEvent(QResizeEvent *event) override
    {
        updateOrientation();
        QScrollArea::resizeEvent(event);
    }

private:
    void updateOrientation()
    {
        if (!workspace_) return;
        const bool compact = width() < 1600;
        const auto direction = compact ? Qt::Vertical : Qt::Horizontal;
        if (workspace_->orientation() == direction) return;
        if (compact) wideSizes_ = workspace_->sizes();
        workspace_->setOrientation(direction);
        QList<int> sizes = compact ? compactHeights_ : wideSizes_;
        for (int i = 0; i < workspace_->count(); ++i) {
            auto *pane = workspace_->widget(i);
            pane->setMinimumHeight(compact ? compactHeights_.at(i) : wideMinimums_.at(i));
            if (compact && sizes.at(i) == 0)
                sizes[i] = pane->minimumSizeHint().height();
        }
        workspace_->setSizes(sizes);
    }

    QSplitter *workspace_ = nullptr;
    QList<int> compactHeights_, wideMinimums_, wideSizes_;
};

#endif
