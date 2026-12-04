#ifndef STEREOVISIONAPP_POLYGONOVERLAY_H
#define STEREOVISIONAPP_POLYGONOVERLAY_H

#include <StereoVision/QImageDisplayWidget/overlay.h>

#include <QObject>

namespace StereoVisionApp {

class PolygonOverlay : public QImageDisplay::Overlay
{
    Q_OBJECT
public:
    PolygonOverlay(QWidget *parent = nullptr);

    void setPointSet(QVector<QPointF> const& set);
    void replaceLastPoint(QPointF const& pt);
    void appendPoint(QPointF const& pt);
    void removeLastPoint();
    inline QVector<QPointF> getPointSet() const {
        return _pointsSet;
    }

    void setColor(const QColor &newColor);

    void setLineWidth(float newWidth);

    void setClosed(bool isClosed);

protected:

    inline void requestFullRepainting() {
        Q_EMIT repaintingRequested(QRect());
    }

    void paintItemImpl(QPainter* painter) const override;

    QVector<QPointF> _pointsSet;
    QColor _color;
    float _lineWidth;
    bool _closed;
};

} // namespace StereoVisionApp

#endif // STEREOVISIONAPP_POLYGONOVERLAY_H
