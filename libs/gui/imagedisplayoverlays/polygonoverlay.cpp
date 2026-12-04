#include "polygonoverlay.h"

namespace StereoVisionApp {

PolygonOverlay::PolygonOverlay(QWidget *parent) : QImageDisplay::Overlay(parent) {

}

void PolygonOverlay::setPointSet(QVector<QPointF> const& set) {

    if (_pointsSet == set) {
        return;
    }
    _pointsSet = set;
    requestFullRepainting();
}
void PolygonOverlay::replaceLastPoint(QPointF const& pt) {
    if (_pointsSet.isEmpty()) {
        appendPoint(pt);
        return;
    }
    QPointF& target = _pointsSet.last();
    if (target == pt) {
        return;
    }
    target = pt;
    requestFullRepainting();
}
void PolygonOverlay::appendPoint(QPointF const& pt) {
    _pointsSet.append(pt);
    requestFullRepainting();
}
void PolygonOverlay::removeLastPoint() {
    if (_pointsSet.isEmpty()) {
        return;
    }
    _pointsSet.removeLast();
    requestFullRepainting();
}

void PolygonOverlay::setColor(const QColor &newColor) {

    if (_color == newColor) {
        return;
    }

    _color = newColor;
    requestFullRepainting();

}

void PolygonOverlay::setLineWidth(float newWidth) {

    if (_lineWidth == newWidth) {
        return;
    }

    _lineWidth = newWidth;
    requestFullRepainting();
}

void PolygonOverlay::setClosed(bool isClosed) {

    if (_closed == isClosed) {
        return;
    }

    _closed = isClosed;
    requestFullRepainting();

}

void PolygonOverlay::paintItemImpl(QPainter* painter) const {

    if (_pointsSet.isEmpty() or _pointsSet.size() == 1) {
        return;
    }

    drawLines(painter, QPolygonF(_pointsSet), _color, _lineWidth);
    if (_closed) {
        drawLine(painter, QLineF(_pointsSet.first(), _pointsSet.last()), _color, _lineWidth);
    }

}

} // namespace StereoVisionApp
