#ifndef PATHRIBBONGEOMETRY_H
#define PATHRIBBONGEOMETRY_H

#include <QQuick3DGeometry>
#include <QtQml/qqmlregistration.h>

#include "nav_viz.qpb.h"

/**
 * Flat ribbon (in the xy plane, meters, z up) along a NavPath polyline:
 * visible at any zoom, unlike 1 px line primitives.
 */
class PathRibbonGeometry : public QQuick3DGeometry
{
    Q_OBJECT
    QML_ELEMENT

    Q_PROPERTY(float width READ width WRITE setWidth NOTIFY widthChanged)
    Q_PROPERTY(float zOffset READ zOffset WRITE setZOffset NOTIFY zOffsetChanged)
    Q_PROPERTY(int pointCount READ pointCount NOTIFY dataChanged)
    Q_PROPERTY(double stamp READ stamp NOTIFY dataChanged)

public:

    PathRibbonGeometry();

    Q_INVOKABLE void setPath(const NavPath& msg);

    Q_INVOKABLE void clearPath();

    float width() const { return m_width; }
    void setWidth(float w);

    float zOffset() const { return m_zOffset; }
    void setZOffset(float z);

    int pointCount() const { return int(m_xyz.size() / 3); }
    double stamp() const { return m_stamp; }

signals:

    void widthChanged();
    void zOffsetChanged();
    void dataChanged();

private:

    void rebuild();

    QList<float> m_xyz;
    float m_width = 0.06f;
    float m_zOffset = 0.05f;
    double m_stamp = 0;
};

#endif // PATHRIBBONGEOMETRY_H
