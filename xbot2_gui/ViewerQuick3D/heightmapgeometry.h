#ifndef HEIGHTMAPGEOMETRY_H
#define HEIGHTMAPGEOMETRY_H

#include <QElapsedTimer>
#include <QQuick3DGeometry>
#include <QtQml/qqmlregistration.h>

#include "nav_viz.qpb.h"

/**
 * Surface mesh of a NavGridMap (meters, z up), one vertex per cell with data,
 * colored by height. Cells without data leave holes.
 */
class HeightMapGeometry : public QQuick3DGeometry
{
    Q_OBJECT
    QML_ELEMENT

    // color range (m); with autoColorRange, follows the data's 2nd–98th percentiles
    Q_PROPERTY(float colorMin READ colorMin WRITE setColorMin NOTIFY colorRangeChanged)
    Q_PROPERTY(float colorMax READ colorMax WRITE setColorMax NOTIFY colorRangeChanged)
    Q_PROPERTY(bool autoColorRange READ autoColorRange WRITE setAutoColorRange NOTIFY colorRangeChanged)

    Q_PROPERTY(int validCells READ validCells NOTIFY dataChanged)
    Q_PROPERTY(double stamp READ stamp NOTIFY dataChanged)

public:

    HeightMapGeometry();

    Q_INVOKABLE void setGridMap(const NavGridMap& msg);

    Q_INVOKABLE void clearMap();

    float colorMin() const { return m_colorMin; }
    float colorMax() const { return m_colorMax; }
    bool autoColorRange() const { return m_autoColorRange; }
    void setColorMin(float v);
    void setColorMax(float v);
    void setAutoColorRange(bool v);

    int validCells() const { return m_validCells; }
    double stamp() const { return m_stamp; }

signals:

    void colorRangeChanged();
    void dataChanged();

private:

    void rebuild();

    // latest map, decoded
    int m_nx = 0, m_ny = 0;
    float m_res = 0, m_x0 = 0, m_y0 = 0;
    QList<float> m_z;  // NaN = no data
    QString m_frame;

    float m_colorMin = -0.5f;
    float m_colorMax = 0.5f;
    bool m_autoColorRange = true;
    float m_targetColorMin = 0;
    float m_targetColorMax = 0;
    QElapsedTimer m_colorRangeTimer;

    int m_validCells = 0;
    double m_stamp = 0;
};

#endif // HEIGHTMAPGEOMETRY_H
