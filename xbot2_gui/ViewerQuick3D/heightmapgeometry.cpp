#include "heightmapgeometry.h"

#include <QVector3D>
#include <QtEndian>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {

constexpr quint16 NO_DATA = 0xFFFF;

// blue -> cyan -> green -> yellow -> red
QVector3D heightColor(float t)
{
    static const QVector3D stops[] = {
        {0.15f, 0.25f, 0.85f},
        {0.10f, 0.75f, 0.90f},
        {0.20f, 0.80f, 0.30f},
        {0.95f, 0.85f, 0.15f},
        {0.90f, 0.20f, 0.15f},
    };
    constexpr int n = sizeof(stops) / sizeof(stops[0]);
    t = std::clamp(t, 0.0f, 1.0f) * (n - 1);
    int i = std::min(int(t), n - 2);
    float a = t - i;
    return stops[i] * (1 - a) + stops[i + 1] * a;
}

struct Vertex
{
    float pos[3];
    float normal[3];
    float color[4];
};

}

HeightMapGeometry::HeightMapGeometry()
{
}

void HeightMapGeometry::setGridMap(const NavGridMap &msg)
{
    const int nx = int(msg.nx());
    const int ny = int(msg.ny());
    const QByteArray z = msg.z();

    if(nx <= 0 || ny <= 0 || z.size() != qsizetype(nx) * ny * 2)
    {
        qWarning() << "HeightMapGeometry: invalid grid map" << nx << "x" << ny
                   << "with" << z.size() << "bytes";
        return;
    }

    m_nx = nx;
    m_ny = ny;
    m_res = msg.resolution();
    m_x0 = msg.x0();
    m_y0 = msg.y0();
    m_stamp = msg.stamp();
    if(m_frame != msg.frame())
    {
        m_frame = msg.frame();
        m_colorRangeTimer.invalidate();
    }

    const float zmin = msg.zMin();
    const float zscale = msg.zScale();
    const auto *q = reinterpret_cast<const uchar *>(z.constData());

    m_z.resize(qsizetype(nx) * ny);
    for(qsizetype i = 0; i < m_z.size(); i++)
    {
        quint16 qi = qFromLittleEndian<quint16>(q + 2 * i);
        m_z[i] = qi == NO_DATA ? std::numeric_limits<float>::quiet_NaN() : zmin + qi * zscale;
    }

    rebuild();
}

void HeightMapGeometry::clearMap()
{
    m_nx = m_ny = 0;
    m_z.clear();
    m_colorRangeTimer.invalidate();
    rebuild();
}

void HeightMapGeometry::setColorMin(float v)
{
    m_colorMin = v;
    m_colorRangeTimer.invalidate();
    emit colorRangeChanged();
    if(!m_autoColorRange) rebuild();
}

void HeightMapGeometry::setColorMax(float v)
{
    m_colorMax = v;
    m_colorRangeTimer.invalidate();
    emit colorRangeChanged();
    if(!m_autoColorRange) rebuild();
}

void HeightMapGeometry::setAutoColorRange(bool v)
{
    if(m_autoColorRange == v) return;
    m_autoColorRange = v;
    m_colorRangeTimer.invalidate();
    emit colorRangeChanged();
    rebuild();
}

void HeightMapGeometry::rebuild()
{
    clear();

    const int nx = m_nx, ny = m_ny;
    auto at = [&](int ix, int iy) { return m_z[qsizetype(iy) * nx + ix]; };

    // color range
    QList<float> valid;
    valid.reserve(m_z.size());
    for(float v : std::as_const(m_z))
    {
        if(std::isfinite(v)) valid.push_back(v);
    }

    m_validCells = int(valid.size());

    if(valid.isEmpty())
    {
        update();
        emit dataChanged();
        return;
    }

    if(m_autoColorRange)
    {
        auto lo = valid.begin() + qsizetype(0.02 * (valid.size() - 1));
        auto hi = valid.begin() + qsizetype(0.98 * (valid.size() - 1));
        std::nth_element(valid.begin(), lo, valid.end());
        float vlo = *lo;
        std::nth_element(valid.begin(), hi, valid.end());
        float vhi = *hi;
        // at least 0.3 m: on flat ground, cm of noise must not span the whole color scale
        constexpr float MIN_SPAN = 0.3f;
        if(vhi - vlo < MIN_SPAN)
        {
            float mid = (vhi + vlo) / 2;
            vlo = mid - MIN_SPAN / 2;
            vhi = mid + MIN_SPAN / 2;
        }
        constexpr float DEAD_BAND = 0.05f;  // m
        constexpr double TIME_CONSTANT = 3.0;  // s
        const bool initialized = m_colorRangeTimer.isValid();
        const float alpha = initialized
            ? float(-std::expm1(-m_colorRangeTimer.nsecsElapsed() * 1e-9 / TIME_CONSTANT))
            : 1.0f;
        m_colorRangeTimer.start();

        // Compare with the last accepted target so smoothing can finish inside the dead band.
        if(!initialized || std::abs(vlo - m_targetColorMin) >= DEAD_BAND
                        || std::abs(vhi - m_targetColorMax) >= DEAD_BAND)
        {
            m_targetColorMin = vlo;
            m_targetColorMax = vhi;
        }

        const float colorMin = std::lerp(m_colorMin, m_targetColorMin, alpha);
        const float colorMax = std::lerp(m_colorMax, m_targetColorMax, alpha);
        if(colorMin != m_colorMin || colorMax != m_colorMax)
        {
            m_colorMin = colorMin;
            m_colorMax = colorMax;
            emit colorRangeChanged();
        }
    }

    const float crange = std::max(m_colorMax - m_colorMin, 1e-3f);

    // vertices
    QList<qint32> vid(qsizetype(nx) * ny, -1);
    QByteArray vbuf;
    vbuf.resize(qsizetype(m_validCells) * sizeof(Vertex));
    auto *verts = reinterpret_cast<Vertex *>(vbuf.data());

    QVector3D bmin(1e9f, 1e9f, 1e9f), bmax(-1e9f, -1e9f, -1e9f);
    qint32 nv = 0;

    for(int iy = 0; iy < ny; iy++)
    {
        for(int ix = 0; ix < nx; ix++)
        {
            float z = at(ix, iy);
            if(!std::isfinite(z)) continue;

            // normal from central differences, where neighbors have data
            auto slope = [&](int ax, int ay, int bx, int by, float dist)
            {
                bool va = ax >= 0 && ay >= 0 && ax < nx && ay < ny && std::isfinite(at(ax, ay));
                bool vb = bx >= 0 && by >= 0 && bx < nx && by < ny && std::isfinite(at(bx, by));
                if(va && vb) return (at(bx, by) - at(ax, ay)) / (2 * dist);
                if(vb) return (at(bx, by) - z) / dist;
                if(va) return (z - at(ax, ay)) / dist;
                return 0.0f;
            };
            float dzdx = slope(ix - 1, iy, ix + 1, iy, m_res);
            float dzdy = slope(ix, iy - 1, ix, iy + 1, m_res);
            QVector3D n = QVector3D(-dzdx, -dzdy, 1).normalized();

            QVector3D p(m_x0 + ix * m_res, m_y0 + iy * m_res, z);
            QVector3D c = heightColor((z - m_colorMin) / crange);

            Vertex &v = verts[nv];
            v.pos[0] = p.x(); v.pos[1] = p.y(); v.pos[2] = p.z();
            v.normal[0] = n.x(); v.normal[1] = n.y(); v.normal[2] = n.z();
            v.color[0] = c.x(); v.color[1] = c.y(); v.color[2] = c.z(); v.color[3] = 1.0f;

            bmin = QVector3D(std::min(bmin.x(), p.x()), std::min(bmin.y(), p.y()), std::min(bmin.z(), p.z()));
            bmax = QVector3D(std::max(bmax.x(), p.x()), std::max(bmax.y(), p.y()), std::max(bmax.z(), p.z()));

            vid[qsizetype(iy) * nx + ix] = nv++;
        }
    }

    // triangles: two per cell quad with four valid corners, one with three
    QList<quint32> idx;
    idx.reserve(qsizetype(nx) * ny * 6);
    for(int iy = 0; iy + 1 < ny; iy++)
    {
        for(int ix = 0; ix + 1 < nx; ix++)
        {
            qint32 a = vid[qsizetype(iy) * nx + ix];
            qint32 b = vid[qsizetype(iy) * nx + ix + 1];
            qint32 c = vid[qsizetype(iy + 1) * nx + ix + 1];
            qint32 d = vid[qsizetype(iy + 1) * nx + ix];
            int nvalid = (a >= 0) + (b >= 0) + (c >= 0) + (d >= 0);
            if(nvalid == 4)
            {
                idx << a << b << c << a << c << d;
            }
            else if(nvalid == 3)
            {
                qint32 t[3];
                int k = 0;
                for(qint32 v : {a, b, c, d}) if(v >= 0) t[k++] = v;
                idx << t[0] << t[1] << t[2];
            }
        }
    }

    QByteArray ibuf(reinterpret_cast<const char *>(idx.constData()), idx.size() * sizeof(quint32));

    setStride(sizeof(Vertex));
    setPrimitiveType(QQuick3DGeometry::PrimitiveType::Triangles);
    addAttribute(QQuick3DGeometry::Attribute::PositionSemantic, offsetof(Vertex, pos),
                 QQuick3DGeometry::Attribute::F32Type);
    addAttribute(QQuick3DGeometry::Attribute::NormalSemantic, offsetof(Vertex, normal),
                 QQuick3DGeometry::Attribute::F32Type);
    addAttribute(QQuick3DGeometry::Attribute::ColorSemantic, offsetof(Vertex, color),
                 QQuick3DGeometry::Attribute::F32Type);
    addAttribute(QQuick3DGeometry::Attribute::IndexSemantic, 0,
                 QQuick3DGeometry::Attribute::U32Type);
    setVertexData(vbuf);
    setIndexData(ibuf);
    setBounds(bmin, bmax);

    update();
    emit dataChanged();
}
