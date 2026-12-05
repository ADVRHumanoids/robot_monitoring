#include "pathribbongeometry.h"

#include <QVector2D>
#include <QVector3D>

PathRibbonGeometry::PathRibbonGeometry()
{
}

void PathRibbonGeometry::setPath(const NavPath &msg)
{
    m_xyz = msg.xyz();
    m_stamp = msg.stamp();
    rebuild();
}

void PathRibbonGeometry::clearPath()
{
    m_xyz.clear();
    rebuild();
}

void PathRibbonGeometry::setWidth(float w)
{
    m_width = w;
    emit widthChanged();
    rebuild();
}

void PathRibbonGeometry::setZOffset(float z)
{
    m_zOffset = z;
    emit zOffsetChanged();
    rebuild();
}

void PathRibbonGeometry::rebuild()
{
    clear();

    const qsizetype n = m_xyz.size() / 3;

    auto pt = [&](qsizetype i)
    {
        return QVector3D(m_xyz[3 * i], m_xyz[3 * i + 1], m_xyz[3 * i + 2] + m_zOffset);
    };

    if(n < 2)
    {
        update();
        emit dataChanged();
        return;
    }

    // triangle strip: left and right edge vertices, position + normal
    QByteArray vbuf;
    vbuf.resize(n * 2 * 6 * sizeof(float));
    auto *v = reinterpret_cast<float *>(vbuf.data());

    QVector3D bmin(1e9f, 1e9f, 1e9f), bmax(-1e9f, -1e9f, -1e9f);
    QVector2D lastDir(1, 0);

    for(qsizetype i = 0; i < n; i++)
    {
        QVector3D p = pt(i);
        QVector3D a = pt(std::max<qsizetype>(i - 1, 0));
        QVector3D b = pt(std::min<qsizetype>(i + 1, n - 1));
        QVector2D dir(b.x() - a.x(), b.y() - a.y());
        if(dir.length() > 1e-6f)
        {
            lastDir = dir.normalized();
        }
        QVector3D side(-lastDir.y() * m_width / 2, lastDir.x() * m_width / 2, 0);

        for(const QVector3D &q : {p + side, p - side})
        {
            *v++ = q.x(); *v++ = q.y(); *v++ = q.z();
            *v++ = 0; *v++ = 0; *v++ = 1;
            bmin = QVector3D(std::min(bmin.x(), q.x()), std::min(bmin.y(), q.y()), std::min(bmin.z(), q.z()));
            bmax = QVector3D(std::max(bmax.x(), q.x()), std::max(bmax.y(), q.y()), std::max(bmax.z(), q.z()));
        }
    }

    setStride(6 * sizeof(float));
    setPrimitiveType(QQuick3DGeometry::PrimitiveType::TriangleStrip);
    addAttribute(QQuick3DGeometry::Attribute::PositionSemantic, 0,
                 QQuick3DGeometry::Attribute::F32Type);
    addAttribute(QQuick3DGeometry::Attribute::NormalSemantic, 3 * sizeof(float),
                 QQuick3DGeometry::Attribute::F32Type);
    setVertexData(vbuf);
    setBounds(bmin, bmax);

    update();
    emit dataChanged();
}
