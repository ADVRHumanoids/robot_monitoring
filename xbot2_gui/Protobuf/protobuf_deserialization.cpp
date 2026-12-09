#include "protobuf_deserialization.h"

#include <QtEndian>
#include <limits>

namespace {

bool decodeGridMap(NavGridMap &map)
{
    using Encoding = NavGridMap::Encoding;
    const auto encoding = map.encoding();
    if(encoding == Encoding::RAW_U16) return true;
    if(encoding != Encoding::ZLIB_U16 && encoding != Encoding::ZLIB_U8
                                       && encoding != Encoding::RAW_U8) return false;

    const quint64 cells = quint64(map.nx()) * map.ny();
    const bool eightBit = encoding != Encoding::ZLIB_U16;
    const quint64 bytesPerCell = eightBit ? 1 : 2;
    if(cells == 0 || cells > quint64(std::numeric_limits<qsizetype>::max()) / 2
                 || cells > std::numeric_limits<quint32>::max() / bytesPerCell)
    {
        return false;
    }

    const auto expected = quint32(cells * bytesPerCell);
    QByteArray decoded = map.z();
    if(encoding != Encoding::RAW_U8)
    {
        // This older grid-map format compresses the height bytes inside the protobuf.
        QByteArray packed(sizeof(expected), Qt::Uninitialized);
        qToBigEndian(expected, packed.data());
        packed.append(decoded);
        decoded = qUncompress(packed);
    }
    if(decoded.size() != expected) return false;

    if(eightBit)
    {
        QByteArray expanded(qsizetype(cells) * 2, Qt::Uninitialized);
        for(qsizetype i = 0; i < decoded.size(); ++i)
        {
            const uchar q = uchar(decoded.at(i));
            qToLittleEndian<quint16>(q == 0xFF ? 0xFFFF : q, expanded.data() + 2 * i);
        }
        decoded = std::move(expanded);
    }

    map.setZ(std::move(decoded));
    map.setEncoding(Encoding::RAW_U16);
    return true;
}

}

void ProtobufDeserializationWorker::processBinaryMessage(const QByteArray &msg)
{
    QByteArray payload = msg;
    if(!msg.isEmpty() && msg.front() == '\0')
    {
        // The zero tag precedes a four-byte big-endian length and a standard zlib stream.
        if(msg.size() <= 1 + qsizetype(sizeof(quint32)))
        {
            qWarning("truncated compressed protobuf frame");
            return;
        }

        const auto *packed = reinterpret_cast<const uchar *>(msg.constData() + 1);
        const auto expected = qFromBigEndian<quint32>(packed);
        payload = qUncompress(packed, msg.size() - 1);
        if(payload.size() != expected || payload.isEmpty())
        {
            qWarning("unable to decompress protobuf frame");
            return;
        }
    }

    if (!_msg.deserialize(&_serializer, payload))
    {
        qWarning().nospace() << "unable to deserialize datagram ("
                             << qToUnderlying(_serializer.lastError()) << ")"
                             << _serializer.lastErrorString();
        return;
    }

    _counters.all++;
    _bytes_recv.all += msg.size();

    if (_msg.hasJointstate())
    {
        _counters.js++;
        _bytes_recv.js += msg.size();
        emit jointStateReceived(_msg.jointstate());
    }
    else if (_msg.hasText())
    {
        _counters.text++;
        _bytes_recv.text += msg.size();
        emit textMessageReceived(_msg.text().text());
    }
    else if(_msg.hasProcessOutput())
    {
        _counters.proc++;
        _bytes_recv.proc += msg.size();
        emit processOutputReceived(_msg.processOutput());
    }
    else if(_msg.hasTheoraPacket())
    {
        _counters.video++;
        _bytes_recv.video += msg.size();
        emit theoraPacketReceived(_msg.theoraPacket());
    }
    else if(_msg.hasMpegTsDatagram())
    {
        _counters.video++;
        _bytes_recv.video += msg.size();
        emit mpegTsDatagramReceived(_msg.mpegTsDatagram());
    }
    else if(_msg.hasPointCloud())
    {
        _counters.pointcloud++;
        _bytes_recv.pointcloud += msg.size();
        emit pointCloudReceived(_msg.pointCloud());
    }
    else if(_msg.hasNavGridMap())
    {
        _counters.nav++;
        _bytes_recv.nav += msg.size();
        auto map = _msg.navGridMap();
        if(decodeGridMap(map))
        {
            emit navGridMapReceived(map);
        }
        else
        {
            qWarning("unable to decode navigation grid map");
        }
    }
    else if(_msg.hasNavPath())
    {
        _counters.nav++;
        _bytes_recv.nav += msg.size();
        emit navPathReceived(_msg.navPath());
    }
    else if(_msg.hasNavPose())
    {
        _counters.nav++;
        _bytes_recv.nav += msg.size();
        emit navPoseReceived(_msg.navPose());
    }
    else if(_msg.hasNavVelocity())
    {
        _counters.nav++;
        _bytes_recv.nav += msg.size();
        emit navVelocityReceived(_msg.navVelocity());
    }
    else
    {
        qWarning("empty protobuf msg received");
    }

    emit countersUpdated(_counters);
    emit bytesRecvUpdated(_bytes_recv);
}

ProtobufDeserialization::ProtobufDeserialization(QObject *parent)
{
    auto worker = new ProtobufDeserializationWorker;

    connect(this,
            &ProtobufDeserialization::processBinaryMessage,
            worker,
            &ProtobufDeserializationWorker::processBinaryMessage);

    connect(worker,
            &ProtobufDeserializationWorker::textMessageReceived,
            this,
            &ProtobufDeserialization::textMessageReceived);

    connect(worker,
            &ProtobufDeserializationWorker::jointStateReceived,
            this,
            &ProtobufDeserialization::jointStateReceived);

    connect(worker,
            &ProtobufDeserializationWorker::processOutputReceived,
            this,
            &ProtobufDeserialization::processOutputReceived);

    connect(worker,
            &ProtobufDeserializationWorker::theoraPacketReceived,
            this,
            &ProtobufDeserialization::theoraPacketReceived);

    connect(worker,
            &ProtobufDeserializationWorker::mpegTsDatagramReceived,
            this,
            &ProtobufDeserialization::mpegTsDatagramReceived);

    connect(worker,
            &ProtobufDeserializationWorker::pointCloudReceived,
            this,
            &ProtobufDeserialization::pointCloudReceived);

    connect(worker,
            &ProtobufDeserializationWorker::navGridMapReceived,
            this,
            &ProtobufDeserialization::navGridMapReceived);

    connect(worker,
            &ProtobufDeserializationWorker::navPathReceived,
            this,
            &ProtobufDeserialization::navPathReceived);

    connect(worker,
            &ProtobufDeserializationWorker::navPoseReceived,
            this,
            &ProtobufDeserialization::navPoseReceived);

    connect(worker,
            &ProtobufDeserializationWorker::navVelocityReceived,
            this,
            &ProtobufDeserialization::navVelocityReceived);

    connect(worker,
            &ProtobufDeserializationWorker::bytesRecvUpdated,
            this,
            [this](Counters br)
            {
                _bytes_recv = br;
                emit recvBytesChanged();
            });

    connect(worker,
            &ProtobufDeserializationWorker::countersUpdated,
            this,
            [this](Counters br)
            {
                _num_msg = br;
                emit numMsgChanged();
            });

#ifndef __EMSCRIPTEN__
    worker->moveToThread(&_thread);
#if QT_VERSION >= QT_VERSION_CHECK(6, 9, 0)
    _thread.setServiceLevel(QThread::QualityOfService::Eco);
#endif

    _thread.start(QThread::Priority::LowPriority);
#endif

}

ProtobufDeserialization::~ProtobufDeserialization()
{
#ifndef __EMSCRIPTEN__
    _thread.quit();
    _thread.wait();
#endif
}

Counters ProtobufDeserialization::recvBytes() const
{
    return _bytes_recv;
}

Counters ProtobufDeserialization::numMsg() const
{
    return _num_msg;
}
