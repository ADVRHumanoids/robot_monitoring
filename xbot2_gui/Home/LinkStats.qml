import QtQuick

import Main

// Link and server figures shown by the Home page, sampled every 2 s.
// Replaces the timers that lived in ServerStatusCard and StatisticsCard.
QtObject {

    property ClientEndpoint client

    // link
    readonly property real pingMs: client ? client.srvRtt : 0
    readonly property real rxKbps: client ? client.rxKbps : 0
    property real rxUdpKbps: 0
    property real txKbps: 0
    property real txUdpKbps: 0
    property real telemetryHz: 0
    property real droppedHz: 0

    // server, averaged over the samples received in the last period
    property real cpuTotal: 0
    property real cpuMain: 0
    property real memMB: 0
    property string serverVersion: ''

    // one row per stream: {name, msgPerSec, kbps, share, totalMsgs, totalKb}
    property ListModel streams: ListModel {}

    signal updated()

    //
    id: root

    property int _txBytes: 0
    property int _rxBytesUdp: 0
    property int _txBytesUdp: 0
    property int _tmNum: 0
    property int _tmDroppedNum: 0
    property var _srvSum: ({cpu_usage_main: 0, cpu_usage_total: 0, memory_usage_MB: 0})
    property int _srvCount: 0
    property var _lastMsgs: ({})
    property var _lastBytes: ({})

    function _delta(now, before) {
        // counters are 32 bit and can wrap during a long session
        return Math.max(0, (now - before) >>> 0)
    }

    function _sample() {

        const sec = timer.interval / 1000

        txKbps = _delta(client.bytesSent, _txBytes) * 8 / timer.interval
        _txBytes = client.bytesSent

        rxUdpKbps = _delta(client.bytesRecvUdp, _rxBytesUdp) * 8 / timer.interval
        _rxBytesUdp = client.bytesRecvUdp

        txUdpKbps = _delta(client.bytesSentUdp, _txBytesUdp) * 8 / timer.interval
        _txBytesUdp = client.bytesSentUdp

        telemetryHz = _delta(client.jsMsgRecv, _tmNum) / sec
        _tmNum = client.jsMsgRecv

        droppedHz = _delta(client.jsDropped, _tmDroppedNum) / sec
        _tmDroppedNum = client.jsDropped

        if(_srvCount > 0) {
            cpuMain = _srvSum.cpu_usage_main / _srvCount
            cpuTotal = _srvSum.cpu_usage_total / _srvCount
            memMB = _srvSum.memory_usage_MB / _srvCount
        }
        _srvSum = {cpu_usage_main: 0, cpu_usage_total: 0, memory_usage_MB: 0}
        _srvCount = 0

        _sampleStreams(sec)

        // still consumed by the plot tab as numeric fields
        client.handleMessage({
            type: 'internal_1',
            rxKbps: rxKbps,
            txKbps: txKbps,
            rxKbpsUdp: rxUdpKbps,
            txKbpsUdp: txUdpKbps,
            jointStatesHz: telemetryHz,
            jointStatesDroppedHz: droppedHz
        })

        updated()
    }

    function _sampleStreams(sec) {

        const bytes = client.bytesRecvCounters
        const msgs = client.numMsgCounters
        const names = Object.keys(bytes).filter(k => k !== 'all')

        let rows = []
        let totalKbps = 0
        for(const name of names) {
            const m = msgs[name] ?? 0
            const b = bytes[name] ?? 0
            const row = {
                name: name,
                msgPerSec: name in _lastMsgs ? _delta(m, _lastMsgs[name]) / sec : 0,
                kbps: name in _lastBytes ? _delta(b, _lastBytes[name]) * 8 / 1000 / sec : 0,
                totalMsgs: m,
                totalKb: b * 8 / 1000,
                share: 0
            }
            totalKbps += row.kbps
            rows.push(row)
            _lastMsgs[name] = m
            _lastBytes[name] = b
        }
        for(let r of rows) r.share = totalKbps > 0 ? r.kbps / totalKbps : 0

        // busiest first, so the table reads as "where the bandwidth goes"
        rows.sort((a, b) => b.kbps - a.kbps || a.name.localeCompare(b.name))

        // update in place to keep delegates alive
        for(let i = 0; i < rows.length; i++) {
            if(i < streams.count) streams.set(i, rows[i])
            else streams.append(rows[i])
        }
        if(streams.count > rows.length) streams.remove(rows.length, streams.count - rows.length)
    }

    function _reset() {
        _txBytes = client.bytesSent
        _rxBytesUdp = client.bytesRecvUdp
        _txBytesUdp = client.bytesSentUdp
        _tmNum = client.jsMsgRecv
        _tmDroppedNum = client.jsDropped
        _lastMsgs = {}
        _lastBytes = {}
        rxUdpKbps = 0; txKbps = 0; txUdpKbps = 0; telemetryHz = 0; droppedHz = 0
        streams.clear()
    }

    property Timer timer: Timer {
        interval: 2000
        repeat: true
        running: root.client !== null && root.client.isConnected
        onRunningChanged: if(running) root._reset()
        onTriggered: root._sample()
    }

    property Connections _clientConn: Connections {
        target: root.client

        function onIsConnectedChanged() {
            if(!root.client.isConnected) {
                root.serverVersion = ''
                return
            }
            root.client.doRequestAsync('GET', '/version', '')
            .then((res) => { root.serverVersion = res.version })
            .catch((err) => {})
        }

        function onObjectReceived(obj) {
            if(obj.type !== 'server_stats') return
            for(const k of Object.keys(root._srvSum)) {
                root._srvSum[k] += obj[k]
            }
            root._srvCount += 1
        }
    }

    Component.onCompleted: {
        if(client && client.isConnected) _clientConn.onIsConnectedChanged()
    }
}
