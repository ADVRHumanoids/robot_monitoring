import QtQuick
import QtQuick.Controls

import Main

// Base velocity tracking (server: nav_viz.py, stream 'base_velocity'):
// per axis, a bar with the measured velocity and a marker on the commanded one,
// the two values, and the RMS tracking error over the last few seconds.
// Subscribed while its parent is visible; shown only while odometry is received.
Column {

    id: root

    property ClientEndpoint client

    // full scale of the bars: vx, vy (m/s), wz (rad/s)
    property var limits: [0.8, 0.4, 1.0]

    property string stream: 'base_velocity'

    // s, window of the RMS error
    property real rmsWindow: 5.0

    // s: a command older than this is shown as missing (and not used for the RMS error)
    property real cmdTimeout: 1.0

    // s: hidden when the odometry (or the stream) is older than this
    property real measTimeout: 1.0

    // RMS error only while some command component exceeds this
    property real activeThreshold: 0.02

    readonly property bool active: parent !== null && parent.visible &&
                                   client !== null && client.isConnected

    visible: _hasOdom

    spacing: 0

    // private
    readonly property var _names: ['vx', 'vy', 'wz']
    property var _cmd: [0, 0, 0]
    property var _meas: [0, 0, 0]
    property bool _cmdValid: false
    property bool _hasOdom: false
    property var _rms: [NaN, NaN, NaN]
    property var _hist: []   // [t, err_vx, err_vy, err_wz] while a command is active
    property bool _subscribed: false

    function _sync() {
        if(!client) {
            return
        }
        // after a disconnection the server has forgotten us: subscribe again
        let have = client.isConnected && _subscribed
        if(active && !have) {
            client.sendTextMessage(JSON.stringify({'type': 'nav_viz_subscribe', 'streams': [stream]}))
        }
        else if(!active && have) {
            client.sendTextMessage(JSON.stringify({'type': 'nav_viz_unsubscribe', 'streams': [stream]}))
        }
        _subscribed = active
        if(!active) {
            _hist = []
            _rms = [NaN, NaN, NaN]
            _hasOdom = false
        }
    }

    onActiveChanged: _sync()
    Component.onCompleted: _sync()
    Component.onDestruction: {
        if(client && client.isConnected && _subscribed) {
            client.sendTextMessage(JSON.stringify({'type': 'nav_viz_unsubscribe', 'streams': [stream]}))
        }
    }

    function _onVelocity(msg) {
        if(msg.name !== stream || msg.meas.length < 3) {
            return
        }

        _hasOdom = msg.measAge < measTimeout
        staleTimer.restart()

        let cmd = [msg.cmd[0], msg.cmd[1], msg.cmd[2]]
        let meas = [msg.meas[0], msg.meas[1], msg.meas[2]]
        let cmdValid = msg.cmdAge >= 0 && msg.cmdAge < cmdTimeout

        // RMS error over the window, on the samples with an active command
        let t = Date.now() / 1000.0
        let hist = _hist.filter(h => h[0] > t - rmsWindow)
        if(_hasOdom && cmdValid && cmd.some(c => Math.abs(c) > activeThreshold)) {
            hist.push([t, meas[0] - cmd[0], meas[1] - cmd[1], meas[2] - cmd[2]])
        }
        let rms = [NaN, NaN, NaN]
        if(hist.length > 0) {
            for(let i = 0; i < 3; i++) {
                rms[i] = Math.sqrt(hist.reduce((s, h) => s + h[i + 1] * h[i + 1], 0) / hist.length)
            }
        }

        _hist = hist
        _rms = rms
        _cmd = cmd
        _meas = meas
        _cmdValid = cmdValid
    }

    Connections {
        target: root.client
        enabled: root.active
        function onNavVelocityReceived(msg) {
            root._onVelocity(msg)
        }
    }

    // no message for a while (server, stream or odometry gone): hide
    Timer {
        id: staleTimer
        interval: root.measTimeout * 1000
        onTriggered: root._hasOdom = false
    }

    // same layout as the panel's other sections: gap, small title, content
    Item {
        width: parent.width
        height: 6
    }

    Label {
        text: ' velocity tracking'
        font.pointSize: 10
    }

    Column {

        width: parent.width
        topPadding: 2
        spacing: 6

        Repeater {

            model: 3

            delegate: Column {

                id: axis

                required property int index
                readonly property real lim: Math.max(1e-3, root.limits[index])
                readonly property real meas: root._meas[index]
                readonly property real cmd: root._cmd[index]

                width: parent.width
                spacing: 2

                Label {
                    width: parent.width
                    font.pointSize: 9
                    elide: Text.ElideRight
                    text: `${root._names[axis.index]} ${axis.meas.toFixed(2)}/` +
                          `${root._cmdValid ? axis.cmd.toFixed(2) : '–'}` +
                          ` rms ${isNaN(root._rms[axis.index]) ? '–' : root._rms[axis.index].toFixed(2)}`
                }

                // track, with 2 px above and below for the command marker
                Item {

                    width: parent.width
                    height: 14

                    Rectangle {

                        id: track

                        anchors.verticalCenter: parent.verticalCenter
                        width: parent.width
                        height: 10
                        radius: 2
                        color: Qt.rgba(0, 0, 0, 0.35)

                        function xOf(v) {
                            let u = Math.max(-1, Math.min(1, v / axis.lim))
                            return (u + 1) / 2 * width
                        }

                        // measured: bar from zero
                        Rectangle {
                            readonly property real x0: track.xOf(0)
                            readonly property real x1: track.xOf(axis.meas)
                            x: Math.min(x0, x1)
                            width: Math.max(2, Math.abs(x1 - x0))
                            height: parent.height
                            radius: 2
                            color: '#a0a4a8'
                        }

                        // zero
                        Rectangle {
                            x: track.xOf(0) - width / 2
                            width: 1
                            height: parent.height
                            color: Qt.rgba(1, 1, 1, 0.5)
                        }

                        // command
                        Rectangle {
                            visible: root._cmdValid
                            x: track.xOf(axis.cmd) - width / 2
                            anchors.verticalCenter: parent.verticalCenter
                            width: 3
                            height: parent.height + 4
                            color: 'white'
                            border.color: 'black'
                            border.width: 1
                        }
                    }
                }
            }
        }
    }
}
