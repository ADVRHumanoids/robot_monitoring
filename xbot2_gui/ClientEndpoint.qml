import QtQuick
import QtWebSockets
import QtCore

import Common
import Network
import Protobuf

import "ClientEndpoint.js" as Client
import "sharedData.js" as SharedData

import xbot2_gui.msgs

Item
{

    // note: the appData object is exposed by main.cpp
    // if running from web it contains the server address

    // server hostname
    property string hostname

    // server port
    property int port: -1

    // force websocket (disable udp)
    property bool forceWebsocket: appData.wasm
    property bool udpZlibSupported: false

    // alias for the underlying websocket's active property
    property alias active: socket.active

    // deserialization worker
    property alias worker: workerLoader.item

    //
    property bool isConnected: false

    // bool flag to indicate if we managed to receive all the
    // info about the running system (urdf data, plugin names, etc)
    property bool isFinalized: false

    // triggered by this object after the server configuration
    // has been received and saved to SharedData (see /info)
    signal finalized()

    // triggered upon reception of a new joint state msg
    signal jointStateReceived(jointState js)

    // receiving joint states
    property bool robotConnected: false

    // triggered on socket error
    signal error(var msg)

    // triggered on socket successful connection
    signal connected(var msg)

    // triggerd upon reception of a proc msg
    signal processOutputReceived(processOutput msg)

    // triggerd upon reception of a plugin stat msg
    signal pluginStatMessageReceived(var msg)

    // image received
    signal jpegReceived(var msg)
    signal theoraPacketReceived(theoraPacket msg)
    signal mpegTsDatagramReceived(mpegTsDatagram msg)

    // pointcloud received
    signal pointCloudReceived(pointCloud msg)

    // navigation visualization (sent only after a nav_viz_subscribe request)
    signal navGridMapReceived(navGridMap msg)
    signal navPathReceived(navPath msg)
    signal navPoseReceived(navPose msg)
    signal navVelocityReceived(navVelocity msg)

    // generic message
    signal objectReceived(var msg)

    // connection state shown by the Home page
    // last reason the server could not be reached ('' after a successful connection)
    property string lastError: ''
    // number of failed attempts since the last successful connection or connectTo()
    property int retryAttempt: 0
    // true while the client keeps trying to reach the server
    readonly property bool retrying: retryConnect.running
    // set by stopRetrying(), cleared by connectTo() and resumeRetrying()
    property bool retryPaused: false
    // processes, plugins and what is wrong with them, for every page
    property SystemState system: SystemState {
        client: root
    }
    // joint faults, safety and battery, with their notifications, for every page
    property RobotState robot: RobotState {
        client: root
    }
    // the navigation streams (nav_viz), shared by every view that shows them
    property NavSubscriptions nav: NavSubscriptions {
        client: root
    }

    // from GET /version once connected ('' when unknown or with older servers)
    property string serverVersion: ''
    property string serverHostname: ''
    // "host:port", followed by the server's machine name when it differs
    readonly property string serverLabel: root.displayAddress(`${root.hostname}:${root.port}`, root.serverHostname)
    // notifications from the server: run id and last seq received, to fetch
    // only what was missed after a reconnection
    property string _notifServerId: ''
    property int _notifSeq: 0
    property bool _notifFetchedOnce: false

    function _fetchNotifications() {
        const sameRun = root._notifServerId !== ''
        const query = sameRun ? `?since=${root._notifSeq}&server_id=${encodeURIComponent(root._notifServerId)}` : ''
        // before the first connection of this session: history, already read;
        // after a reconnection: what happened while away, unread
        const read = !root._notifFetchedOnce
        root.doRequestAsync('GET', '/notifications' + query, '', true)
        .then((res) => {
                  root._notifFetchedOnce = true
                  for(const n of res.notifications ?? []) {
                      root._onServerNotification(n, read)
                  }
              })
        .catch((err) => {})  // older servers have no history
    }

    function _onServerNotification(obj, read) {
        if(obj.server_id && obj.server_id !== root._notifServerId) {
            root._notifServerId = obj.server_id
            root._notifSeq = 0
        }
        if(obj.seq) root._notifSeq = Math.max(root._notifSeq, obj.seq)
        CommonProperties.notifications.postServerMessage(obj, read)
    }

    onObjectReceived: function(obj) {
        if(obj.type === 'server_log') root._onServerNotification(obj, false)
    }

    // most recent servers first: [{address, host, port, name, lastConnected (ms since epoch)}]
    property var recentServers: []
    readonly property int maxRecentServers: 5

    // connect to a (possibly different) server
    function connectTo(host, port) {
        if(host !== root.hostname || port !== root.port) {
            root.active = false
            root.hostname = host
            root.port = port
            // another server: its history is old news
            root._notifServerId = ''
            root._notifSeq = 0
            root._notifFetchedOnce = false
        }
        root.lastError = ''
        root.retryAttempt = 0
        root.retryPaused = false
        root.restarting = false
        root.active = true
    }

    // restart the server on purpose: losing the connection until it is back
    // is expected, not an error (Home shows "Restarting")
    property bool restarting: false

    function restartServer() {
        root.restarting = true
        restartTimeout.restart()
        CommonProperties.notifications.info('Restarting the server', 'webclient')
        // the server replaces itself without answering
        doRequestAsync('POST', '/restart', '', true).catch((err) => {})
    }

    function disconnectFromServer() {
        root.restarting = false
        root.retryPaused = true
        root.active = false
    }

    function stopRetrying() {
        root.retryPaused = true
    }

    function resumeRetrying() {
        root.retryAttempt = 0
        root.retryPaused = false
    }

    function displayAddress(address, name) {
        return name && !address.startsWith(name + ':') ? `${address} (${name})` : address
    }

    function forgetServer(address) {
        root.recentServers = root.recentServers.filter(s => s.address !== address)
    }

    function _rememberServer() {
        const address = `${root.hostname}:${root.port}`
        let list = root.recentServers.filter(s => s.address !== address)
        const old = root.recentServers.find(s => s.address === address)
        const name = root.serverHostname || (old ? old.name : '') || ''
        list.unshift({address: address, host: root.hostname, port: root.port, name: name, lastConnected: Date.now()})
        root.recentServers = list.slice(0, root.maxRecentServers)
    }

    // numeric fields
    property var objNumericFields: Object()

    // bytes received counter
    property alias bytesRecvCounters: pb.recvBytes
    property alias numMsgCounters: pb.numMsg
    property int bytesRecv: pb.recvBytes.all
    readonly property real rxKbps: rxRateTimer.rxKbps
    property int bytesSent: 0
    property real srvRtt: 0
    property int jsMsgRecv: 0
    property int jsDropped: 0
    property int bytesRecvUdp: 0
    property int bytesRecvWs: 0
    property int numMsgUdp: 0
    property int numMsgWs: 0
    property int bytesSentUdp: 0
    property int bytesSentWs: 0


    // method for performing an http request
    function doRequest(verb, url, body, callback, quiet = false, host_override = "", port_override = -1) {

        let hostname = host_override === "" ? root.hostname : host_override
        let port = port_override === -1 ? root.port : port_override

        Client.httpRequest(verb,
                           "http://" + hostname + ":" + port + url,
                           body,
                           callback,
                           quiet)
    }

    function doRequestRaw(verb, url, body, callback) {
        Client.httpRequestRaw(verb,
                           "http://" + hostname + ":" + port + url,
                           body,
                           callback)
    }

    function doRequestAsync(verb, url, body, quiet = false) {
        return Client.httpRequestAsync(verb,
                                       "http://" + hostname + ":" + port + url,
                                       body,
                                       quiet)
    }

    // method for sending a text message over websocket
    function sendTextMessage(msg) {
        if(socket.active) {
            bytesSent += msg.length
            bytesSentWs += msg.length
            socket.sendTextMessage(msg)
        }
    }

    // method for sending a text message over udp
    function sendTextMessageUdp(msg) {

        if(root.forceWebsocket) {
            // this uses websocket
            sendTextMessage(msg)
        }

        if(udp.bound) {
            bytesSent += msg.length
            bytesSentUdp += msg.length
            udp.sendTextMessage(msg)
        }
    }

    function discoverUdp() {
        udp.sendTextMessage(udpZlibSupported ? 'udp_discovery_zlib' : 'udp_discovery')
    }

    function connectUdp() {
        const host = root.hostname
        const port = root.port
        doRequestAsync('GET', '/udp', '').then((response) => {
            if(!root.isConnected || root.forceWebsocket || root.hostname !== host || root.port !== port) return
            udpZlibSupported = response.protobuf_compression === 'zlib'
            udp.hostname = host
            udp.port = response.port
            discoverUdp()
        })
    }

    // force message handling
    function handleMessage(msg) {
        Client.handleMessage(msg)
    }


    // private
    id: root


    // websocket for streaming data

    WebSocketAsync {

        id: socket
        url: "ws://" + hostname + ":" + port + "/ws"
        active: true

        onBinaryMessageReceived: function (data) {
            root.numMsgWs += 1
            root.bytesRecvWs += data.byteLength
            pb.processBinaryMessage(data)
        }

        onConnected: {

            CommonProperties.notifications.info(root.restarting ? 'Server restarted' : 'Server connected',
                                                'webclient')
            root.restarting = false
            restartTimeout.stop()

            root.connected('Server connected')

            root.lastError = ''
            root.retryAttempt = 0
            root._rememberServer()
            root._fetchNotifications()

            const host = root.hostname
            const port = root.port
            root.doRequestAsync('GET', '/version', '', true)
            .then((res) => {
                      if(!root.isConnected || root.hostname !== host || root.port !== port) return
                      root.serverVersion = res.version ?? ''
                      root.serverHostname = res.hostname ?? ''
                      root._rememberServer()
                  })
            .catch((err) => {})

            root.sendTextMessage(JSON.stringify({'type': 'protobuf_capabilities', 'compression': 'zlib'}))
            root.isConnected = true

            // root.bytesRecv = 0
            root.bytesSent = 0

            if(root.forceWebsocket) {
                root.sendTextMessage(
                            JSON.stringify(
                                {
                                    'type': 'request_ws_udp_tunnel'
                                }
                                )
                            )
            }
            else {
                root.connectUdp()
            }
        }

        onDisconnected: {
            root.isConnected = false
            root.serverVersion = ''
            root.serverHostname = ''
            root.isFinalized = false
            root.srvRtt = 0
            root.udpZlibSupported = false
            udp.rebind()
        }

        onErrorOccurred: function(err) {
            if(root.restarting) return  // the connection the restart closes
            CommonProperties.notifications.error('Error: ' + err, 'webclient')
            root.lastError = String(err)
            root.error(err)
        }
    }

    ProtobufDeserialization {

        id: pb

        onTextMessageReceived: function (message) {

            if(appData.wasm) {
                // deserialize directly since workers have issues in wasm
                Client.handleMessage(JSON.parse(message))
            }
            else {
                // send to worker thread for deserialization
                worker.sendMessage(message)
            }

        }

        onJointStateReceived: function(js) {

            root.robotConnected = true

            robotConnectedTimer.restart()

            SharedData.latestJointState = js

            SharedData1.latestJointState = js

            root.jointStateReceived(js)

            root.jsMsgRecv += 1
        }

        onProcessOutputReceived: function(po) {
            root.processOutputReceived(po)
        }

        onTheoraPacketReceived: function(pkt) {
            root.theoraPacketReceived(pkt)
        }

        onMpegTsDatagramReceived: function(msg) {
            root.mpegTsDatagramReceived(msg)
        }

        onPointCloudReceived: function(pc) {
            root.pointCloudReceived(pc)
        }

        onNavGridMapReceived: function(msg) {
            root.navGridMapReceived(msg)
        }

        onNavPathReceived: function(msg) {
            root.navPathReceived(msg)
        }

        onNavPoseReceived: function(msg) {
            root.navPoseReceived(msg)
        }

        onNavVelocityReceived: function(msg) {
            root.navVelocityReceived(msg)
        }

    }

    // udp socket to receive unreliable data
    UdpSocket {
        id: udp
        onBinaryMessageReceived: function (data) {
            root.numMsgUdp += 1
            root.bytesRecvUdp += data.byteLength
            pb.processBinaryMessage(data)
        }
    }

    Loader {

        source: "DeserializationWorker.qml"

        id: workerLoader

        active: !appData.wasm

    }

    property int _nattempt: 0

    function onInfoReceived(msg) {

        _nattempt++

        if(!msg.success) {
            return
        }

        connected('configuration received from server')
        SharedData.qmin = msg.qmin
        SharedData.qmax = msg.qmax
        SharedData.vmax = msg.vmax
        SharedData.taumax = msg.taumax
        SharedData.jointNames = msg.jnames
        SharedData.latestJointState = msg.jstate
        // older servers send no limit: theirs was 49.5 V
        robot.batteryLowVoltage = msg.battery_low_voltage ?? 49.5
        isFinalized = true
        finalized()
    }


    Timer {
        id: rxRateTimer
        interval: 1000
        repeat: true
        running: root.isConnected

        property real rxKbps: 0
        property real lastSampleMs: 0
        property int lastBytes: 0

        onRunningChanged: {
            rxKbps = 0
            lastBytes = root.bytesRecv
            lastSampleMs = Date.now()
        }

        onTriggered: {
            const now = Date.now()
            const elapsedMs = now - lastSampleMs
            const bytes = root.bytesRecv
            // A signed 32-bit counter can wrap during a long session.
            const deltaBytes = (bytes - lastBytes) >>> 0
            rxKbps = elapsedMs > 0 ? deltaBytes * 8 / elapsedMs : 0
            lastBytes = bytes
            lastSampleMs = now
        }
    }

    Timer {
        id: pingTimer
        running: root.isConnected
        repeat: true
        interval: 300

        onTriggered: {
            let msg = Object()
            msg.type = 'ping'
            msg.cli_time_ns = appData.getTimeNs()
            root.sendTextMessageUdp(JSON.stringify(msg))
        }
    }

    Timer {
        id: robotConnectedTimer
        interval: 1000
        onTriggered: {
            root.robotConnected = false
        }
    }

    Timer  {
        id: broadcastUdpTimer
        interval: 1000
        repeat: true
        // only while connected: discovering after a disconnect registered the
        // rebound socket again, and telemetry kept arriving
        running: root.isConnected && !root.forceWebsocket
        onTriggered: {
            root.discoverUdp()
        }
    }

    // a restart that takes this long is a problem after all
    Timer {
        id: restartTimeout
        interval: 10000
        onTriggered: {
            if(!root.restarting) return
            root.restarting = false
            CommonProperties.notifications.error('The server did not come back within 10 s of the restart',
                                                 'webclient')
        }
    }

    Timer {
        id: retryConnect
        interval: 333
        repeat: true
        running: !root.active && !root.retryPaused && root.hostname !== '' && root.port > 0

        onTriggered: {
            const host = root.hostname
            const port = root.port
            doRequestAsync('GET', '/version', '', true)
            .then((res) => {
                   if(root.hostname !== host || root.port !== port || root.retryPaused) return
                   console.log('server is alive, connecting ws')
                   root.active = true
                  })
            .catch((err) => {
                   if(root.hostname !== host || root.port !== port) return
                   root.retryAttempt += 1
                   if(root.restarting) return  // not back yet: expected
                   // keep the socket's reason (e.g. connection refused) when there is one
                   if(err) root.lastError = String(err)
                   else if(root.lastError === '') root.lastError = 'server not answering'
                  })
        }
    }

    // the joint info, at once on connecting, then every second until it
    // comes (no joint states yet: the server answers success false)
    Timer {
        id: jointInfoTimer
        interval: 1000
        repeat: true
        triggeredOnStart: true
        running: isConnected && !isFinalized

        // one request at a time: a slow server is not asked again meanwhile
        // (requests have no timeout: one unanswered for 5 s is given up)
        property real pendingSinceMs: 0

        onTriggered: {
            const now = Date.now()
            if(pendingSinceMs > 0 && now - pendingSinceMs < 5000) return
            pendingSinceMs = now
            doRequestAsync("GET", "/joint_states/info", "", true)
            // no Promise.finally in the QML engine: clear on either outcome
            .then((response) => {
                      jointInfoTimer.pendingSinceMs = 0
                      root.onInfoReceived(response)
                  },
                  () => {
                      jointInfoTimer.pendingSinceMs = 0
                  })
            .catch(() => {})
        }
    }

    Settings {
        category: 'client'
        property alias hostname: root.hostname
        property alias port: root.port
        property alias forceWebsocket: root.forceWebsocket
        property string recentServers: '[]'
        id: clientSettings
    }

    onRecentServersChanged: {
        if(_recentLoaded) clientSettings.recentServers = JSON.stringify(root.recentServers)
    }

    property bool _recentLoaded: false

    onForceWebsocketChanged: {
        if(root.forceWebsocket) {
            if(socket.active) {
                root.sendTextMessage(
                            JSON.stringify(
                                {
                                    'type': 'request_ws_udp_tunnel'
                                }
                                )
                            )
            }
        }
        else {
            udp.rebind()
            if(root.isConnected) root.connectUdp()
        }
    }

    Component.onCompleted: {
        try {
            const list = JSON.parse(clientSettings.recentServers)
            if(Array.isArray(list)) root.recentServers = list
        } catch(err) {}
        root._recentLoaded = true
        if(appData.portFromCmdLine) {
            root.port = appData.port
        }
    }

}
