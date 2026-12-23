import QtQuick
import QtCore

// The nav_viz streams of this connection (server: nav_viz.py), shared by
// every view that shows them. Reached as client.nav.
//
// The server keeps one subscription per stream and connection, with one
// height map quality: each stream is asked for once however many views want
// it, given up when the last of them is done, and asked for again after a
// reconnection (the server has forgotten us then). Changes are sent once per
// event loop turn: a view handing its streams to another (a page change)
// sends nothing, where an unsubscribe would stop the server's stream and the
// subscribe restart it and send its data again.
QtObject {

    id: root

    property ClientEndpoint client

    // full, balanced or low_bandwidth, for every view
    property string heightMapQuality: 'balanced'

    // the server has navigation data to show (GET /nav_viz/info: a height map
    // or a plan is published); false without nav_viz on the server. Kept up
    // to date by the views that hide their navigation options without it.
    property bool available: false

    function refreshAvailability() {
        if(!client || !client.isConnected) {
            available = false
            return
        }
        client.doRequestAsync('GET', '/nav_viz/info', '', true)
            .then(res => root._applyInfo(res), () => root._applyInfo(null))
    }

    // servers whose nav_viz predates 'available': it is there, assume data
    function _applyInfo(res) {
        available = !!res && res.success !== false && (res.available ?? true)
    }

    // the streams a consumer wants now; none: it is done with them.
    // key: a string unique to the consumer (String(item) will do)
    function want(key, streams) {
        const w = Object.assign({}, _wants)
        if(streams && streams.length > 0) w[key] = [...streams]
        else delete w[key]
        _wants = w
        Qt.callLater(_sync)
    }

    // what at least one consumer wants
    readonly property var streams: {
        const s = []
        for(const k of Object.keys(_wants)) {
            for(const x of _wants[k]) {
                if(s.indexOf(x) < 0) s.push(x)
            }
        }
        return s
    }

    // private
    property var _wants: ({})
    property var _subscribed: []

    function _send(type, streams) {
        if(streams.length === 0) return
        const request = {'type': type, 'streams': streams}
        if(type === 'nav_viz_subscribe' && streams.includes('heightmap')) {
            request.heightmap_quality = heightMapQuality
        }
        client.sendTextMessage(JSON.stringify(request))
    }

    function _sync() {
        if(!client) return
        if(!client.isConnected) {
            _subscribed = []
            return
        }
        const want = streams
        const have = _subscribed
        _send('nav_viz_subscribe', want.filter(s => have.indexOf(s) < 0))
        _send('nav_viz_unsubscribe', have.filter(s => want.indexOf(s) < 0))
        _subscribed = want
    }

    onHeightMapQualityChanged: {
        // subscribing again changes the quality
        if(client && client.isConnected && _subscribed.includes('heightmap')) {
            _send('nav_viz_subscribe', ['heightmap'])
        }
    }

    property Connections _clientConn: Connections {
        target: root.client
        function onIsConnectedChanged() {
            if(!root.client.isConnected) root.available = false
            Qt.callLater(root._sync)
        }
    }

    property Settings _settings: Settings {
        category: 'nav_viz'
        property alias heightMapQuality: root.heightMapQuality
    }
}
