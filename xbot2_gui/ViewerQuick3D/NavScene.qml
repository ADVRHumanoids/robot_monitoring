import QtQuick
import QtQuick3D

import Main

// The navigation layers of a 3D scene (server: nav_viz.py), for NavViewer
// (Joy) and the Monitoring tab's robot view: the ros world frame with the
// height map and the plans, the content (a robot, in cm like RobotModelNode)
// at the robot's base pose, and a camera that follows it.
//
// While active it asks client.nav for the streams it shows. While not, it
// shows no layer and keeps its content still at restPosition, its camera
// unused: the scene is then the viewer's own.
Node {

    id: root

    property ClientEndpoint client
    property bool active: true

    // layers
    property bool showHeightMap: true
    property bool showLocalPlan: true
    property bool showGlobalPlan: true

    // the robot goes here (cm, z up)
    default property alias content: robotContent.data
    // where the content stays when not following a pose, in the ros frame [m]
    property vector3d restPosition: Qt.vector3d(0, 0, 0)
    // false: the content shows at restPosition until the first pose
    property bool hideWithoutPose: true

    // camera: 'chase' (behind the robot), 'top' (from above, robot heading up), 'free' (orbit)
    property string viewMode: 'chase'
    property real distance: defaultDistance  // m, camera to robot
    readonly property real defaultDistance: 6.0
    property real pitch: viewMode === 'top' ? -89 : -30  // deg
    readonly property alias camera: camera
    readonly property alias cameraPivot: cameraPivot

    // status
    readonly property alias heightMap: heightMap
    readonly property bool hasPose: _hasPose
    // the content moves with the robot's base pose
    readonly property bool following: active && _hasPose
    // the frame the pose is of: the robot model's referenceLink while following
    readonly property string referenceLink: following ? _referenceLink : ''

    // --- freshness. The server sends new data only, so silence means none:
    // the pose (tf, continuous) is lost after poseTimeoutS, the height map
    // (published periodically) stale after heightMapTimeoutS. The plans are
    // published when they change: their silence says nothing.
    property real poseTimeoutS: 2.0
    property real heightMapTimeoutS: 3.0
    // 'off' (not active), 'waiting' (no pose yet), 'ok', 'lost'
    readonly property string poseStatus: !active ? 'off'
                                         : _poseRxMs === 0 ? 'waiting'
                                         : poseAgeS > poseTimeoutS ? 'lost' : 'ok'
    readonly property real poseAgeS: _poseRxMs > 0 ? (_nowMs - _poseRxMs) / 1000 : NaN
    readonly property real heightMapAgeS: _mapRxMs > 0 ? (_nowMs - _mapRxMs) / 1000 : NaN
    readonly property bool heightMapStale: active && showHeightMap && heightMapAgeS > heightMapTimeoutS
    // for a StatusDot and a line of text ('' when all is well)
    readonly property string status: poseStatus === 'waiting' || poseStatus === 'off' ? 'off'
                                      : poseStatus === 'lost' || heightMapStale ? 'warn' : 'ok'
    readonly property string statusText: poseStatus === 'waiting' ? 'Waiting for position…'
                                         : poseStatus === 'lost' ? `Position lost · ${Math.round(poseAgeS)} s`
                                         : heightMapStale ? `Map not updated · ${Math.round(heightMapAgeS)} s`
                                         : ''

    function setDistance(d) { distance = Math.max(1.0, Math.min(60.0, d)) }
    function zoomIn() { setDistance(distance / 1.25) }
    function zoomOut() { setDistance(distance * 1.25) }

    // back behind the robot at the default distance (free mode too)
    function resetView() {
        distance = defaultDistance
        _applyCamera(true)
    }

    // --- subscriptions

    readonly property var streams: {
        if(!active) return []
        let s = ['base_pose']
        if(showHeightMap) s.push('heightmap')
        if(showLocalPlan) s.push('local_plan')
        if(showGlobalPlan) s.push('global_plan')
        return s
    }

    readonly property string _key: String(root)
    property bool _hasPose: false
    property string _referenceLink
    property vector3d _pos
    property quaternion _rot
    property real _camYaw: 0  // deg, low-pass filtered
    property real _poseRxMs: 0  // local time of the last pose; 0: none since active
    property real _mapRxMs: 0
    property real _nowMs: Date.now()

    // a view turned on waits for its own data: an old pose is no position
    onActiveChanged: {
        _nowMs = Date.now()
        if(active) {
            _poseRxMs = 0
            _mapRxMs = 0
            _hasPose = false
        }
    }

    property Timer _ticker: Timer {
        interval: 500
        repeat: true
        running: root.active
        onTriggered: root._nowMs = Date.now()
    }

    function _want() {
        if(client) client.nav.want(_key, streams)
    }

    onStreamsChanged: _want()
    onClientChanged: _want()
    Component.onCompleted: {
        _want()
        _applyCamera(false)
    }
    Component.onDestruction: {
        if(client) client.nav.want(_key, [])
    }

    // chase and top views follow the robot's heading; free leaves the camera to the user
    function _applyCamera(force) {
        if(viewMode === 'free' && !force) {
            return
        }
        cameraPivot.eulerRotation = Qt.vector3d(pitch, _camYaw, 0)
        camera.position = Qt.vector3d(0, 0, distance * 100)
    }

    onViewModeChanged: _applyCamera(false)
    onDistanceChanged: _applyCamera(false)
    onPitchChanged: _applyCamera(false)

    onShowHeightMapChanged: if(!showHeightMap) heightMap.clearMap()
    onShowLocalPlanChanged: if(!showLocalPlan) localPlan.clearPath()
    onShowGlobalPlanChanged: if(!showGlobalPlan) globalPlan.clearPath()

    property Connections _clientConn: Connections {

        target: root.client
        enabled: root.active

        function onNavGridMapReceived(msg) {
            heightMap.setGridMap(msg)
            root._mapRxMs = Date.now()
        }

        function onNavPathReceived(msg) {
            if(msg.name === 'local_plan') {
                localPlan.setPath(msg)
            }
            else if(msg.name === 'global_plan') {
                globalPlan.setPath(msg)
            }
        }

        function onNavPoseReceived(msg) {
            let p = msg.pos
            let q = msg.rot  // x y z w
            root._referenceLink = msg.childFrame
            root._pos = Qt.vector3d(p[0], p[1], p[2])
            root._rot = Qt.quaternion(q[3], q[0], q[1], q[2])
            root._hasPose = true
            root._poseRxMs = Date.now()

            // camera pivot on the robot: ros (x, y, z) m -> scene (x, z, -y) cm
            cameraPivot.position = Qt.vector3d(p[0]*100, p[2]*100, -p[1]*100)

            // heading, low pass filtered (wrapped), for chase and top views
            let yaw = Math.atan2(2*(q[3]*q[2] + q[0]*q[1]), 1 - 2*(q[1]*q[1] + q[2]*q[2])) * 180 / Math.PI
            let target = yaw - 90  // pivot yaw looking along the robot's heading
            let err = ((target - root._camYaw) % 360 + 540) % 360 - 180
            root._camYaw += 0.4 * err
            root._applyCamera(false)
        }
    }

    Node {

        id: cameraPivot

        PerspectiveCamera {
            id: camera
            clipNear: 5
            clipFar: 20000
        }
    }

    // ros frame (z up, meters) -> scene (y up, cm)
    Node {

        id: world

        eulerRotation.x: -90
        scale: Qt.vector3d(100, 100, 100)

        Model {
            visible: root.active && root.showHeightMap
            // a stale map stays, dimmed: where it was, not where it is
            opacity: root.heightMapStale ? 0.35 : 1.0
            Behavior on opacity {
                NumberAnimation { duration: 300 }
            }
            geometry: HeightMapGeometry {
                id: heightMap
            }
            materials: DefaultMaterial {
                vertexColorsEnabled: true
                specularAmount: 0
                cullMode: Material.NoCulling
            }
        }

        Model {
            visible: root.active && root.showGlobalPlan
            geometry: PathRibbonGeometry {
                id: globalPlan
                width: 0.05
                zOffset: 0.04
            }
            materials: DefaultMaterial {
                diffuseColor: '#2f7cf6'
                lighting: DefaultMaterial.NoLighting
                cullMode: Material.NoCulling
            }
        }

        Model {
            visible: root.active && root.showLocalPlan
            geometry: PathRibbonGeometry {
                id: localPlan
                width: 0.08
                zOffset: 0.07
            }
            materials: DefaultMaterial {
                diffuseColor: '#ff2d55'
                lighting: DefaultMaterial.NoLighting
                cullMode: Material.NoCulling
            }
        }

        Node {

            id: robotPose

            visible: root._hasPose || !root.hideWithoutPose
            position: root.following ? root._pos : root.restPosition
            rotation: root.following ? root._rot : Qt.quaternion(1, 0, 0, 0)

            // RobotModelNode works in cm
            Node {
                id: robotContent
                scale: Qt.vector3d(0.01, 0.01, 0.01)
            }
        }
    }
}
