import QtQuick
import QtQuick3D
import QtQuick3D.Helpers

import Main
import "RobotModelViewer.js" as ViewerLogic

// 3D view of the robot, its height map and its plans (server: nav_viz.py).
// It asks the server for each stream while visible and connected, and only for the
// layers shown: the server sends these heavy messages to subscribed clients only.
Rectangle {

    id: root

    property ClientEndpoint client

    // layers
    property bool showHeightMap: true
    property string heightMapQuality: 'balanced'
    property bool showLocalPlan: true
    property bool showGlobalPlan: true

    // camera: 'chase' (behind the robot), 'top' (from above, robot heading up), 'free' (orbit)
    property string viewMode: 'chase'
    property bool cameraInputEnabled: true
    property real distance: 6.0  // m, camera to robot
    property real pitch: viewMode === 'top' ? -89 : -30  // deg

    // status
    readonly property alias heightMap: heightMap
    readonly property bool hasPose: _hasPose

    function setDistance(d) { distance = Math.max(1.0, Math.min(60.0, d)) }
    function zoomIn() { setDistance(distance / 1.25) }
    function zoomOut() { setDistance(distance * 1.25) }

    // mid grey: height map cells without data read as holes, not as dark objects
    color: '#5a6069'

    // --- subscriptions

    readonly property var streams: {
        let s = ['base_pose']
        if(showHeightMap) s.push('heightmap')
        if(showLocalPlan) s.push('local_plan')
        if(showGlobalPlan) s.push('global_plan')
        return s
    }

    readonly property bool active: visible && client !== null && client.isConnected

    property var _subscribed: []
    property bool _hasPose: false
    property real _camYaw: 0  // deg, low-pass filtered

    function _send(type, streams) {
        if(streams.length > 0) {
            const request = {'type': type, 'streams': streams}
            if(type === 'nav_viz_subscribe' && streams.includes('heightmap')) {
                request.heightmap_quality = heightMapQuality
            }
            client.sendTextMessage(JSON.stringify(request))
        }
    }

    function _sync() {
        if(!client) {
            return
        }
        // after a disconnection the server has forgotten us: subscribe again
        let want = active ? streams : []
        let have = client.isConnected ? _subscribed : []
        _send('nav_viz_subscribe', want.filter(s => have.indexOf(s) < 0))
        _send('nav_viz_unsubscribe', have.filter(s => want.indexOf(s) < 0))
        _subscribed = want
    }

    onActiveChanged: _sync()
    onStreamsChanged: _sync()
    onHeightMapQualityChanged: {
        if(active && _subscribed.includes('heightmap')) {
            _send('nav_viz_subscribe', ['heightmap'])
        }
    }
    Component.onCompleted: {
        _sync()
        _applyCamera()
    }
    Component.onDestruction: {
        if(client && client.isConnected) {
            _send('nav_viz_unsubscribe', _subscribed)
        }
    }

    // chase and top views follow the robot's heading; free leaves the camera to the user
    function _applyCamera() {
        if(viewMode === 'free') {
            return
        }
        cameraPivot.eulerRotation = Qt.vector3d(pitch, _camYaw, 0)
        camera.position = Qt.vector3d(0, 0, distance * 100)
    }

    onViewModeChanged: _applyCamera()
    onDistanceChanged: _applyCamera()

    onShowHeightMapChanged: if(!showHeightMap) heightMap.clearMap()
    onShowLocalPlanChanged: if(!showLocalPlan) localPlan.clearPath()
    onShowGlobalPlanChanged: if(!showGlobalPlan) globalPlan.clearPath()

    Connections {

        target: root.client
        enabled: root.active

        function onNavGridMapReceived(msg) {
            heightMap.setGridMap(msg)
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
            robot.referenceLink = msg.childFrame
            robotPose.position = Qt.vector3d(p[0], p[1], p[2])
            robotPose.rotation = Qt.quaternion(q[3], q[0], q[1], q[2])
            root._hasPose = true

            // camera pivot on the robot: ros (x, y, z) m -> scene (x, z, -y) cm
            cameraPivot.position = Qt.vector3d(p[0]*100, p[2]*100, -p[1]*100)

            // heading, low pass filtered (wrapped), for chase and top views
            let yaw = Math.atan2(2*(q[3]*q[2] + q[0]*q[1]), 1 - 2*(q[1]*q[1] + q[2]*q[2])) * 180 / Math.PI
            let target = yaw - 90  // pivot yaw looking along the robot's heading
            let err = ((target - root._camYaw) % 360 + 540) % 360 - 180
            root._camYaw += 0.4 * err
            root._applyCamera()
        }

        function onJointStateReceived(js) {
            ViewerLogic.updateViewerState(js, robot, 'linkPos')
        }
    }

    // --- scene

    Node {

        id: scene

        Node {

            id: cameraPivot

            PerspectiveCamera {
                id: camera
                clipNear: 5
                clipFar: 20000
            }
        }

        DirectionalLight {
            eulerRotation.x: -60
            eulerRotation.y: 30
            brightness: 1.0
            ambientColor: Qt.rgba(0.45, 0.45, 0.45, 1.0)
        }

        DirectionalLight {
            eulerRotation.x: -30
            eulerRotation.y: 210
            brightness: 0.4
        }

        // ros frame (z up, meters) -> scene (y up, cm)
        Node {

            id: world

            eulerRotation.x: -90
            scale: Qt.vector3d(100, 100, 100)

            Model {
                visible: root.showHeightMap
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
                visible: root.showGlobalPlan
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
                visible: root.showLocalPlan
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

                visible: root._hasPose

                // RobotModelNode works in cm
                Node {
                    scale: Qt.vector3d(0.01, 0.01, 0.01)

                    RobotModelNode {
                        id: robot
                        client: root.client
                        color: Qt.rgba(0.85, 0.85, 0.85, 1)
                        useUrdfColors: true
                    }
                }
            }
        }
    }

    View3D {

        id: view3d

        anchors.fill: parent
        importScene: scene
        camera: camera

        environment: SceneEnvironment {
            backgroundMode: SceneEnvironment.Color
            clearColor: root.color
            antialiasingMode: SceneEnvironment.MSAA
            antialiasingQuality: SceneEnvironment.High
            // the grid lies at the fixed frame's z = 0, not on the ground: only without height map
            InfiniteGrid {
                visible: !root.showHeightMap
                gridInterval: 100
            }
        }

        OrbitCameraController {
            anchors.fill: parent
            camera: camera
            origin: cameraPivot
            enabled: root.viewMode === 'free'
            // The orbit drag handler can take the pointer from a pressed joypad.
            mouseEnabled: root.cameraInputEnabled
        }

        // zoom (chase, top; in free mode the orbit controller zooms): wheel, or a
        // two-finger pinch where nothing above the view (e.g. the joypads) takes the touches
        WheelHandler {
            enabled: root.cameraInputEnabled && root.viewMode !== 'free'
            onWheel: function(event) {
                if(event.angleDelta.y > 0) root.zoomIn()
                else root.zoomOut()
            }
        }

        PinchHandler {
            enabled: root.cameraInputEnabled && root.viewMode !== 'free'
            target: null
            minimumPointCount: 2
            maximumPointCount: 2
            property real startDistance: root.distance
            onActiveChanged: if(active) startDistance = root.distance
            onActiveScaleChanged: {
                if(active && activeScale > 0) root.setDistance(startDistance / activeScale)
            }
        }
    }
}
