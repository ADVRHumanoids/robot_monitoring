import QtQuick
import QtQuick3D
import QtQuick3D.Helpers

import Main
import "RobotModelViewer.js" as ViewerLogic

// 3D view of the robot, its height map and its plans (server: nav_viz.py),
// for the Joy tab. The layers, the pose and the camera are NavScene's; the
// streams are asked for while the view is visible (height map quality:
// client.nav).
Rectangle {

    id: root

    property ClientEndpoint client

    // layers
    property alias showHeightMap: nav.showHeightMap
    property alias showLocalPlan: nav.showLocalPlan
    property alias showGlobalPlan: nav.showGlobalPlan

    // camera: 'chase' (behind the robot), 'top' (from above, robot heading up), 'free' (orbit)
    property alias viewMode: nav.viewMode
    property bool cameraInputEnabled: true
    property alias distance: nav.distance  // m, camera to robot
    property alias pitch: nav.pitch  // deg

    // status
    readonly property alias heightMap: nav.heightMap
    readonly property alias hasPose: nav.hasPose

    function setDistance(d) { nav.setDistance(d) }
    function zoomIn() { nav.zoomIn() }
    function zoomOut() { nav.zoomOut() }

    // mid grey: height map cells without data read as holes, not as dark objects
    color: '#5a6069'

    Connections {
        target: root.client
        enabled: nav.active
        function onJointStateReceived(js) {
            ViewerLogic.updateViewerState(js, robot, 'linkPos')
        }
    }

    // --- scene

    Node {

        id: scene

        NavScene {

            id: nav

            client: root.client
            active: root.visible && root.client !== null

            RobotModelNode {
                id: robot
                client: root.client
                color: Qt.rgba(0.85, 0.85, 0.85, 1)
                useUrdfColors: true
                referenceLink: nav.referenceLink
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
    }

    View3D {

        id: view3d

        anchors.fill: parent
        importScene: scene
        camera: nav.camera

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

        NavCameraInput {
            anchors.fill: parent
            navScene: nav
            inputEnabled: root.cameraInputEnabled
        }
    }
}
