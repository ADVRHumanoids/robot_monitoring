import QtQuick
import QtCore
import QtQuick.Layouts
import QtQuick.Controls
import QtQuick3D
import QtQuick3D.Helpers

import Main
import Common
import "/qt/qml/Main/sharedData.js" as SharedData
import "RobotModelViewer.js" as Logic

Rectangle {

    color: Qt.rgba(0.8, 0.8, 0.8, 1)

    property ClientEndpoint client
    property alias robotState: robotState
    property alias robotCmd: robotCmd
    property alias showRobotCmd: showCmdChk.checked

    signal jointClicked(string jointName)

    property alias selectedJoints: robotState.selectedJoints
    property bool enableMultipleSelection: false

    // the joints the GUI knows: clicking a link selects the closest of these
    // above it (RobotModelNode.guiJointNames)
    property var guiJointNames: []

    function updateRobotState(js, robot, fieldName) {
        Logic.updateViewerState(js, robot, fieldName)
    }

    function resetCmd() {
        Logic.updateViewerState(SharedData.latestJointState,
                                robotCmd,
                                'posRef')
    }

    function resetView() {
        if(nav.active) nav.resetView()
        else originNode.resetView()
    }

    // world view (nav_viz, as in Joy): the robots at their base pose in the
    // world, with the height map and the plans, and a following camera.
    // Off: the robots stay still and the camera orbits them. Offered only
    // while the server has navigation data; the choice is kept meanwhile.
    readonly property bool worldView: worldViewChk.checked && navAvailable
    readonly property bool navAvailable: client !== null && client.nav.available
    // the world view's scene: its data's freshness (status, statusText)
    readonly property alias navScene: nav

    readonly property Timer _navInfoPoll: Timer {
        interval: 5000
        repeat: true
        triggeredOnStart: true
        running: root.visible && root.client !== null && root.client.isConnected
        onTriggered: root.client.nav.refreshAvailability()
    }

    //
    id: root

    Control {

        id: toolbar

        z: 10

        padding: 8

        width: root.width

        // toggles and reset over the scene, as buttons with a background;
        // the world view's options on a second row while it is on
        contentItem: ColumnLayout {
            spacing: 4
            RowLayout {
                spacing: 8
                Layout.fillWidth: true
                Button {
                    id: showAxesChk
                    text: 'Axes'
                    checkable: true
                    highlighted: checked
                }
                Button {
                    id: showCmdChk
                    text: 'Command robot'
                    checkable: true
                    highlighted: checked
                }
                Button {
                    id: worldViewChk
                    objectName: 'worldViewToggle'
                    text: 'World view'
                    visible: root.navAvailable
                    checkable: true
                    highlighted: checked
                }
                Item {
                    Layout.fillWidth: true
                }
                Button {
                    text: 'Reset view'
                    onClicked: root.resetView()
                }
            }
            RowLayout {
                spacing: 8
                visible: root.worldView
                ComboBox {
                    id: viewModeCombo
                    objectName: 'navViewMode'
                    model: ['chase', 'top', 'free']
                }
                Button {
                    id: heightMapChk
                    text: 'Map'
                    checkable: true
                    checked: true
                    highlighted: checked
                }
                // the data's freshness: position waited for or lost, map stale
                StatusDot {
                    objectName: 'worldViewStatus'
                    kind: nav.status
                    Layout.leftMargin: 4
                }
                Label {
                    objectName: 'worldViewStatusText'
                    text: nav.statusText
                    visible: text !== ''
                    font.pixelSize: 12
                    color: nav.status === 'warn' ? CommonProperties.colors.statusWarn
                                                 : CommonProperties.colors.secondaryText
                }
            }
        }

    }

    // The root scene
    Node {

        id: standAloneScene

        Node {

            id: originNode

            PerspectiveCamera {
                id: cameraPerspectiveTwo
                z: 200
                clipNear: 1
            }

            x: 50
            y: 100
            z: 50
            eulerRotation.y: 40
            eulerRotation.x: -40

            function resetView() {
                x = 50
                y = 100
                z = 50
                eulerRotation.y = 40
                eulerRotation.x = -40
                cameraPerspectiveTwo.z = 200
            }

        }

        Axes3D {
            visible: showAxesChk.checked
        }

        Node {

            id: modelScene

            DirectionalLight {
                ambientColor: Qt.rgba(0.5, 0.5, 0.5, 1.0)
                brightness: 1
                eulerRotation.x: -25
            }

            DirectionalLight {
                ambientColor: Qt.rgba(-0.5, -0.5, 0.5, 1.0)
                brightness: 1
                eulerRotation.x: 25
            }

            // the robots, at their base pose in world view, else 75 cm
            // above the grid (the world view's height map and plans too)
            NavScene {

                id: nav

                client: root.client
                active: root.worldView && root.visible
                restPosition: Qt.vector3d(0, 0, 0.75)
                hideWithoutPose: false
                showHeightMap: heightMapChk.checked
                viewMode: viewModeCombo.currentText

                RobotModelNode {
                    id: robotState
                    client: root.client
                    guiJointNames: root.guiJointNames
                    referenceLink: nav.referenceLink
                    opacity: showAxesChk.checked ? 0.9 : 1
                    color: 'green'
                    axesVisible: showAxesChk.checked
                }

                RobotModelNode {
                    id: robotCmd
                    client: root.client
                    guiJointNames: root.guiJointNames
                    referenceLink: nav.referenceLink
                    opacity: 0.5
                    visible: showCmdChk.checked
                }
            }

        }

    }

    View3D {

        anchors.fill: parent
        id: view3d
        importScene: standAloneScene
        camera: nav.active ? nav.camera : cameraPerspectiveTwo

        environment: SceneEnvironment {
                 backgroundMode: SceneEnvironment.Color
                 clearColor: palette.active.window
                 // in world view, the world's (1 m cells), where no height map hides it
                 InfiniteGrid {
                     visible: !nav.active || !nav.showHeightMap
                     gridInterval: nav.active ? 100 : 30
                 }
             }

        // camera input kept below the toolbar: its tap and drag handlers take
        // the grab from the buttons above them (Qt 6.11), so they could not be clicked
        OrbitCameraController {
            camera: cameraPerspectiveTwo
            origin: originNode
            anchors.fill: parent
            anchors.topMargin: toolbar.height
            enabled: !nav.active
        }

        NavCameraInput {
            anchors.fill: parent
            anchors.topMargin: toolbar.height
            navScene: nav
            enabled: nav.active
        }

        MouseArea {
            anchors.fill: parent
            // property var lastPicked: undefined
            onClicked: function(mouse) {
                // try {
                //     lastPicked.isPicked = false
                // }
                // catch(err) {}

                var result = view3d.pick(mouse.x, mouse.y);
                var pickedObject = result.objectHit;
                // nothing hit, or a link with no joint of the GUI above it
                if(!pickedObject || !pickedObject.parentJointName) return
                root.jointClicked(pickedObject.parentJointName)

                if(pickedObject.isSelected) {
                    root.selectedJoints = root.selectedJoints.filter(item => item !== pickedObject.parentJointName)
                }
                else if(enableMultipleSelection) {
                    root.selectedJoints.push(pickedObject.parentJointName)
                }
                else {
                    root.selectedJoints = [pickedObject.parentJointName]
                }

            }
        }
    }

    Settings {
        category: 'monitoring_nav_view'
        property alias enabled: worldViewChk.checked
        property alias heightMap: heightMapChk.checked
        property alias viewMode: viewModeCombo.currentIndex
    }
}
