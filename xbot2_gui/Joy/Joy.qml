import QtQuick
import QtQuick.Layouts
import QtQuick.Controls
import QtCore

import Main
import VideoMpegTs
import ViewerQuick3D
import "../VideoMpegTs/VideoStream.js" as VideoStream
import "Joy.js" as Joy
import Common
import Font

Item {

    id: root

    signal toggleAcquireGamepad()

    onToggleAcquireGamepad: {
        gamepadCtrlBtn.checked = !gamepadCtrlBtn.checked
    }

    property ClientEndpoint client

    property GamepadInterface gamepadIfc: undefined

    JoyCartesianCard {

        id: setupCard

        anchors {
            left: parent.left
            right: parent.right
            top: parent.top
            margins: CommonProperties.geom.spacing
        }

        backgroundColor: Qt.rgba(0, 0, 0, 0.5)

        onVideoStreamChanged: root.updateVideoSource()

        onVideoEnabledChanged: root.updateVideoSource()
    }

    Pane {

        padding: 8

        id: toolCol

        anchors {
            right: setupCard.right
            top: setupCard.bottom
            topMargin: CommonProperties.geom.spacing
        }

        background: Rectangle {
            color: Qt.lighter(palette.window)
            opacity: 0.4
            radius: 4
        }

        contentItem: Column {

            spacing: 3

            Button {
                visible: gamepadIfc?.connected ?? false
                id: gamepadCtrlBtn
                text: `${checked ? 'Disable' : 'Enable'} Gamepad`
                checkable: true
                width: parent.width
            }

            Button {
                id: navViewBtn
                text: `${checked ? 'Hide' : 'Show'} 3D view`
                checkable: true
                width: parent.width
            }

            // 3D view options, laid out like the sections below: gap, small title, controls
            Column {

                visible: navViewBtn.checked
                width: parent.width
                spacing: 0

                Item {
                    width: parent.width
                    height: 6
                }

                Label {
                    text: ' layers'
                    font.pointSize: 10
                }

                CheckBox {
                    id: showHeightMapChk
                    text: 'Height map'
                    checked: true
                    topPadding: 3
                    bottomPadding: 3
                }

                Label {
                    text: " height map quality"
                    visible: showHeightMapChk.checked
                    font.pointSize: 10
                }

                ComboBox {
                    id: heightMapQualityCombo
                    visible: showHeightMapChk.checked
                    width: parent.width
                    textRole: 'label'
                    valueRole: 'value'
                    currentIndex: 1
                    model: [
                        {label: qsTr("Full detail"), value: 'full'},
                        {label: qsTr("Balanced"), value: 'balanced'},
                        {label: qsTr("Low bandwidth"), value: 'low_bandwidth'}
                    ]
                }

                CheckBox {
                    id: showLocalPlanChk
                    text: 'Local plan'
                    checked: true
                    topPadding: 3
                    bottomPadding: 3
                }

                CheckBox {
                    id: showGlobalPlanChk
                    text: 'Global plan'
                    checked: true
                    topPadding: 3
                    bottomPadding: 3
                }

                Item {
                    width: parent.width
                    height: 6
                }

                Label {
                    text: ' camera'
                    font.pointSize: 10
                }

                ComboBox {
                    id: viewModeCombo
                    model: ['chase', 'top', 'free']
                    width: parent.width
                }

            }

            Item {
                width: parent.width
                height: 6
            }

            Label {
                text: ' max speed'
                font.pointSize: 10
            }

            DoubleSpinBox {
                id: maxSpeedLinearSpinBox
                from: 0.0
                to: 2.0
                value: 0.2
                onValueModified: function(v) {
                    maxLinearV = v
                }
            }

            Item {
                width: parent.width
                height: 6
            }

            Label {
                text: ' enabled directions'
                font.pointSize: 10
            }

            Row {
                topPadding: -6
                bottomPadding: -6
                CheckBox {
                    id: chkX
                    text: 'X'
                    checked: true
                }
                CheckBox {
                    id: chkY
                    text: 'Y'
                    checked: true
                }
            }

            // shown while odometry is received
            VelocityTracking {
                client: root.client
                limits: [root.maxLinearV, root.maxLinearV, root.maxAngularV]
                width: parent.width
            }

        }

    }

    // the video stream, or the 3D view (robot, height map, plans) in its place
    function updateVideoSource() {
        video.source = setupCard.videoEnabled && !navViewBtn.checked ? setupCard.videoStream : ''
    }

    Connections {
        target: navViewBtn
        function onCheckedChanged() { root.updateVideoSource() }
    }

    Loader {

        id: navViewLoader

        z: -1

        anchors.fill: parent

        active: navViewBtn.checked

        sourceComponent: NavViewer {
            client: root.client
            showHeightMap: showHeightMapChk.checked
            heightMapQuality: heightMapQualityCombo.currentValue || 'balanced'
            showLocalPlan: showLocalPlanChk.checked
            showGlobalPlan: showGlobalPlanChk.checked
            viewMode: viewModeCombo.currentText
            cameraInputEnabled: !leftPad.active && !rightPad.active
        }
    }

    Settings {
        category: 'joy_nav_view'
        property alias enabled: navViewBtn.checked
        property alias heightMap: showHeightMapChk.checked
        property alias heightMapQuality: heightMapQualityCombo.currentIndex
        property alias localPlan: showLocalPlanChk.checked
        property alias globalPlan: showGlobalPlanChk.checked
        property alias viewMode: viewModeCombo.currentIndex
    }

    VideoStream {

        id: video

        z: -1

        visible: !navViewBtn.checked

        anchors.fill: parent

        source: setupCard.videoStream

        // Connections {
        //     target: client
        //     function onObjectReceived(msg) {
        //         if(msg.type !== 'video_rtsp_url') {
        //             return
        //         }
        //         if(msg.stream_name !== setupCard.videoStream) {
        //             return
        //         }
        //         video.source = msg.url
        //     }
        // }

    }

    property var vref: [0, 0, 0, 0, 0, 0]
    property real maxLinearV: maxSpeedLinearSpinBox.value
    property alias maxAngularV: root.maxLinearV
    property alias currentTask: setupCard.currentTask

    property bool padHintDismissed: false

    Timer {
        id: padHintTimer
        interval: 3000
    }

    onVisibleChanged: {
        if(visible) {
            padHintDismissed = false
            padHintTimer.restart()
        }
        else {
            padHintTimer.stop()
        }
    }

    component VirtualPad: Pad {
        showOnlyWhilePressed: true
        backgroundColor: 'transparent'

        onActiveChanged: if(active) root.padHintDismissed = true

        Label {
            anchors.centerIn: parent
            width: Math.min(implicitWidth, parent.width)
            padding: 8
            leftPadding: 12
            rightPadding: 12
            horizontalAlignment: Text.AlignHCenter
            wrapMode: Text.WordWrap
            color: 'white'
            text: qsTr("Hold and drag to move")
            opacity: padHintTimer.running ? 1 : 0
            visible: !root.padHintDismissed && opacity > 0

            background: Rectangle {
                color: Qt.rgba(0, 0, 0, 0.65)
                radius: 8
            }

            Behavior on opacity {
                NumberAnimation { duration: 180 }
            }
        }
    }

    RowLayout {

        z: -1

        visible: !layout.compact

        anchors {
            left: parent.left
            bottom: parent.bottom
            right: parent.right
            top: setupCard.bottom
            margins: 16
            // with the 3D view the pads are narrow: keep the right one clear of the tool panel
            rightMargin: navViewBtn.checked ? parent.width - toolCol.x + 16 : 16
        }

        // a pad takes touches anywhere in its area: with the 3D view, keep the middle
        // free for the view's own gestures (pinch to zoom)
        LayoutItemProxy {
            target: leftPad
            Layout.fillHeight: true
            Layout.fillWidth: true
            Layout.preferredWidth: parent.width / 2
            Layout.maximumWidth: navViewBtn.checked ? parent.width * 0.3 : Number.POSITIVE_INFINITY
        }

        Item {
            Layout.fillWidth: true
            Layout.minimumWidth: 50
        }

        LayoutItemProxy {
            target: rightPad
            Layout.fillHeight: true
            Layout.fillWidth: true
            Layout.preferredWidth: parent.width / 2
            Layout.maximumWidth: navViewBtn.checked ? parent.width * 0.3 : Number.POSITIVE_INFINITY
        }

    }

    RowLayout {

        visible: layout.compact

        anchors {
            left: parent.left
            bottom: parent.bottom
            right: parent.right
            top: toolCol.bottom
            margins: 16
        }

        TabButton {
            text: MaterialSymbolNames.arrowBack
            font.family: MaterialSymbolNames.filledFont.font.family
            onClicked: padSwipe.decrementCurrentIndex()
            font.pointSize: 20
            z: -1
            enabled: padSwipe.currentIndex > 0
        }

        SwipeView {

            id: padSwipe

            interactive: false

            Layout.fillWidth: true
            Layout.fillHeight: true

            LayoutItemProxy {
                target: leftPad
                visible: padSwipe.currentIndex === 0
            }

            LayoutItemProxy {
                target: rightPad
                visible: padSwipe.currentIndex === 1
            }

        }

        TabButton {
            text: MaterialSymbolNames.arrowForward
            font.family: MaterialSymbolNames.filledFont.font.family
            font.pointSize: 20
            onClicked: padSwipe.incrementCurrentIndex()
            z: -1
            enabled: padSwipe.currentIndex + 1 < padSwipe.count
        }

    }

    VirtualPad {

        id: leftPad

        verticalOnly: !chkY.checked
        horizontalOnly: !chkX.checked

        side: 200

        onJoystickMoved: function (x, y) {
            vref[0] = y*maxLinearV
            vref[1] = -x*maxLinearV
            Joy.sendVref(currentTask, vref)
        }

    }

    VirtualPad {

        id: rightPad

        horizontalOnly: true

        side: 200

        onJoystickMoved: function(x, y) {
            vref[5] = -x*maxAngularV
            Joy.sendVref(currentTask, vref)
        }
    }

    Connections {
        // null (not the default, this page) until the gamepad is registered and loaded
        target: gamepadIfc?.gamepad ?? null

        function onAxisChanged(axis, value) {

            leftPad.setXY(chkY.checked * gamepadIfc.gamepad.axisLeftX,
                          chkX.checked * gamepadIfc.gamepad.axisLeftY)

            rightPad.setXY(gamepadIfc.gamepad.axisRightX, 0 * gamepadIfc.gamepad.axisRightY)
        }

        function onButtonUpChanged(value) {
            if(value) {
                maxSpeedLinearSpinBox.increase()
            }
        }

        function onButtonDownChanged(value) {
            if(value) {
                maxSpeedLinearSpinBox.decrease()
            }
        }

        function onButtonSelectChanged(value) {
            if(value) {
                chkY.checked = !chkY.checked
            }
        }
    }

    Timer {
        id: gamepadAutorepeatTimer
        interval: 100
        repeat: true
        running: gamepadIfc?.enabled ?? false

        onTriggered: {
            Joy.sendVref(currentTask, vref)
        }
    }

    Binding {
        target: gamepadIfc
        property: 'enabled'
        value: gamepadCtrlBtn.checked
    }

    Component.onCompleted:  {
        gamepadIfc = CommonProperties.gamepad.registerGamepad('joy')
        updateVideoSource()
        if(visible) padHintTimer.start()
    }
}

