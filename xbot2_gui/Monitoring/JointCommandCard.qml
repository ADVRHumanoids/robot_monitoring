import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common
import Main
import ViewerQuick3D
import "/qt/qml/Main/sharedData.js" as SharedData

import "JointCommand.js" as Logic

Card1 {

    property ClientEndpoint client
    property RobotModelNode robotCmd
    signal resetCmd()
    signal cmdChanged()
    signal jointRemoved()
    property list<string> ctrlJoints: SharedData.jointNames.length > 0 ? [SharedData.jointNames[0]] : []
    property alias activeCtrl: ctrlCombo.currentText
    property alias enableMultipleSelection: multiJointChk.checked

    function selectJoint(jName) {
        if(multiJointChk.checked) {
            ctrlJoints.push(jName)
            ctrlJoints = [...new Set(ctrlJoints)]
        }
        else {
            ctrlJoints = [jName]
        }
    }

    function removeJoint(jName) {
        ctrlJoints = ctrlJoints.filter(n => n !== jName)
        jointRemoved()
    }

    // Goals set with the slider for joints no longer selected, kept until
    // sent, reset or the mode changes: {jointName: value}. Trajectory modes only.
    property var savedGoals: ({})
    readonly property var savedNames: Object.keys(savedGoals)
    readonly property bool trajectoryMode: !continuousPublishMode
    // the slider was moved (or typed) since the current joints were selected
    property bool sliderDirty: false
    property list<string> _activeJoints

    function dropGoal(jName) {
        const g = Object.assign({}, savedGoals)
        delete g[jName]
        savedGoals = g
        showGoals()
    }

    function clearGoals() {
        savedGoals = ({})
        sliderDirty = false
    }

    // goals sent by Send: the saved ones, then the selected joints at the slider
    function goalsToSend() {
        const g = Object.assign({}, savedGoals)
        for(const j of ctrlJoints) {
            if(sliderDirty || !(j in g)) g[j] = slider.value
        }
        return g
    }

    // the command ghost in the 3D view shows every goal
    function showGoals() {
        if(!robotCmd || activeCtrl !== 'Position') return
        // a hidden ghost has not followed the robot: start from the current
        // reference, or the joints not commanded show a stale pose
        if(!robotCmd.visible) resetCmd()
        const q = [...robotCmd.q]
        const g = savedGoals
        for(const j of Object.keys(g)) {
            const i = robotCmd.jointNames.indexOf(j)
            if(i >= 0) q[i] = g[j]
        }
        if(sliderDirty) {
            for(const j of ctrlJoints) {
                const i = robotCmd.jointNames.indexOf(j)
                if(i >= 0) q[i] = slider.value
            }
        }
        robotCmd.q = q
        if(Object.keys(g).length > 0 || sliderDirty) cmdChanged()
    }


    // private
    id: root
    name: 'Joint Command'
    property bool continuousPublishMode: activeCtrl === 'Velocity' || activeCtrl === 'Effort'
    property bool rosCtrlRunning: true
    property bool rosCtrlStarting: false
    property string rosCtrlName: 'ros_control'
    configurable: true

    onCtrlJointsChanged: {
        // keep the goal set for the joints just left
        if(trajectoryMode && sliderDirty && _activeJoints.length > 0) {
            const g = Object.assign({}, savedGoals)
            for(const j of _activeJoints) g[j] = slider.value
            savedGoals = g
        }
        _activeJoints = ctrlJoints
        // a joint with a saved goal brings it back to the slider
        const back = ctrlJoints.length > 0 && ctrlJoints.every(j => j in savedGoals)
        const value = back ? savedGoals[ctrlJoints[0]] : null
        if(back) {
            const g = Object.assign({}, savedGoals)
            for(const j of ctrlJoints) delete g[j]
            savedGoals = g
        }
        sliderDirty = back
        Qt.callLater( () => {
                         const v = value !== null ? value
                                 : Logic.currentValue(root.ctrlJoints, root.activeCtrl)
                         // no joint state yet, or no joint selected: leave the slider
                         if(v !== undefined && !isNaN(v)) slider.value = v
                         root.showGoals()
                     })
        root.resetCmd()
    }

    function modeChanged() {
        clearGoals()
        _activeJoints = []
        ctrlJointsChanged()
    }

    toolButtons: [
        ComboBox {
            id: ctrlCombo
            model: Logic.cmdFieldsLong
            onCurrentIndexChanged: root.modeChanged()
        }
    ]

    frontItem: GridLayout {

        id: ctrlGrid

        anchors.fill: parent

        columns: 2

        columnSpacing: 16
        rowSpacing: 8

        FramedControl {
            visible: !rosCtrlRunning && jointDevice.jointActive
            Layout.columnSpan: 2
            Layout.fillWidth: true
            text: 'Enable'
            subtext: 'The ROS control plugin is not running. Commands are not available.'
            Button {
                id: rosCtrlEnableBtn
                text: 'Enable'
                onClicked: Logic.enableControl()
                visible: !rosCtrlStarting
            }
            BusyIndicator {
                running: true
                visible: rosCtrlStarting
                Layout.preferredHeight: rosCtrlEnableBtn.implicitHeight
            }

        }


        FramedControl {

            text: root.ctrlJoints.length > 0 ? 'Selected joints' : 'No joint selected'
            Layout.columnSpan: 2
            horizontal:  false
            Layout.fillWidth: true

            // frameBackground: Rectangle {
            //     color: Qt.rgba(1, 1, 1, 0.025)
            //     border.width: 0
            //     radius: 4
            // }

            Flow {
                spacing: 4
                Layout.fillWidth: true

                Repeater {
                    id: jointRepeater
                    model: root.ctrlJoints
                    // as tall as the buttons beside it, its pill drawn inside
                    // the same insets, so pills and buttons line up in the Flow
                    Label {
                        leftPadding: 10
                        rightPadding: 10
                        height: selectAllBtn.implicitHeight
                        verticalAlignment: Text.AlignVCenter
                        text: modelData
                        font.pixelSize: 13
                        color: CommonProperties.colors.accent
                        background: Item {
                            Rectangle {
                                y: selectAllBtn.topInset
                                width: parent.width
                                height: parent.height - selectAllBtn.topInset - selectAllBtn.bottomInset
                                color: Qt.rgba(CommonProperties.colors.accent.r, CommonProperties.colors.accent.g,
                                               CommonProperties.colors.accent.b, 0.18)
                                radius: 8
                            }
                        }
                        MouseArea {
                            anchors.fill: parent
                            onClicked: root.removeJoint(modelData)
                        }
                    }
                }

                Button {
                    id: selectAllBtn
                    text: 'Select all'
                    visible: jointRepeater.count < SharedData.jointNames.length
                    onClicked: root.ctrlJoints = SharedData.jointNames
                }

                Button {
                    id: clearBtn
                    text: 'Clear'
                    visible: jointRepeater.count > 1
                    onClicked: {root.ctrlJoints = []; root.jointRemoved()}
                }
            }

        }



        RowLayout {

            visible: jointDevice.jointActive

            Layout.fillWidth: true
            Layout.columnSpan: 2


            Slider {
                enabled: root.ctrlJoints.length > 0
                Layout.fillWidth: true
                id: slider
                objectName: 'jogSlider'

                onMoved: {
                    root.sliderDirty = true
                    if(root.activeCtrl === 'Position') {
                        root.showGoals()
                    }
                }
                from: Logic.sliderRange(root.ctrlJoints, root.activeCtrl)[0]
                to: Logic.sliderRange(root.ctrlJoints, root.activeCtrl)[1]

                Slider {
                    id: stateSlider
                    anchors.fill: parent
                    enabled: false
                    opacity: trjCmdBtn.running || root.continuousPublishMode ? 0.8 : 0.0
                    from: parent.from
                    to: parent.to
                    background.opacity: 0

                    Rectangle {
                        height: parent.handle.height * 1.333
                        width: height
                        radius: height / 2
                        anchors.centerIn: parent.handle
                        // the style's handle may have no color property
                        color: parent.handle.color ?? palette.highlight
                    }

                    // animate opacity
                    Behavior on opacity {
                        NumberAnimation {
                            duration: 200
                        }
                    }
                }

            }

            TextField {
                enabled: root.ctrlJoints.length > 0
                id: sliderLabel
                objectName: 'jogValue'
                text: slider.value.toFixed(2)
                onEditingFinished: {
                    slider.value = parseFloat(text)
                    root.sliderDirty = true
                    root.showGoals()
                }
            }

        }

        // goals kept from joints selected before, sent together with this one
        ColumnLayout {
            objectName: 'savedGoals'
            visible: jointDevice.jointActive && root.trajectoryMode && root.savedNames.length > 0
            Layout.columnSpan: 2
            Layout.fillWidth: true
            spacing: 4

            Label {
                text: 'Saved goals · kept when you select another joint, sent together'
                font.pixelSize: 12
                color: CommonProperties.colors.secondaryText
                wrapMode: Text.Wrap
                Layout.fillWidth: true
            }

            Flow {
                spacing: 6
                Layout.fillWidth: true
                Repeater {
                    model: root.savedNames
                    Control {
                        required property string modelData
                        objectName: 'savedGoal_' + modelData
                        leftPadding: 10
                        rightPadding: 4
                        topPadding: 2
                        bottomPadding: 2
                        background: Rectangle {
                            color: Qt.rgba(1, 1, 1, 0.08)
                            radius: 8
                        }
                        contentItem: RowLayout {
                            spacing: 6
                            Label {
                                text: modelData
                                font.pixelSize: 13
                            }
                            Label {
                                text: (root.savedGoals[modelData] ?? 0).toFixed(2)
                                font.family: 'monospace'
                                font.pixelSize: 13
                                color: CommonProperties.colors.accent
                            }
                            RoundButton {
                                text: '\u00d7'
                                implicitWidth: 28
                                implicitHeight: 28
                                padding: 0
                                topInset: 0
                                bottomInset: 0
                                leftInset: 0
                                rightInset: 0
                                ToolTip.visible: hovered
                                ToolTip.text: 'Drop this goal'
                                onClicked: root.dropGoal(modelData)
                            }
                        }
                    }
                }
            }
        }

        Button {
            id: trjCmdBtn
            visible: jointDevice.jointActive
            property bool running: false
            enabled: root.ctrlJoints.length > 0
            Layout.columnSpan: 1
            Layout.fillWidth: true
            highlighted: !running
            readonly property int goalCount: root.trajectoryMode ? Object.keys(root.goalsToSend()).length : root.ctrlJoints.length
            text: running ? 'Stop'
                 : root.trajectoryMode && root.savedNames.length > 0 ? `Send ${goalCount} goals · ${trjTimeSpin.value} s`
                 : 'Send'
            onPressed: {
                if(root.continuousPublishMode) {
                    velTorTimer.start()
                }
            }

            onReleased: {

                if(root.continuousPublishMode) {
                    velTorTimer.stop()
                    return
                }

                if(running) {
                    Logic.stopCommand()
                }
                else {
                    running = true
                    const goals = root.goalsToSend()
                    Logic.sendCommand(Object.keys(goals),
                                      root.activeCtrl,
                                      Object.values(goals),
                                      trjTimeSpin.value)
                }
            }
        }

        Button {
            visible: jointDevice.jointActive
            enabled: root.ctrlJoints.length > 0
            Layout.columnSpan: 1
            Layout.fillWidth: true
            text: 'Reset'
            onReleased: {
                root.clearGoals()
                root._activeJoints = []
                root.ctrlJointsChanged()
            }
        }

        FramedControl {

            visible: !jointDevice.jointActive
            Layout.columnSpan: 2
            Layout.fillWidth: true
            text: 'Motor control'
            subtext: 'Start or stop all selected motors           '


            DelayButton {
                enabled: root.ctrlJoints.length > 0
                text: 'Stop'
                Layout.fillWidth: true
                onActivated: {
                    progress = 0;
                    Logic.stopMotor();
                }
                delay: 333
            }

            DelayButton {
                enabled: root.ctrlJoints.length > 0
                text: 'Start'
                Layout.fillWidth: true
                onActivated: {
                    progress = 0;
                    Logic.startMotor()
                }
                delay: 333
            }

        }

        FramedControl {

            Layout.columnSpan: 2
            Layout.fillWidth: true
            visible: !jointDevice.jointActive
            text: 'Brake control'
            subtext: 'Engage or release all selected brakes '


            DelayButton {
                enabled: root.ctrlJoints.length > 0
                text: 'Engage'
                Layout.fillWidth: true
                onActivated: {
                    progress = 0;
                    Logic.engageBrake()
                }
                delay: 333
            }

            DelayButton {
                enabled: root.ctrlJoints.length > 0
                text: 'Release'
                Layout.fillWidth: true
                onActivated: {
                    progress = 0;
                    Logic.releaseBrake()
                }
                delay: 333
            }

        }


        Item {
            Layout.fillHeight: true
        }

        Timer {
            id: velTorTimer
            interval: 20
            repeat: true
            onTriggered: {
                Logic.sendContinuousCommand(root.ctrlJoints,
                                            root.activeCtrl,
                                            slider.value)
            }
        }

        Timer {
            interval: 16
            running: stateSlider.opacity > 0
            repeat: true
            onTriggered: {
                stateSlider.value = Logic.currentRef(root.ctrlJoints, root.activeCtrl)
            }
        }
    }

    backItem: Control {

        anchors.fill: parent

        contentItem: GridLayout {

            columns: 1

            columnSpacing: 6
            rowSpacing: 6

            FramedControl {
                Layout.fillWidth: true
                text: 'Trajectory time'
                subtext: 'Adjust the interpolation time for all commands'

                SpinBox {
                    id: trjTimeSpin
                    from: 1
                    to: 20
                    value: 5
                }

            }

            FramedControl {
                Layout.fillWidth: true
                text: 'Multiple joints'
                subtext: 'Allow to select multiple joints at once'

                CheckBox {
                    id: multiJointChk
                    checked: false
                    text: ''
                }
            }
        }

    }

    Connections {
        target: client
        function onPluginStatMessageReceived(status) {
            try {
                root.rosCtrlRunning = status[rosCtrlName].state === 'Running'
                root.rosCtrlStarting = status[rosCtrlName].state === 'Starting'
            }catch(e) {
                rosCtrlName = 'ros_ctrl'
            }
        }
    }
}
