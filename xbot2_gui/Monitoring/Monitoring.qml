import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Font
import Common
import Main
import ViewerQuick3D

import "Monitoring.js" as Logic
import "/qt/qml/Main/sharedData.js" as SharedData

MultiPaneResponsiveLayout {

    property ClientEndpoint client
    property Item robotViewer: loader.item
    enabled: client.robotConnected
    property bool isCurrentPage

    id: root
    property Item livePlot: CommonProperties.globalLivePlot
    property real vbatt
    property real iload

    // joints, set when the server's /info arrives (never before: see onFinalized)
    property list<string> jointNames

    // telemetry freshness: bars and values refresh at refreshHz from the
    // latest message; with no message for staleAfterMs they show '—'
    property real lastJointStateMs: 0
    property int staleAfterMs: 1000
    property int refreshHz: 10
    property bool stale: true

    // the joint whose values are shown
    property string currentJoint: jointNames.length > 0 ? jointNames[0] : ''

    // joint fault state from the server (joint_fault_state messages and
    // GET /joint_faults): joint name -> state, see joint_faults.py
    property var faultStates: ({})
    // robot time [s] of the latest fault state, and local time it arrived:
    // durations are computed in robot time (simulation time included)
    property real faultStamp: NaN
    property real faultRxMs: 0

    function applyFaultStates(joints, stamp, notify) {
        const s = Object.assign({}, faultStates)
        if(notify) {
            Logic.notifyFaults(s, joints ?? {})
        }
        for(const j of Object.keys(joints ?? {})) {
            s[j] = joints[j]
        }
        faultStates = s
        if(typeof stamp === 'number') {
            faultStamp = stamp
            faultRxMs = Date.now()
        }
    }

    function loadFaults() {
        if(!client.isFinalized) {
            return
        }
        // older servers have no such route: no fault state then
        client.doRequestAsync('GET', '/joint_faults', '', true)
            .then(res => applyFaultStates(res.joints, res.stamp, false))
            .catch(() => {})
    }

    function selectJoint(jName) {
        currentJoint = jName
    }

    function loadJoints() {
        if(client.isFinalized) {
            jointNames = SharedData.jointNames
            if(jointNames.indexOf(currentJoint) < 0) {
                currentJoint = jointNames.length > 0 ? jointNames[0] : ''
            }
            barPlot.selectedJoints = currentJoint !== '' ? [currentJoint] : []
        }
    }

    Component.onCompleted: {
        loadJoints()
        loadFaults()
    }

    // Bars, values and battery are refreshed from the message handler at most
    // every 1000/refreshHz ms, so they share the 3D view's frames instead of
    // adding their own. This timer only notices that messages stopped.
    property real _lastRefreshMs: 0

    function refreshIfDue(force) {
        const now = Date.now()
        if(!isCurrentPage || (!force && now - _lastRefreshMs < 1000 / refreshHz)) {
            return
        }
        _lastRefreshMs = now
        stale = _isStaleNow()
        if(stale) {
            return
        }
        const js = SharedData.latestJointState
        barPlot.refresh(js)
        jointState.refresh(js)
        vbatt = js.vbatt
        iload = js.ibatt
    }

    Timer {
        interval: 250
        repeat: true
        running: root.isCurrentPage
        onTriggered: root.stale = root._isStaleNow()
    }

    function _isStaleNow() {
        return lastJointStateMs <= 0 || Date.now() - lastJointStateMs > staleAfterMs
    }

    onIsCurrentPageChanged: {
        if(isCurrentPage) {
            // show the current state at once, not after the first tick
            refreshIfDue(true)
        }
    }

    Item {

        property string iconText: 'Telemetry'
        property string iconChar: MaterialSymbolNames.barchart

        id: leftRoot
        width: parent ? parent.width : 0

        readonly property bool narrow: width < 560

        ScrollView {

            id: scroll
            anchors.fill: parent
            contentWidth: availableWidth

            ColumnLayout {

                width: scroll.availableWidth
                spacing: 20

                // safety and filter, battery
                GridLayout {

                    id: safetyRow
                    // all on one row when the tiles get at least 100 px each
                    // next to the safety card (e.g. an 11" tablet)
                    readonly property bool oneRow: width >= jointDevice.implicitWidth + 2 * 100 + 2 * columnSpacing

                    Layout.fillWidth: true
                    columns: oneRow ? 3 : 2
                    columnSpacing: 8
                    rowSpacing: 8

                    JointDevice {
                        id: jointDevice
                        Layout.fillWidth: true
                        Layout.columnSpan: safetyRow.oneRow ? 1 : 2
                        Layout.preferredWidth: implicitWidth
                        Layout.alignment: Qt.AlignTop
                        onSetSafetyState: ok => Logic.setSafetyState(ok)
                        onSetFilterActive: ok => Logic.setFilterActive(ok)
                        onSetFilterCutoff: profile => Logic.setFilterProfile(profile)
                    }

                    Tile {
                        objectName: 'batteryTile'
                        Layout.fillWidth: true
                        Layout.preferredWidth: 100
                        label: 'Battery'
                        value: !root.stale && root.vbatt > 0 ? `${root.vbatt.toFixed(1)} V` : '–'
                        sub: 'voltage'
                    }

                    Tile {
                        label: 'Load'
                        Layout.fillWidth: true
                        Layout.preferredWidth: 100
                        value: !root.stale && root.vbatt > 0 ? `${root.iload.toFixed(1)} A` : '–'
                        sub: 'current'
                    }
                }

                Label {
                    objectName: 'staleNote'
                    visible: root.stale && root.jointNames.length > 0
                    text: root.lastJointStateMs > 0
                          ? `No joint states since ${new Date(root.lastJointStateMs).toLocaleTimeString(Qt.locale(), 'HH:mm:ss')}: values are not shown`
                          : 'Waiting for joint states'
                    color: CommonProperties.colors.statusWarn
                    wrapMode: Text.Wrap
                    Layout.fillWidth: true
                }

                CollapsibleSection {

                    title: 'Joints'
                    Layout.fillWidth: true

                    headerItems: [
                        ComboBox {
                            id: barPlotCombo
                            model: barPlot.fieldLabels
                            implicitContentWidthPolicy: ComboBox.WidestText
                            wheelEnabled: true
                        },
                        Label {
                            readonly property var f: barPlot.currentField
                            visible: !leftRoot.narrow && f !== null && f.unit !== ''
                            text: f ? f.unit : ''
                            font.pixelSize: 12
                            color: CommonProperties.colors.secondaryText
                        }
                    ]

                    JointBars {
                        id: barPlot
                        Layout.fillWidth: true
                        jointNames: root.jointNames
                        stale: root.stale
                        faultStates: root.faultStates
                        currentIndex: barPlotCombo.currentIndex
                        enableMultipleSelection: jointCommand.enableMultipleSelection

                        onJointClicked: jn => {
                            root.selectJoint(jn)
                            jointCommand.selectJoint(jn)
                        }

                        onSelectedJointsChanged: {
                            jointCommand.ctrlJoints = selectedJoints
                            if(loader.item) loader.item.selectedJoints = selectedJoints
                        }
                    }
                }

                CollapsibleSection {

                    title: root.currentJoint
                    Layout.fillWidth: true
                    visible: root.currentJoint !== ''

                    JointDetails {
                        id: jointState
                        Layout.fillWidth: true
                        jointName: root.currentJoint
                        jointNames: root.jointNames
                        stale: root.stale
                        faultState: root.faultStates[root.currentJoint] ?? null
                        faultStamp: root.faultStamp
                        faultRxMs: root.faultRxMs
                        onPlotAdded: (jName, fieldName) => Logic.addJointStateSeries(livePlot, jName, fieldName)
                    }
                }
            }
        }
    }

    component Tile: OutlinedCard {
        property string label
        property string value
        property string sub
        Layout.fillWidth: true
        Layout.preferredWidth: 2
        Layout.alignment: Qt.AlignTop
        padding: 12
        topPadding: 10
        bottomPadding: 10
        contentItem: ColumnLayout {
            spacing: 2
            Label { text: label; font.pixelSize: 12; color: CommonProperties.colors.secondaryText; elide: Text.ElideRight; Layout.fillWidth: true }
            Label { text: value; font.pixelSize: 20; font.weight: Font.Medium; elide: Text.ElideRight; Layout.fillWidth: true }
            Label { text: sub; font.pixelSize: 12; color: CommonProperties.colors.secondaryText; elide: Text.ElideRight; Layout.fillWidth: true }
        }
    }

    ColumnLayout {

        property string iconText: 'Control'
        property string iconChar: MaterialSymbolNames.box3d

        anchors.fill: parent
        spacing: 12

        Loader {

            id: loader
            width: parent.width
            asynchronous: true
            active: true

            Layout.fillWidth: true
            Layout.fillHeight: true
            Layout.preferredHeight: 200

            sourceComponent: RobotModelViewer {
                id: robotViewer
                objectName: 'robotViewer'
                client: root.client
                guiJointNames: root.jointNames
                color: Qt.transparent

                onJointClicked: function(jointName) {
                    root.selectJoint(jointName)
                }

                onSelectedJointsChanged: {
                    barPlot.selectedJoints = selectedJoints
                    jointCommand.ctrlJoints = selectedJoints
                }

                enableMultipleSelection: jointCommand.enableMultipleSelection
            }
        }

        JointCommandCard {
            id: jointCommand
            collapsed: true
            Layout.fillWidth: true
            client: root.client
            // the robot viewer loads asynchronously
            robotCmd: loader.item?.robotCmd ?? null
            onResetCmd: robotViewer?.resetCmd()
            onCmdChanged: if(robotViewer) robotViewer.showRobotCmd = true
            onJointRemoved: {
                barPlot.selectedJoints = ctrlJoints
                if(loader.item) loader.item.selectedJoints = ctrlJoints
            }
        }

        Gripper {
            collapsed: true
            Layout.fillWidth: true
            visible: gripperNames.length > 0
        }
    }

    Connections {

        target: client

        function onJointStateReceived(js) {
            Logic.jsCallback(js)
        }

        function onObjectReceived(obj) {
            Logic.objCallback(obj)
        }

        function onFinalized() {
            root.loadJoints()
            root.loadFaults()
        }
    }
}
