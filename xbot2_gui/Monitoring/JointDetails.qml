import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common
import Font
import "/qt/qml/Main/sharedData.js" as SharedData

// Every value of ONE joint, grouped, each with a button that adds it to Plot.
// Values come from refresh(js); while `stale` they read '—', so switching
// joint after the stream stopped never shows old numbers as current.
ColumnLayout {

    property string jointName
    property list<string> jointNames
    property bool stale: true

    // fault state of this joint from the server (see joint_faults.py), or null;
    // faultStamp is the robot time [s] of the latest fault state, received at
    // local time faultRxMs: ages and durations are in robot time
    property var faultState: null
    property real faultStamp: NaN
    property real faultRxMs: 0

    signal plotAdded(string jName, string fieldName)

    function refresh(js) {
        const i = jointNames.indexOf(jointName)
        if(!js || i < 0) {
            values = ({})
            return
        }
        const v = {}
        for(const g of groups) {
            for(const f of g.fields) {
                v[f.key] = js[f.key]?.[i]
            }
        }
        for(const aux of Object.keys(js.aux ?? {})) {
            v[aux] = js.aux[aux]?.[i]
        }
        values = v
        if(Object.keys(js.aux ?? {}).join() !== auxFields.join()) {
            auxFields = Object.keys(js.aux ?? {})
        }
    }

    // local time, ticking once a second while a fault is shown
    property real nowMs: Date.now()

    Timer {
        interval: 1000
        repeat: true
        running: root.visible && root.faultState !== null && root.faultState.last_report !== ''
        onTriggered: root.nowMs = Date.now()
    }

    function robotNow() {
        return isNaN(faultStamp) ? NaN : faultStamp + (Math.max(nowMs, faultRxMs) - faultRxMs) / 1000
    }

    function duration(sec) {
        if(isNaN(sec) || sec < 0) return '—'
        if(sec < 1) return `${Math.round(sec * 1000)} ms`
        if(sec < 60) return `${sec.toFixed(1)} s`
        if(sec < 3600) return `${Math.floor(sec / 60)} min ${Math.floor(sec % 60)} s`
        return `${Math.floor(sec / 3600)} h ${Math.floor(sec % 3600 / 60)} min`
    }

    // a fault time [s]: clock time if it is an epoch time, plus its age
    function faultTime(t) {
        if(t === null || t === undefined) return '—'
        const age = robotNow() - t
        const ago = isNaN(age) ? '' : ` · ${duration(Math.max(0, age))} ago`
        // simulation time is not an epoch time: age only
        if(t < 1e9) return isNaN(age) ? `${t.toFixed(3)} s` : duration(Math.max(0, age)) + ' ago'
        return new Date(t * 1000).toLocaleTimeString(Qt.locale(), 'HH:mm:ss.zzz') + ago
    }

    // how long the last fault was (or is still) active
    function faultDuration(f) {
        if(f.detected_at === null) return '—'
        return duration((f.active ? robotNow() : (f.cleared_at ?? NaN)) - f.detected_at)
    }

    function levelColor(level) {
        return level === 1 ? CommonProperties.colors.statusWarn
             : level >= 2 ? CommonProperties.colors.statusErr
             : CommonProperties.colors.statusOk
    }

    function text(key, precision) {
        const v = values[key]
        return stale || v === undefined || v === null || isNaN(v) ? '—' : Number(v).toFixed(precision)
    }

    //
    id: root
    spacing: 8

    property var values: ({})
    property list<string> auxFields

    readonly property var groups: [
        {title: 'Position', unit: 'rad', fields: [
            {key: 'posRef', label: 'Reference', precision: 3},
            {key: 'linkPos', label: 'Link', precision: 3},
            {key: 'motPos', label: 'Motor', precision: 3}]},
        {title: 'Velocity', unit: 'rad/s', fields: [
            {key: 'velRef', label: 'Reference', precision: 2},
            {key: 'linkVel', label: 'Link', precision: 2},
            {key: 'motVel', label: 'Motor', precision: 2}]},
        {title: 'Torque', unit: 'N·m', fields: [
            {key: 'torFfwd', label: 'Feed-forward', precision: 1},
            {key: 'torRef', label: 'Reference', precision: 1},
            {key: 'tor', label: 'Measured', precision: 1},
            {key: 'motTor', label: 'Motor', precision: 1}]},
        {title: 'Gains', unit: '', fields: [
            {key: 'k', label: 'Stiffness', precision: 0},
            {key: 'd', label: 'Damping', precision: 0}]},
        {title: 'Temperature', unit: '°C', fields: [
            {key: 'motorTemp', label: 'Motor', precision: 0},
            {key: 'driverTemp', label: 'Driver', precision: 0}]},
    ]

    onJointNameChanged: refresh(stale ? null : SharedData.latestJointState)
    onStaleChanged: if(stale) values = ({})

    MaterialSymbols {
        id: syms
    }

    component PlotButton: RoundButton {
        required property string field
        implicitWidth: 30
        implicitHeight: 30
        padding: 0
        topInset: 0
        bottomInset: 0
        leftInset: 0
        rightInset: 0
        text: MaterialSymbolNames.plotSmall
        font.family: syms.font.family
        font.pixelSize: 16
        ToolTip.visible: hovered
        ToolTip.delay: 600
        ToolTip.text: 'Add to Plot'
        onClicked: root.plotAdded(root.jointName, field)
    }

    // a label and its value, across the three columns of a Group
    component FaultRow: RowLayout {
        property alias label: flbl.text
        property alias value: fval.text
        spacing: 8
        Layout.fillWidth: true
        Layout.columnSpan: 3
        Label {
            id: flbl
            font.pixelSize: 13
            color: CommonProperties.colors.secondaryText
        }
        Label {
            id: fval
            objectName: 'faultValue_' + flbl.text
            font.pixelSize: 13
            horizontalAlignment: Text.AlignRight
            elide: Text.ElideLeft
            Layout.fillWidth: true
        }
    }

    component Group: Control {
        property string title
        default property alias rows: body.data
        Layout.fillWidth: true
        Layout.alignment: Qt.AlignTop
        padding: 10
        topPadding: 8
        background: Rectangle {
            color: CommonProperties.colors.cardBackground
            radius: 8
        }
        contentItem: ColumnLayout {
            spacing: 2
            Label {
                text: title
                font.pixelSize: 12
                font.weight: Font.Medium
                color: CommonProperties.colors.secondaryText
            }
            GridLayout {
                id: body
                columns: 3
                columnSpacing: 8
                rowSpacing: 0
                Layout.fillWidth: true
            }
        }
    }

    GridLayout {

        id: detailsGrid
        Layout.fillWidth: true
        columns: Math.max(1, Math.min(3, Math.floor((width + columnSpacing) / (190 + columnSpacing))))
        uniformCellWidths: true
        columnSpacing: 8
        rowSpacing: 8

        Repeater {
            model: root.groups
            delegate: Group {
                id: grp
                required property var modelData
                title: modelData.unit ? `${modelData.title} (${modelData.unit})` : modelData.title
                Repeater {
                    model: grp.modelData.fields
                    delegate: Item {
                        required property var modelData
                        // the three cells are moved into the group's grid;
                        // the empty wrapper stays out of the layout
                        visible: false
                        Label {
                            id: lbl
                            text: modelData.label
                            font.pixelSize: 13
                            color: CommonProperties.colors.secondaryText
                            Layout.fillWidth: true
                        }
                        Label {
                            id: val
                            objectName: 'jointValue_' + modelData.key
                            text: root.text(modelData.key, modelData.precision)
                            font.family: 'monospace'
                            font.pixelSize: 13
                            horizontalAlignment: Text.AlignRight
                            Layout.minimumWidth: 64
                        }
                        PlotButton {
                            id: btn
                            field: modelData.key
                        }
                        Component.onCompleted: {
                            const grid = parent
                            for(const c of [lbl, val, btn]) c.parent = grid
                        }
                    }
                }
            }
        }

        Group {
            id: faultGroup
            // the fault state of this joint, null if the server sends none
            readonly property var f: root.faultState
            // a fault was reported: its lifecycle is shown
            readonly property bool hasLast: f !== null && f.last_report !== ''
            title: 'Fault'
            visible: f !== null
            objectName: 'faultGroup'
            Layout.columnSpan: detailsGrid.columns

            Label {
                readonly property var f: faultGroup.f
                objectName: 'faultStatus'
                text: f === null ? ''
                      : f.active ? (f.level === 1 ? 'Warning: ' : 'Error: ') + f.report
                      : f.last_report !== '' ? 'Cleared: ' + f.last_report
                      : 'No fault reported'
                color: f === null ? palette.text
                       : f.active ? root.levelColor(f.level)
                       : f.last_report !== '' ? CommonProperties.colors.secondaryText
                       : CommonProperties.colors.statusOk
                font.pixelSize: 13
                font.weight: f?.active ? Font.Medium : Font.Normal
                wrapMode: Text.Wrap
                Layout.fillWidth: true
                Layout.columnSpan: 3
            }

            // fixed rows: only their texts follow the clock, nothing is
            // created or destroyed while a fault is shown
            FaultRow {
                label: 'Detected'
                value: faultGroup.hasLast ? root.faultTime(faultGroup.f.detected_at) : ''
                visible: faultGroup.hasLast
            }
            FaultRow {
                label: 'Cleared'
                value: faultGroup.hasLast ? root.faultTime(faultGroup.f.cleared_at) : ''
                visible: faultGroup.hasLast && !faultGroup.f.active
            }
            FaultRow {
                label: faultGroup.f?.active ? 'Active for' : 'Lasted'
                value: faultGroup.hasLast ? root.faultDuration(faultGroup.f) : ''
                visible: faultGroup.hasLast
            }
            FaultRow {
                label: 'Chattering'
                value: `${faultGroup.f?.chatter_count} times`
                visible: faultGroup.hasLast && faultGroup.f.chatter_count !== null
            }
            FaultRow {
                label: 'Occurrences'
                value: `${faultGroup.f?.occurrence_count}`
                visible: faultGroup.hasLast && faultGroup.f.occurrence_count !== null
            }
        }

        Group {
            title: 'Auxiliary'
            visible: root.auxFields.length > 0
            Repeater {
                model: root.auxFields
                delegate: Item {
                    required property string modelData
                    visible: false
                    Label { id: albl; text: modelData; font.pixelSize: 13; color: CommonProperties.colors.secondaryText; Layout.fillWidth: true }
                    Label { id: aval; text: root.text(modelData, 2); font.family: 'monospace'; font.pixelSize: 13; horizontalAlignment: Text.AlignRight; Layout.minimumWidth: 64 }
                    PlotButton { id: abtn; field: modelData }
                    Component.onCompleted: {
                        const grid = parent
                        for(const c of [albl, aval, abtn]) c.parent = grid
                    }
                }
            }
        }
    }
}
