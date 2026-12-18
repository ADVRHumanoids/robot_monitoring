import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common
import "/qt/qml/Main/sharedData.js" as SharedData

// One value of every joint as a horizontal bar, in columns.
// The owner calls refresh(js) at a low rate: bars do not redraw per message.
Item {

    // joints shown, set once the server's /info has arrived
    property list<string> jointNames
    // joints highlighted (selection shared with the 3D view and the command card)
    property list<string> selectedJoints
    property bool enableMultipleSelection: false
    // no recent joint state: bars are dimmed, values unknown
    property bool stale: true
    // joint fault state (joint name -> state, see Monitoring.qml): rows of
    // joints with an active fault are flagged, in the color of its level
    property var faultStates: ({})

    // fields to choose from: {fieldName, refName, label, unit, min[], max[]}
    property var fields: []
    property int currentIndex: 0
    readonly property var currentField: fields.length > 0 ? fields[Math.min(currentIndex, fields.length - 1)] : null
    readonly property var fieldLabels: fields.map(f => f.label)

    signal jointClicked(string jointName)

    function refresh(js) {
        const f = currentField
        if(!js || !f) {
            return
        }
        const values = js[f.fieldName] ?? js.aux?.[f.fieldName]
        const refs = f.refName !== '' ? js[f.refName] : undefined
        const motor = js.motorStatus?.length > 0 ? js.motorStatus : undefined
        const brake = js.brakeStatus?.length > 0 ? js.brakeStatus : undefined
        for(let i = 0; i < rows.count; i++) {
            const row = rows.itemAt(i)
            if(!row) continue
            row.value = values?.[i] ?? NaN
            row.valueRef = refs?.[i] ?? NaN
            row.motorStatus = motor ? motor[i] : -1
            row.brake = brake ? !!brake[i] : false
        }
    }

    function addAuxType(aux) {
        if(fields.some(f => f.fieldName === aux)) {
            return
        }
        const n = jointNames.length
        fields = fields.concat([{fieldName: aux, refName: '', label: aux, unit: '',
                                 min: Array(n).fill(-50), max: Array(n).fill(50)}])
    }

    function buildFields() {
        const n = jointNames.length
        const fill = v => Array(n).fill(v)
        const neg = a => a.map(x => -x)
        const third = a => a.map(x => x / 3)
        fields = [
            {fieldName: 'linkPos', refName: 'posRef', label: 'Link position', unit: 'rad', min: SharedData.qmin, max: SharedData.qmax},
            {fieldName: 'motPos', refName: 'posRef', label: 'Motor position', unit: 'rad', min: SharedData.qmin, max: SharedData.qmax},
            {fieldName: 'linkVel', refName: 'velRef', label: 'Link velocity', unit: 'rad/s', min: neg(SharedData.vmax), max: SharedData.vmax},
            {fieldName: 'motVel', refName: 'velRef', label: 'Motor velocity', unit: 'rad/s', min: neg(SharedData.vmax), max: SharedData.vmax},
            {fieldName: 'tor', refName: 'torRef', label: 'Torque', unit: 'N·m', min: neg(third(SharedData.taumax)), max: third(SharedData.taumax)},
            {fieldName: 'motTor', refName: 'torRef', label: 'Motor torque', unit: 'N·m', min: neg(third(SharedData.taumax)), max: third(SharedData.taumax)},
            {fieldName: 'motorTemp', refName: '', label: 'Motor temperature', unit: '°C', min: fill(20), max: fill(80)},
            {fieldName: 'driverTemp', refName: '', label: 'Driver temperature', unit: '°C', min: fill(20), max: fill(80)},
            {fieldName: 'k', refName: '', label: 'Stiffness', unit: '', min: fill(0), max: fill(5000)},
            {fieldName: 'd', refName: '', label: 'Damping', unit: '', min: fill(0), max: fill(100)},
        ]
    }

    onJointNamesChanged: buildFields()
    onCurrentIndexChanged: refresh(SharedData.latestJointState)

    //
    id: root
    implicitHeight: grid.implicitHeight

    readonly property int minColumnWidth: 260

    component Row: Item {

        id: row

        required property int index
        required property string modelData
        property real value: NaN
        property real valueRef: NaN
        property int motorStatus: -1
        property bool brake: false
        readonly property var faultState: root.faultStates[modelData] ?? null
        readonly property bool faulted: faultState?.active ?? false
        readonly property color faultColor: faultState?.active && faultState.level === 1
                                            ? CommonProperties.colors.statusWarn
                                            : CommonProperties.colors.statusErr
        readonly property bool selected: root.selectedJoints.indexOf(modelData) >= 0
        readonly property real lo: root.currentField?.min?.[index] ?? -1
        readonly property real hi: root.currentField?.max?.[index] ?? 1

        function frac(v) {
            return hi > lo ? Math.max(0, Math.min(1, (v - lo) / (hi - lo))) : 0.5
        }

        // bitmask: w sod qs ve f oe so rtso
        readonly property string motorKind: motorStatus < 0 ? ''
                                          : (motorStatus & 0x4) ? 'ok'
                                          : !(motorStatus & 0x1) ? 'warn'
                                          : (motorStatus & 0x8) ? 'err' : 'off'

        Layout.fillWidth: true
        implicitHeight: 26
        objectName: 'jointBar_' + modelData

        Rectangle {
            anchors.fill: parent
            radius: 6
            color: row.selected ? Qt.rgba(CommonProperties.colors.accent.r, CommonProperties.colors.accent.g,
                                          CommonProperties.colors.accent.b, 0.16)
                                : hover.hovered ? Qt.rgba(1, 1, 1, 0.05) : 'transparent'
            border.width: row.faulted ? 1 : 0
            border.color: row.faultColor
        }

        RowLayout {
            anchors.fill: parent
            anchors.leftMargin: 6
            anchors.rightMargin: 6
            spacing: 8

            // motor status dot; with the brake engaged, a "B" badge in the
            // same color. The slot is as wide either way: names stay aligned
            Item {
                visible: row.motorKind !== '' || row.brake
                implicitWidth: 14
                implicitHeight: 14

                Rectangle {
                    objectName: row.brake ? 'brake_' + row.modelData : ''
                    anchors.centerIn: parent
                    width: row.brake ? 14 : 8
                    height: width
                    radius: width / 2
                    color: row.motorKind !== '' ? CommonProperties.colors.statusColor(row.motorKind)
                                                : CommonProperties.colors.secondaryText

                    Label {
                        visible: row.brake
                        anchors.centerIn: parent
                        text: 'B'
                        font.pixelSize: 10
                        font.weight: Font.Bold
                        color: '#1c1b1f'
                    }
                }

                HoverHandler { id: brakeHover; enabled: row.brake }
                ToolTip.visible: row.brake && brakeHover.hovered
                ToolTip.delay: 400
                ToolTip.text: 'Brake engaged'
            }

            Label {
                text: row.modelData
                font.pixelSize: 12
                color: row.faulted ? row.faultColor : palette.text
                elide: Text.ElideRight
                Layout.preferredWidth: 96
            }

            // track, fill from the base value, reference tick
            Item {
                id: track
                Layout.fillWidth: true
                implicitHeight: 12
                opacity: root.stale ? 0.35 : 1

                readonly property real base: row.lo > 0 ? row.lo : row.hi < 0 ? row.hi : 0

                Rectangle {
                    anchors.verticalCenter: parent.verticalCenter
                    width: parent.width
                    height: 8
                    radius: 4
                    color: Qt.rgba(1, 1, 1, 0.07)
                }

                Rectangle {
                    readonly property real a: row.frac(track.base) * track.width
                    readonly property real b: isNaN(row.value) ? a : row.frac(row.value) * track.width
                    x: Math.min(a, b)
                    width: Math.max(2, Math.abs(b - a))
                    anchors.verticalCenter: parent.verticalCenter
                    height: 8
                    radius: 4
                    color: row.selected ? CommonProperties.colors.accent
                                        : Qt.rgba(CommonProperties.colors.accent.r, CommonProperties.colors.accent.g,
                                                  CommonProperties.colors.accent.b, 0.5)
                }

                Rectangle {
                    // zero (base) line
                    x: row.frac(track.base) * track.width
                    width: 1
                    height: parent.height
                    color: Qt.rgba(1, 1, 1, 0.25)
                }

                Rectangle {
                    // reference
                    visible: !isNaN(row.valueRef)
                    x: row.frac(row.valueRef) * track.width - 1
                    width: 2
                    height: parent.height
                    radius: 1
                    color: CommonProperties.colors.secondaryText
                }
            }

            Label {
                text: root.stale || isNaN(row.value) ? '—' : row.value.toFixed(2)
                font.family: 'monospace'
                font.pixelSize: 12
                horizontalAlignment: Text.AlignRight
                Layout.preferredWidth: 52
                color: root.stale ? CommonProperties.colors.secondaryText : palette.text
            }
        }

        HoverHandler {
            id: hover
            cursorShape: Qt.PointingHandCursor
        }

        TapHandler {
            onTapped: {
                const jn = row.modelData
                root.jointClicked(jn)
                if(root.selectedJoints.indexOf(jn) < 0) {
                    root.selectedJoints = root.enableMultipleSelection ? root.selectedJoints.concat([jn]) : [jn]
                }
                else if(root.enableMultipleSelection) {
                    root.selectedJoints = root.selectedJoints.filter(n => n !== jn)
                }
            }
        }

        ToolTip.visible: hover.hovered && !isNaN(row.valueRef) && !root.stale
        ToolTip.delay: 600
        ToolTip.text: `${modelData}: ${isNaN(value) ? '—' : value.toFixed(3)}, reference ${valueRef.toFixed(3)} ${root.currentField?.unit ?? ''}`
    }

    GridLayout {
        id: grid
        anchors.left: parent.left
        anchors.right: parent.right
        flow: GridLayout.TopToBottom
        columns: Math.max(1, Math.floor((root.width + columnSpacing) / (root.minColumnWidth + columnSpacing)))
        rows: Math.max(1, Math.ceil(root.jointNames.length / columns))
        rowSpacing: 0
        columnSpacing: 16

        Repeater {
            id: rows
            model: root.jointNames
            delegate: Row {}
        }
    }
}
