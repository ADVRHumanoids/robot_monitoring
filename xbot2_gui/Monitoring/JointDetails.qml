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

    function setFaultCode(jName, faultCode) {
        if(faultCode === '') {
            return
        }
        const f = Object.assign({}, faults)
        f[jName] = {code: faultCode, at: new Date()}
        faults = f
    }

    function text(key, precision) {
        const v = values[key]
        return stale || v === undefined || v === null || isNaN(v) ? '—' : Number(v).toFixed(precision)
    }

    //
    id: root
    spacing: 8

    property var values: ({})
    property var faults: ({})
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
            title: 'Fault'
            Label {
                readonly property var f: root.faults[root.jointName]
                // values changes on every refresh, so this is re-checked at 10 Hz
                readonly property bool recent: root.values !== null && f !== undefined && (Date.now() - f.at.getTime()) < 2000 && !root.stale
                text: f === undefined ? 'No fault reported'
                      : recent ? f.code
                      : `Last: ${f.code} at ${f.at.toLocaleTimeString(Qt.locale(), 'HH:mm:ss')}`
                color: recent ? CommonProperties.colors.statusErr
                              : f === undefined ? CommonProperties.colors.statusOk
                              : CommonProperties.colors.secondaryText
                font.pixelSize: 13
                wrapMode: Text.Wrap
                Layout.fillWidth: true
                Layout.columnSpan: 3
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
