import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts

import Common
import Font

import "Status.js" as S

// One process: a compact card that expands in place to show its details.
// `proc` is an entry of client.system.processes.
OutlinedCard {

    required property var proc
    property bool expanded: false
    property bool muted: false
    property bool showConsoleButton: false
    // the start options chosen for it, kept by the list (rows are recreated
    // when a process moves to another section)
    property var optionValues: ({})
    // name -> launcher status, for the dependencies
    property var statusOf: function(name) { return '' }

    signal toggleRequested()
    signal startRequested()
    signal stopRequested()
    signal killRequested()
    signal muteToggled()
    signal showInConsoleRequested()
    signal editRequested()
    signal deleteRequested()
    signal optionsEdited(var values)

    readonly property bool active: S.processActive(proc.status)
    readonly property bool reachable: proc.status !== 'unknown' && proc.status !== ''
    readonly property bool hasOptions: Object.keys(proc.options ?? {}).length > 0

    //
    id: root

    objectName: 'process:' + proc.name
    status: S.processBorder(proc.status)
    padding: 0
    topPadding: 0
    bottomPadding: 0

    function needsText() {
        return (proc.depends ?? []).map(d => {
            const st = root.statusOf(d)
            const color = CommonProperties.colors.statusColor(S.processKind(st))
            return `${d} <font color="${color}">${S.processStateText(st)}</font>`
        }).join(', ')
    }

    MaterialSymbols {
        id: syms
    }

    contentItem: ColumnLayout {

        spacing: 0

        // header, always visible; tapping it expands
        Item {

            Layout.fillWidth: true
            implicitHeight: Math.max(52, headerRow.implicitHeight + 8)

            TapHandler {
                onTapped: root.toggleRequested()
            }

            HoverHandler {
                cursorShape: Qt.PointingHandCursor
            }

            RowLayout {

                id: headerRow
                anchors { fill: parent; leftMargin: 14; rightMargin: 4 }
                spacing: 10

                StatusDot {
                    kind: S.processKind(root.proc.status)
                    busy: S.processBusy(root.proc.status)
                }

                ColumnLayout {
                    spacing: 0
                    Layout.fillWidth: true

                    Label {
                        text: root.proc.name
                        font.pixelSize: 14
                        font.weight: Font.Medium
                        elide: Text.ElideRight
                        Layout.fillWidth: true
                    }

                    Label {
                        text: S.processSubtitle(root.proc)
                        font.pixelSize: 12
                        color: root.proc.status === 'Killed' ? CommonProperties.colors.statusErr
                                                             : CommonProperties.colors.secondaryText
                        // a failure's exit code and time must show in a half-width
                        // row: two lines; the rest elides (the details have it)
                        wrapMode: root.proc.status === 'Killed' ? Text.Wrap : Text.NoWrap
                        maximumLineCount: 2
                        elide: Text.ElideRight
                        Layout.fillWidth: true
                    }
                }

                Label {
                    visible: root.muted
                    text: MaterialSymbolNames.volumeOff
                    font.family: syms.font.family
                    font.pixelSize: 18
                    color: CommonProperties.colors.secondaryText
                    Accessible.name: 'Muted'
                }

                SmallToolButton {
                    glyph: root.active ? MaterialSymbolNames.stop : MaterialSymbolNames.play
                    glyphFilled: true
                    glyphSize: 30
                    glyphColor: root.active ? CommonProperties.colors.statusErr
                                            : CommonProperties.colors.statusOk
                    tip: (root.active ? 'Stop ' : 'Start ') + root.proc.name
                    enabled: root.reachable && root.proc.status !== 'Killing'
                    onClicked: root.active ? root.stopRequested() : root.startRequested()
                }

                SmallToolButton {
                    glyph: root.expanded ? MaterialSymbolNames.expandLess : MaterialSymbolNames.expandMore
                    tip: (root.expanded ? 'Hide details of ' : 'Show details of ') + root.proc.name
                    onClicked: root.toggleRequested()
                }
            }
        }

        // details
        ColumnLayout {

            visible: root.expanded
            spacing: 12
            Layout.fillWidth: true
            Layout.leftMargin: 36
            Layout.rightMargin: 14
            Layout.bottomMargin: 12

            GridLayout {
                columns: 2
                columnSpacing: 12
                rowSpacing: 4
                Layout.fillWidth: true

                Label {
                    visible: S.sinceText(root.proc) !== ''
                    text: 'Status'
                    font.pixelSize: 12
                }
                Label {
                    visible: S.sinceText(root.proc) !== ''
                    text: S.sinceText(root.proc)
                    font.pixelSize: 12
                    color: CommonProperties.colors.secondaryText
                    Layout.fillWidth: true
                }

                Label { text: 'Machine'; font.pixelSize: 12 }
                Label {
                    text: root.proc.machine + (root.proc.docker ? ` (container ${root.proc.docker})` : '')
                    font.pixelSize: 12
                    color: CommonProperties.colors.secondaryText
                    wrapMode: Text.Wrap
                    Layout.fillWidth: true
                }

                Label { text: 'Command'; font.pixelSize: 12; Layout.alignment: Qt.AlignTop }
                Label {
                    text: root.proc.cmd
                    font.pixelSize: 12
                    font.family: 'monospace'
                    color: CommonProperties.colors.secondaryText
                    wrapMode: Text.WrapAnywhere
                    Layout.fillWidth: true
                }

                Label {
                    visible: (root.proc.depends ?? []).length > 0
                    text: 'Needs'
                    font.pixelSize: 12
                }
                Label {
                    visible: (root.proc.depends ?? []).length > 0
                    text: root.needsText()
                    textFormat: Text.StyledText
                    font.pixelSize: 12
                    color: CommonProperties.colors.secondaryText
                    wrapMode: Text.Wrap
                    Layout.fillWidth: true
                }
            }

            // start options, chosen while stopped
            ColumnLayout {
                visible: root.hasOptions
                spacing: 6
                Layout.fillWidth: true

                Label {
                    text: root.active ? 'Start options (apply at the next start)' : 'Start options'
                    font.pixelSize: 12
                }

                StartOptions {
                    description: root.proc.options ?? {}
                    values: root.optionValues
                    Layout.fillWidth: true
                    onEdited: values => root.optionsEdited(values)
                }
            }

            Flow {
                spacing: 8
                Layout.fillWidth: true

                Button {
                    text: root.active ? 'Stop' : 'Start'
                    highlighted: !root.active
                    enabled: root.reachable && root.proc.status !== 'Killing'
                    onClicked: root.active ? root.stopRequested() : root.startRequested()
                }

                Button {
                    visible: root.showConsoleButton
                    text: 'Show in console'
                    onClicked: root.showInConsoleRequested()
                }

                Button {
                    text: root.muted ? 'Unmute' : 'Mute'
                    flat: true
                    onClicked: root.muteToggled()
                }

                Button {
                    visible: !!root.proc.is_custom
                    text: 'Edit'
                    flat: true
                    onClicked: root.editRequested()
                }

                Button {
                    visible: !!root.proc.is_custom
                    enabled: !root.active
                    text: 'Delete'
                    flat: true
                    onClicked: root.deleteRequested()
                }

                Button {
                    visible: root.active
                    text: 'Kill…'
                    flat: true
                    Material.foreground: CommonProperties.colors.statusErr
                    onClicked: root.killRequested()
                }
            }
        }
    }
}
