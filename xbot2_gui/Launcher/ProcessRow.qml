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
    // resource -> names of the other processes running with it
    property var holdersOf: function(resource) { return [] }

    signal toggleRequested()
    signal startRequested()
    signal stopRequested()
    signal killRequested()
    signal muteToggled()
    signal showInConsoleRequested()
    signal editRequested()
    signal deleteRequested()
    signal optionsEdited(var values)
    // start although a process holds a resource it needs (asks first)
    signal forceStartRequested()
    // stop the process holding a resource this one needs
    signal stopHolderRequested(string holder)

    readonly property bool active: S.processActive(proc.status)
    readonly property bool reachable: proc.status !== 'unknown' && proc.status !== ''
    readonly property bool hasOptions: Object.keys(proc.options ?? {}).length > 0
    // a process holds a resource it needs: grayed out, started only by force
    readonly property bool blocked: reachable && S.processBlocked(proc)

    //
    id: root

    objectName: 'process:' + proc.name
    status: S.processBorder(proc.status)
    padding: 0
    topPadding: 0
    bottomPadding: 0

    // "arm_control" with who else holds it, or "free"
    function resourceText(r) {
        const others = root.holdersOf(r.name)
        const warn = CommonProperties.colors.statusWarn
        let state = ''
        if(root.active && others.length > 0)
            state = ` <font color="${warn}">also held by ${others.join(', ')}</font>`
        else if(!root.active)
            state = others.length > 0 ? ` <font color="${warn}">held by ${others.join(', ')}</font>`
                                      : ' free'
        return r.name + state
    }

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
                    // blocked: grayed out
                    opacity: root.blocked ? 0.5 : 1

                    Label {
                        text: root.proc.name
                        font.pixelSize: 14
                        font.weight: Font.Medium
                        elide: Text.ElideRight
                        Layout.fillWidth: true
                    }

                    Label {
                        text: root.blocked ? S.blockedSubtitle(root.proc) : S.processSubtitle(root.proc)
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
                                : root.blocked ? CommonProperties.colors.secondaryText
                                : CommonProperties.colors.statusOk
                    opacity: root.blocked ? 0.5 : 1
                    // blocked: enabled, so it can say why; opens the details
                    // (stop the holder, force start)
                    tip: root.blocked ? `${root.proc.name} cannot start: ${S.blockedLines(root.proc).join('; ')}`
                                      : (root.active ? 'Stop ' : 'Start ') + root.proc.name
                    enabled: root.reachable && root.proc.status !== 'Killing'
                    onClicked: {
                        if(root.blocked) {
                            if(!root.expanded) root.toggleRequested()
                        }
                        else if(root.active) root.stopRequested()
                        else root.startRequested()
                    }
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

                // reasons through a dependency; the process's own are on
                // its Resources line
                Label {
                    visible: root.blocked && S.blockedLines(root.proc, true).length > 0
                    text: 'Blocked'
                    font.pixelSize: 12
                    Layout.alignment: Qt.AlignTop
                }
                Label {
                    visible: root.blocked && S.blockedLines(root.proc, true).length > 0
                    text: S.blockedLines(root.proc, true).join('\n')
                    font.pixelSize: 12
                    color: CommonProperties.colors.statusWarn
                    wrapMode: Text.Wrap
                    Layout.fillWidth: true
                }

                Label {
                    visible: (root.proc.resources ?? []).length > 0
                    text: 'Resources'
                    font.pixelSize: 12
                    Layout.alignment: Qt.AlignTop
                }
                Column {
                    visible: (root.proc.resources ?? []).length > 0
                    Layout.fillWidth: true
                    Repeater {
                        model: root.proc.resources ?? []
                        Label {
                            required property var modelData
                            width: parent.width
                            text: root.resourceText(modelData)
                            textFormat: Text.StyledText
                            font.pixelSize: 12
                            color: CommonProperties.colors.secondaryText
                            wrapMode: Text.Wrap
                            ToolTip.visible: modelData.description !== '' && resourceHover.hovered
                            ToolTip.text: modelData.description
                            HoverHandler { id: resourceHover }
                        }
                    }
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
                    visible: !root.blocked
                    text: root.active ? 'Stop' : 'Start'
                    highlighted: !root.active
                    enabled: root.reachable && root.proc.status !== 'Killing'
                    onClicked: root.active ? root.stopRequested() : root.startRequested()
                }

                // blocked: free the resource, or start anyway
                Repeater {
                    model: root.blocked ? S.blockingHolders(root.proc) : []
                    Button {
                        required property string modelData
                        text: 'Stop ' + modelData
                        highlighted: true
                        enabled: root.statusOf(modelData) !== 'unknown'
                        onClicked: root.stopHolderRequested(modelData)
                    }
                }

                Button {
                    visible: root.blocked
                    text: 'Force start…'
                    flat: true
                    Material.foreground: CommonProperties.colors.statusWarn
                    onClicked: root.forceStartRequested()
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
