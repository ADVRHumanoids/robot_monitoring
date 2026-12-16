import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts

import Common
import Font

import "Status.js" as S

// One xbot2 plugin: its state, the CPU time it takes against its period,
// start and stop; abort in the details. `plugin` is an entry of
// client.system.plugins.
OutlinedCard {

    required property var plugin
    property bool expanded: false

    signal toggleRequested()
    signal startRequested()
    signal stopRequested()
    signal abortRequested()

    readonly property bool active: S.pluginActive(plugin.state)
    // CPU time per run, against the period it must fit in
    readonly property bool showsLoad: active && plugin.period > 0
    readonly property real load: plugin.period > 0 && plugin.cpu >= 0 ? plugin.cpu / plugin.period : 0

    //
    id: root

    objectName: 'plugin:' + plugin.name
    status: S.pluginBorder(plugin.state)
    padding: 0
    topPadding: 0
    bottomPadding: 0
    // a plugin that failed to initialize, or without data yet, cannot be commanded
    readonly property bool commandable: plugin.state !== 'InitFailed' && plugin.state !== ''

    function ms(seconds) {
        return msValue(seconds) + ' ms'
    }

    function msValue(seconds) {
        return (seconds * 1000).toFixed(seconds < 0.001 ? 2 : 1)
    }

    contentItem: ColumnLayout {

        spacing: 0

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
                    kind: S.pluginKind(root.plugin.state)
                    busy: S.pluginBusy(root.plugin.state)
                }

                ColumnLayout {
                    spacing: 4
                    Layout.fillWidth: true

                    RowLayout {
                        spacing: 8
                        Layout.fillWidth: true
                        Label {
                            text: root.plugin.name
                            font.pixelSize: 14
                            font.weight: Font.Medium
                            elide: Text.ElideRight
                            Layout.maximumWidth: implicitWidth
                        }
                        Label {
                            // running: the dot and the CPU bar say it
                            visible: !root.showsLoad
                            text: S.pluginStateText(root.plugin.state)
                            font.pixelSize: 12
                            color: S.pluginKind(root.plugin.state) === 'off'
                                   ? CommonProperties.colors.secondaryText
                                   : CommonProperties.colors.statusColor(S.pluginKind(root.plugin.state))
                            elide: Text.ElideRight
                            Layout.fillWidth: true
                        }
                        // CPU time per run / period; the bar below draws it
                        Label {
                            visible: root.showsLoad
                            text: `${root.msValue(Math.max(root.plugin.cpu, 0))} / ${root.ms(root.plugin.period)}`
                            font.pixelSize: 11
                            color: CommonProperties.colors.secondaryText
                        }
                    }

                    // the bar has a line of its own: it stays readable in a
                    // half-width row
                    ProgressBar {
                            visible: root.showsLoad
                            from: 0
                            to: 1
                            value: Math.min(root.load, 1)
                            Material.accent: root.load > 0.8 ? CommonProperties.colors.statusErr
                                             : root.load > 0.5 ? CommonProperties.colors.statusWarn
                                             : CommonProperties.colors.statusOk
                            Layout.fillWidth: true
                            Accessible.name: `CPU time ${Math.round(root.load * 100)} % of the period`
                        }
                }

                SmallToolButton {
                    glyph: root.active ? MaterialSymbolNames.stop : MaterialSymbolNames.play
                    glyphFilled: true
                    glyphSize: 30
                    glyphColor: root.active ? CommonProperties.colors.statusErr
                                            : CommonProperties.colors.statusOk
                    tip: (root.active ? 'Stop ' : 'Start ') + root.plugin.name
                    enabled: root.commandable && root.plugin.state !== 'Stopping'
                    onClicked: root.active ? root.stopRequested() : root.startRequested()
                }

                SmallToolButton {
                    glyph: root.expanded ? MaterialSymbolNames.expandLess : MaterialSymbolNames.expandMore
                    tip: (root.expanded ? 'Hide details of ' : 'Show details of ') + root.plugin.name
                    onClicked: root.toggleRequested()
                }
            }
        }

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

                Label { text: 'Period'; font.pixelSize: 12 }
                Label {
                    text: root.plugin.period > 0 ? root.ms(root.plugin.period) : '–'
                    font.pixelSize: 12
                    color: CommonProperties.colors.secondaryText
                }

                Label { text: 'Last run'; font.pixelSize: 12 }
                Label {
                    text: root.plugin.cpu >= 0 ? root.ms(root.plugin.cpu) : '–'
                    font.pixelSize: 12
                    color: CommonProperties.colors.secondaryText
                }
            }

            Flow {
                spacing: 8
                Layout.fillWidth: true

                Button {
                    text: root.active ? 'Stop' : 'Start'
                    highlighted: !root.active
                    enabled: root.commandable && root.plugin.state !== 'Stopping'
                    onClicked: root.active ? root.stopRequested() : root.startRequested()
                }

                Button {
                    visible: root.active
                    text: 'Abort'
                    flat: true
                    Material.foreground: CommonProperties.colors.statusErr
                    onClicked: root.abortRequested()
                }
            }
        }
    }
}
