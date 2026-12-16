import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts

import Common
import Main

// Right pane of the connected Home: link, streams and server details.
ColumnLayout {

    property ClientEndpoint client
    property LinkStats stats
    property bool compact: false

    //
    id: root
    spacing: 20

    function rate(kbps) {
        return kbps >= 1000 ? `${(kbps / 1000).toFixed(2)} Mbit/s` : `${kbps.toFixed(0)} kbit/s`
    }

    function amount(kb) {
        return kb >= 1e6 ? `${(kb / 1e6).toFixed(2)} Gbit`
             : kb >= 1000 ? `${(kb / 1000).toFixed(1)} Mbit`
             : `${kb.toFixed(0)} kbit`
    }

    component Tile: OutlinedCard {
        property string label
        property string value
        property string sub
        property color subColor: CommonProperties.colors.secondaryText
        Layout.fillWidth: true
        padding: 12
        topPadding: 10
        bottomPadding: 10
        contentItem: ColumnLayout {
            spacing: 2
            Label {
                text: label
                font.pixelSize: 12
                color: CommonProperties.colors.secondaryText
                elide: Text.ElideRight
                Layout.fillWidth: true
            }
            Label {
                text: value
                font.pixelSize: 20
                font.weight: Font.Medium
                elide: Text.ElideRight
                Layout.fillWidth: true
            }
            Label {
                text: sub
                font.pixelSize: 12
                color: subColor
                elide: Text.ElideRight
                Layout.fillWidth: true
            }
        }
    }

    // link
    CollapsibleSection {

        title: 'Link'
        Layout.fillWidth: true

        GridLayout {

            Layout.fillWidth: true
            columns: width >= 520 ? 4 : 2
            uniformCellWidths: true
            columnSpacing: 8
            rowSpacing: 8

            Tile {
                label: 'Ping'
                value: stats.pingMs > 0 ? `${stats.pingMs.toFixed(0)} ms` : '–'
                sub: stats.pingMs <= 0 ? 'measuring' : stats.pingMs < 20 ? 'good' : stats.pingMs < 100 ? 'fair' : 'slow'
                status: stats.pingMs < 100 ? '' : 'warn'
                subColor: status === 'warn' ? CommonProperties.colors.statusWarn
                                            : CommonProperties.colors.secondaryText
            }

            Tile {
                label: 'Telemetry'
                value: stats.sampled ? `${stats.telemetryHz.toFixed(0)} Hz` : '–'
                sub: stats.sampled ? `${stats.droppedHz.toFixed(0)} dropped/s` : 'measuring'
                status: stats.droppedHz > 0 ? 'warn' : ''
                subColor: status === 'warn' ? CommonProperties.colors.statusWarn
                                            : CommonProperties.colors.secondaryText
            }

            Tile {
                label: 'Received'
                value: stats.sampled ? root.rate(stats.rxKbps) : '–'
                sub: client.forceWebsocket ? 'UDP off' : stats.sampled ? `${root.rate(stats.rxUdpKbps)} over UDP` : 'measuring'
            }

            Tile {
                label: 'Sent'
                value: stats.sampled ? root.rate(stats.txKbps) : '–'
                sub: client.forceWebsocket ? 'UDP off' : stats.sampled ? `${root.rate(stats.txUdpKbps)} over UDP` : 'measuring'
            }
        }
    }

    // streams
    CollapsibleSection {

        title: 'Streams'
        collapsible: root.compact
        collapsed: root.compact
        summary: `${stats.streams.count} streams`
        Layout.fillWidth: true

        headerItems: [
            Switch {
                id: totalSwitch
                text: 'Totals'
                checked: false
            }
        ]

        OutlinedCard {

            Layout.fillWidth: true
            padding: 0
            topPadding: 4
            bottomPadding: 4

            contentItem: ColumnLayout {

                id: table
                spacing: 0

                readonly property real wName: 0.34
                readonly property real wMsgs: 0.18
                readonly property real wData: 0.22

                // header
                RowLayout {
                    Layout.fillWidth: true
                    Layout.leftMargin: 12
                    Layout.rightMargin: 12
                    Layout.preferredHeight: 34
                    spacing: 12

                    Label {
                        text: 'Stream'
                        font.pixelSize: 12
                        color: CommonProperties.colors.secondaryText
                        Layout.preferredWidth: table.width * table.wName
                    }
                    Label {
                        text: totalSwitch.checked ? 'Messages' : 'Messages/s'
                        font.pixelSize: 12
                        color: CommonProperties.colors.secondaryText
                        horizontalAlignment: Text.AlignRight
                        Layout.preferredWidth: table.width * table.wMsgs
                    }
                    Label {
                        text: 'Data'
                        font.pixelSize: 12
                        color: CommonProperties.colors.secondaryText
                        horizontalAlignment: Text.AlignRight
                        Layout.preferredWidth: table.width * table.wData
                    }
                    Label {
                        text: 'Share'
                        font.pixelSize: 12
                        color: CommonProperties.colors.secondaryText
                        Layout.fillWidth: true
                    }
                }

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: 1
                    color: Qt.rgba(1, 1, 1, 0.12)
                }

                Label {
                    visible: stats.streams.count === 0
                    text: 'Waiting for data…'
                    color: CommonProperties.colors.secondaryText
                    Layout.margins: 12
                }

                Repeater {

                    model: stats.streams

                    ColumnLayout {

                        required property int index
                        required property string name
                        required property real msgPerSec
                        required property real kbps
                        required property real share
                        required property real totalMsgs
                        required property real totalKb

                        readonly property bool idle: kbps === 0 && !totalSwitch.checked
                        readonly property color textColor: idle ? CommonProperties.colors.secondaryText
                                                                : palette.text

                        Layout.fillWidth: true
                        spacing: 0

                        Rectangle {
                            visible: index > 0
                            Layout.fillWidth: true
                            Layout.preferredHeight: 1
                            color: Qt.rgba(1, 1, 1, 0.06)
                        }

                        RowLayout {
                            Layout.fillWidth: true
                            Layout.leftMargin: 12
                            Layout.rightMargin: 12
                            Layout.preferredHeight: 34
                            spacing: 12

                            Label {
                                text: name
                                font.weight: Font.Medium
                                color: textColor
                                elide: Text.ElideRight
                                Layout.preferredWidth: table.width * table.wName
                            }
                            Label {
                                text: totalSwitch.checked ? totalMsgs.toFixed(0) : msgPerSec.toFixed(0)
                                color: textColor
                                horizontalAlignment: Text.AlignRight
                                Layout.preferredWidth: table.width * table.wMsgs
                            }
                            Label {
                                text: totalSwitch.checked ? root.amount(totalKb) : root.rate(kbps)
                                color: textColor
                                horizontalAlignment: Text.AlignRight
                                Layout.preferredWidth: table.width * table.wData
                            }
                            Rectangle {
                                Layout.fillWidth: true
                                Layout.preferredHeight: 6
                                radius: 3
                                color: Qt.rgba(1, 1, 1, 0.1)
                                Accessible.role: Accessible.ProgressBar
                                Accessible.name: `${name} share ${(share * 100).toFixed(0)} %`

                                Rectangle {
                                    width: parent.width * share
                                    height: parent.height
                                    radius: 3
                                    color: Qt.lighter(CommonProperties.colors.accent, 1.2)
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    // server
    CollapsibleSection {

        title: 'Server'
        collapsible: root.compact
        collapsed: root.compact
        summary: stats.memMB > 0 ? `CPU ${stats.cpuTotal.toFixed(0)} % · ${stats.memMB.toFixed(0)} MB` : ''
        Layout.fillWidth: true

        OutlinedCard {

            Layout.fillWidth: true

            contentItem: GridLayout {
                columns: 2
                columnSpacing: 12
                rowSpacing: 6

                Label { text: 'Version'; color: CommonProperties.colors.secondaryText; Layout.preferredWidth: 80 }
                Label { text: stats.serverVersion || '–'; Layout.fillWidth: true; wrapMode: Text.Wrap }

                Label { text: 'CPU'; color: CommonProperties.colors.secondaryText }
                Label {
                    text: stats.memMB > 0 ? `${stats.cpuTotal.toFixed(1)} % (main thread ${stats.cpuMain.toFixed(1)} %)` : '–'
                    Layout.fillWidth: true
                    wrapMode: Text.Wrap
                }

                Label { text: 'Memory'; color: CommonProperties.colors.secondaryText }
                Label { text: stats.memMB > 0 ? `${stats.memMB.toFixed(0)} MB` : '–'; Layout.fillWidth: true }
            }
        }

        Button {
            text: 'Restart server…'
            flat: true
            Material.foreground: CommonProperties.colors.statusErr
            onClicked: restartDialog.open()
        }
    }

    // push content up when the pane is taller than the content
    Item {
        Layout.fillHeight: true
    }

    Dialog {
        id: restartDialog
        parent: Overlay.overlay
        anchors.centerIn: parent
        modal: true
        title: 'Restart the server?'
        // set widths: sizing the text from the dialog's own size loops
        readonly property int _width: Math.min(440, (parent?.width ?? 440) - 32)
        width: _width

        Label {
            width: restartDialog._width - restartDialog.leftPadding - restartDialog.rightPadding
            wrapMode: Text.Wrap
            text: `Every GUI connected to ${client.serverLabel} loses the connection `
                  + 'while the server restarts. This GUI reconnects on its own.'
        }

        footer: DialogButtonBox {
            Button {
                text: 'Cancel'
                flat: true
                DialogButtonBox.buttonRole: DialogButtonBox.RejectRole
            }
            Button {
                text: 'Restart'
                flat: true
                Material.foreground: CommonProperties.colors.statusErr
                DialogButtonBox.buttonRole: DialogButtonBox.AcceptRole
            }
        }

        onAccepted: client.doRequest('POST', '/restart', '')
    }
}
