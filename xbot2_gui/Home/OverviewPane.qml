import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common
import Main

// Left pane of the connected Home: what matters now.
ColumnLayout {

    property ClientEndpoint client
    property LinkStats stats
    property bool compact: false

    signal changeServerRequested()

    //
    id: root
    spacing: 20

    function transportText() {
        if(client.forceWebsocket) return 'WebSocket only (UDP off)'
        if(!stats.sampled) return 'WebSocket, checking UDP…'
        return stats.rxUdpKbps > 0 ? 'UDP and WebSocket' : 'WebSocket, UDP not working'
    }

    // connection
    OutlinedCard {

        Layout.fillWidth: true
        status: 'ok'
        padding: 16

        contentItem: ColumnLayout {

            spacing: 12

            RowLayout {
                spacing: 10
                Layout.fillWidth: true

                StatusDot {
                    kind: 'ok'
                    Layout.alignment: Qt.AlignTop
                    Layout.topMargin: 5
                }

                ColumnLayout {
                    spacing: 2
                    Layout.fillWidth: true

                    Label {
                        text: `Connected to ${client.serverLabel}`
                        font.pixelSize: CommonProperties.font.h3
                        font.weight: Font.Medium
                        Layout.fillWidth: true
                        wrapMode: Text.Wrap
                    }

                    Label {
                        text: [stats.serverVersion,
                               root.transportText(),
                               stats.pingMs > 0 ? `ping ${stats.pingMs.toFixed(0)} ms` : ''].filter(s => s !== '').join(' · ')
                        font.pixelSize: 12
                        color: CommonProperties.colors.secondaryText
                        Layout.fillWidth: true
                        wrapMode: Text.Wrap
                    }
                }
            }

            Flow {
                Layout.fillWidth: true
                Layout.leftMargin: 22
                spacing: 8

                Button {
                    text: 'Change server'
                    onClicked: root.changeServerRequested()
                }

                Button {
                    text: 'Disconnect'
                    flat: true
                    onClicked: client.disconnectFromServer()
                }
            }
        }
    }

    // robot
    HomeSection {

        title: 'Robot'
        Layout.fillWidth: true

        OutlinedCard {

            Layout.fillWidth: true
            status: client.robotConnected ? 'ok' : 'off'

            contentItem: RowLayout {

                spacing: 10

                StatusDot {
                    kind: client.robotConnected ? 'ok' : 'off'
                }

                ColumnLayout {
                    spacing: 0
                    Layout.fillWidth: true

                    Label {
                        text: client.robotConnected ? 'Robot data streaming' : 'No robot data'
                        font.weight: Font.Medium
                        Layout.fillWidth: true
                        wrapMode: Text.Wrap
                    }

                    Label {
                        text: client.robotConnected
                              ? (stats.sampled ? `Joint states at ${stats.telemetryHz.toFixed(0)} Hz` : 'Joint states arriving')
                              : 'The server is up but no joint states are arriving. Is xbot2 running?'
                        font.pixelSize: 12
                        color: CommonProperties.colors.secondaryText
                        Layout.fillWidth: true
                        wrapMode: Text.Wrap
                    }
                }
            }
        }
    }

    // latest warnings and errors; the bell opens all of them
    HomeSection {

        id: latestSection
        readonly property var store: CommonProperties.notifications
        readonly property int unread: store.unreadErrors + store.unreadWarnings
        readonly property var items: { store.revision; return store.latest(3) }

        title: 'Latest notifications'
        collapsible: root.compact
        collapsed: root.compact
        summary: unread > 0 ? `${unread} unread` : ''
        summaryColor: CommonProperties.colors.statusErr
        Layout.fillWidth: true

        headerItems: [
            Button {
                text: 'Show all'
                flat: true
                onClicked: CommonProperties.notifications.panelRequested()
            }
        ]

        OutlinedCard {

            Layout.fillWidth: true
            padding: 0
            topPadding: 4
            bottomPadding: 4

            contentItem: ColumnLayout {

                spacing: 0

                Label {
                    visible: latestSection.items.length === 0
                    text: 'No warnings or errors'
                    color: CommonProperties.colors.secondaryText
                    Layout.margins: 14
                }

                Repeater {

                    model: latestSection.items

                    RowLayout {

                        required property var modelData

                        Layout.fillWidth: true
                        Layout.leftMargin: 14
                        Layout.rightMargin: 14
                        Layout.topMargin: 6
                        Layout.bottomMargin: 6
                        spacing: 12

                        Label {
                            text: new Date(modelData.time).toLocaleTimeString(Qt.locale(), 'hh:mm:ss')
                            font.family: 'monospace'
                            font.pixelSize: 12
                            color: CommonProperties.colors.secondaryText
                            Layout.alignment: Qt.AlignTop
                        }

                        Label {
                            text: modelData.source
                            color: CommonProperties.colors.secondaryText
                            elide: Text.ElideRight
                            Layout.preferredWidth: 72
                            Layout.alignment: Qt.AlignTop
                        }

                        Label {
                            text: modelData.text + (modelData.count > 1 ? `  ×${modelData.count}` : '')
                            textFormat: Text.PlainText
                            color: modelData.severity === 2 ? CommonProperties.colors.statusErr
                                                            : CommonProperties.colors.statusWarn
                            font.weight: modelData.unread ? Font.Medium : Font.Normal
                            wrapMode: Text.Wrap
                            Layout.fillWidth: true
                        }
                    }
                }
            }
        }
    }

    Item {
        Layout.fillHeight: true
    }
}
