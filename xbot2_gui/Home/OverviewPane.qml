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
    // the message log, until notifications get their own store and panel
    property alias log: logView

    signal changeServerRequested()

    //
    id: root
    spacing: 20

    function transportText() {
        if(client.forceWebsocket) return 'WebSocket only (UDP off)'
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
                        text: `Connected to ${client.hostname}:${client.port}`
                        font.pixelSize: CommonProperties.font.h3
                        font.weight: Font.Medium
                        Layout.fillWidth: true
                        wrapMode: Text.Wrap
                    }

                    Label {
                        text: [stats.serverVersion,
                               root.transportText(),
                               `ping ${stats.pingMs.toFixed(0)} ms`].filter(s => s !== '').join(' · ')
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
                              ? `Joint states at ${stats.telemetryHz.toFixed(0)} Hz`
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

    // message log (temporary: replaced by "Latest notifications" and the
    // notifications panel once they exist)
    HomeSection {

        id: logSection
        title: 'Messages'
        collapsible: root.compact
        collapsed: root.compact
        Layout.fillWidth: true
        Layout.fillHeight: !collapsed

        headerItems: [
            Switch {
                id: verboseSwitch
                text: 'Show info'
                checked: false
            }
        ]

        NotificationPopup {
            id: logView
            verbosity: verboseSwitch.checked ? 0 : 1
            autoscroll: true
            Layout.fillWidth: true
            Layout.fillHeight: true
            Layout.minimumHeight: 160
            Layout.preferredHeight: root.compact ? 260 : -1
            onDismissRequested: clear()

            Label {
                visible: logView.shownCount === 0
                anchors.centerIn: parent
                width: parent.width - 32
                horizontalAlignment: Text.AlignHCenter
                wrapMode: Text.Wrap
                text: verboseSwitch.checked ? 'No messages yet' : 'No warnings or errors'
                color: CommonProperties.colors.secondaryText
            }

            background: Rectangle {
                color: CommonProperties.colors.cardBackground
                radius: CommonProperties.geom.cardRadius
                border.width: 2
                border.color: CommonProperties.colors.statusBorder('')
            }
        }
    }
}
