import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common
import Font
import Main

// Home when not connected (or while changing server): connection status,
// server address and recently used servers.
ScrollView {

    property ClientEndpoint client
    // true when opened from the connected view with "Change server"
    property bool changingServer: false

    signal settingsRequested()
    signal cancelRequested()

    //
    id: root
    contentWidth: availableWidth

    readonly property string currentAddress: `${client.hostname}:${client.port}`

    MaterialSymbols {
        id: syms
    }

    function connect(host, port) {
        if(client.isConnected && host === client.hostname && port === client.port) {
            cancelRequested()
            return
        }
        client.connectTo(host, port)
    }

    function connectFromFields() {
        const port = parseInt(portField.text)
        if(hostField.text === '' || !(port > 0)) return
        connect(hostField.text.trim(), port)
    }

    function relativeTime(ms) {
        const then = new Date(ms)
        const now = new Date()
        const day = 24 * 3600 * 1000
        const startOfToday = new Date(now.getFullYear(), now.getMonth(), now.getDate()).getTime()
        if(ms >= startOfToday) {
            return 'today at ' + then.toLocaleTimeString(Qt.locale(), 'hh:mm')
        }
        if(ms >= startOfToday - day) {
            return 'yesterday'
        }
        const days = Math.ceil((startOfToday - ms) / day)
        return `${days} days ago`
    }

    // status shown in the card: 'ok', 'busy', 'err', 'paused'
    readonly property string state_: client.isConnected ? 'ok'
                                     : client.retryPaused ? 'paused'
                                     : client.restarting ? 'busy'
                                     : client.lastError !== '' ? 'err'
                                     : 'busy'

    Item {

        width: root.availableWidth
        implicitHeight: column.implicitHeight + column.y + CommonProperties.geom.margins

        ColumnLayout {

            id: column
            width: Math.min(560, parent.width - 2 * CommonProperties.geom.margins)
            x: (parent.width - width) / 2
            y: CommonProperties.geom.compactLayout ? 8 : 64
            spacing: 24

            // header
            RowLayout {
                Layout.fillWidth: true
                spacing: 12

                Label {
                    text: root.changingServer ? 'Change server' : 'Connect to a robot'
                    font.pixelSize: CommonProperties.font.h1
                    font.weight: Font.Medium
                    Layout.fillWidth: true
                    wrapMode: Text.Wrap
                }

                GuiSettingsButton {
                    onClicked: root.settingsRequested()
                }
            }

            // status and address
            OutlinedCard {

                Layout.fillWidth: true
                status: root.state_ === 'ok' ? 'ok' : root.state_ === 'err' ? 'err' : ''
                padding: 20

                contentItem: ColumnLayout {

                    spacing: 16

                    RowLayout {
                        spacing: 10
                        Layout.fillWidth: true

                        StatusDot {
                            kind: root.state_ === 'ok' ? 'ok' : root.state_ === 'err' ? 'err'
                                  : root.state_ === 'busy' ? 'warn' : 'off'
                            busy: root.state_ === 'busy'
                            Layout.alignment: Qt.AlignTop
                            Layout.topMargin: 4
                        }

                        ColumnLayout {
                            spacing: 2
                            Layout.fillWidth: true

                            Label {
                                text: root.state_ === 'ok' ? `Connected to ${client.serverLabel}`
                                      : root.state_ === 'busy' ? (client.restarting ? `Restarting ${root.currentAddress}…`
                                                                                    : `Connecting to ${root.currentAddress}…`)
                                      : 'Not connected'
                                font.weight: Font.Medium
                                Layout.fillWidth: true
                                wrapMode: Text.Wrap
                            }

                            Label {
                                visible: root.state_ === 'err'
                                text: `Cannot reach ${root.currentAddress}: ${client.lastError}`
                                color: CommonProperties.colors.statusErr
                                Layout.fillWidth: true
                                wrapMode: Text.Wrap
                            }

                            Label {
                                visible: text !== ''
                                text: root.state_ === 'paused' ? 'Stopped trying. Press Connect to try again.'
                                      : root.state_ === 'err' && client.retryAttempt > 0
                                        ? `Trying again · attempt ${client.retryAttempt}` : ''
                                color: CommonProperties.colors.secondaryText
                                font.pixelSize: 12
                                Layout.fillWidth: true
                                wrapMode: Text.Wrap
                            }
                        }
                    }

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 12

                        TextField {
                            id: hostField
                            Layout.fillWidth: true
                            text: client.hostname
                            placeholderText: 'Server address'
                            inputMethodHints: Qt.ImhUrlCharactersOnly | Qt.ImhNoAutoUppercase
                            Accessible.name: 'Server address'
                            onAccepted: root.connectFromFields()
                        }

                        TextField {
                            id: portField
                            Layout.preferredWidth: 110
                            text: client.port > 0 ? client.port : ''
                            placeholderText: 'Port'
                            validator: IntValidator { bottom: 1; top: 65535 }
                            inputMethodHints: Qt.ImhDigitsOnly
                            Accessible.name: 'Port'
                            onAccepted: root.connectFromFields()
                        }
                    }

                    Flow {
                        Layout.fillWidth: true
                        spacing: 8

                        Button {
                            text: 'Connect'
                            highlighted: true
                            enabled: hostField.text !== '' && portField.acceptableInput
                            onClicked: root.connectFromFields()
                        }

                        Button {
                            visible: !client.isConnected && !client.retryPaused
                            text: 'Stop trying'
                            onClicked: client.stopRetrying()
                        }

                        Button {
                            visible: root.changingServer
                            text: 'Cancel'
                            onClicked: root.cancelRequested()
                        }
                    }
                }
            }

            // recent servers
            ColumnLayout {

                visible: client.recentServers.length > 0
                Layout.fillWidth: true
                spacing: 8

                Label {
                    text: 'Recent servers'
                    font.pixelSize: CommonProperties.font.h3
                    font.weight: Font.Medium
                }

                Repeater {

                    model: client.recentServers

                    OutlinedCard {

                        required property var modelData

                        Layout.fillWidth: true
                        padding: 8
                        leftPadding: 14

                        contentItem: RowLayout {

                            spacing: 12

                            Label {
                                text: MaterialSymbolNames.dns
                                font.family: syms.font.family
                                font.pixelSize: 20
                                color: CommonProperties.colors.secondaryText
                            }

                            ColumnLayout {
                                spacing: 0
                                Layout.fillWidth: true

                                Label {
                                    text: client.displayAddress(modelData.address, modelData.name)
                                    font.weight: Font.Medium
                                    elide: Text.ElideRight
                                    Layout.fillWidth: true
                                }

                                Label {
                                    text: 'Last connected ' + root.relativeTime(modelData.lastConnected)
                                    font.pixelSize: 12
                                    color: CommonProperties.colors.secondaryText
                                    elide: Text.ElideRight
                                    Layout.fillWidth: true
                                }
                            }

                            Button {
                                text: client.isConnected && modelData.address === root.currentAddress
                                      ? 'Connected' : 'Connect'
                                enabled: !(client.isConnected && modelData.address === root.currentAddress)
                                onClicked: root.connect(modelData.host, modelData.port)
                            }

                            ToolButton {
                                text: MaterialSymbolNames.close
                                font.family: syms.font.family
                                font.pixelSize: 18
                                Accessible.name: 'Forget ' + modelData.address
                                ToolTip.visible: hovered
                                ToolTip.text: 'Forget this server'
                                onClicked: client.forgetServer(modelData.address)
                            }
                        }
                    }
                }
            }

            Label {
                text: `xbot2 GUI ${appData.version.join('.')}`
                font.pixelSize: 12
                color: CommonProperties.colors.secondaryText
                Layout.alignment: Qt.AlignHCenter
            }
        }
    }
}
