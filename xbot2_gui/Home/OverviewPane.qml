import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Common
import Font
import Main

// Left pane of the connected Home: what matters now.
ColumnLayout {

    property ClientEndpoint client
    property LinkStats stats
    property bool compact: false

    signal changeServerRequested()

    MaterialSymbols {
        id: syms
    }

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
                    onClicked: client.disconnectFromServer()
                }
            }
        }
    }

    // robot
    CollapsibleSection {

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
                        readonly property var system: client.system
                        text: client.robotConnected
                              ? [stats.sampled ? `Joint states at ${stats.telemetryHz.toFixed(0)} Hz` : 'Joint states arriving',
                                 system.pluginCount > 0 ? `${system.pluginCount} plugins, ${system.runningPlugins} running` : '']
                                .filter(s => s !== '').join(' · ')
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

    // what is wrong now (not what happened: that is in the notifications);
    // each row opens the Process tab, or Monitoring for a joint fault
    CollapsibleSection {

        id: problems
        readonly property var system: client.system
        readonly property var faultStates: client.robot.faultStates
        readonly property var rows: {
            let rows = []
            // active joint faults, one row per fault code; opens Monitoring
            // on the first joint
            const faults = {}
            for(const j of Object.keys(faultStates)) {
                const s = faultStates[j]
                if(s.active) (faults[s.report] = faults[s.report] ?? []).push(j)
            }
            for(const code of Object.keys(faults)) {
                const joints = faults[code]
                rows.push({kind: 'err', title: `fault ${code}`, page: 'Monitoring', target: joints[0],
                           sub: `Joint fault · ${joints.join(', ')}`})
            }
            for(const name of system.failedProcesses) {
                rows.push({kind: 'err', title: `${name} failed`, sub: 'Process · stopped with an error', target: name})
            }
            for(const m of system.unreachableMachines) {
                rows.push({kind: 'off', title: `${m.machine} not answering`,
                           sub: `Machine · ${m.names.join(', ')} unreachable`, target: ''})
            }
            const plugins = system.failedPlugins
            if(plugins.length === 1) {
                rows.push({kind: 'err', title: `plugin ${plugins[0].name} ${plugins[0].state === 'Aborted' ? 'aborted' : 'failed to initialize'}`,
                           sub: 'Plugin', target: plugins[0].name})
            }
            else if(plugins.length > 1) {
                rows.push({kind: 'err', title: `${plugins.length} plugins failed`,
                           sub: 'Plugins · ' + plugins.map(p => p.name).join(', '), target: ''})
            }
            return rows
        }

        visible: rows.length > 0
        title: 'Problems'
        titleColor: CommonProperties.colors.statusErr
        Layout.fillWidth: true

        Repeater {

            model: problems.rows

            OutlinedCard {

                required property var modelData

                Layout.fillWidth: true
                status: modelData.kind
                padding: 8
                leftPadding: 14
                rightPadding: 8
                hoverEnabled: true
                Accessible.role: Accessible.Button
                Accessible.name: modelData.title

                contentItem: RowLayout {
                    spacing: 10

                    StatusDot {
                        kind: modelData.kind
                    }

                    ColumnLayout {
                        spacing: 0
                        Layout.fillWidth: true

                        Label {
                            text: modelData.title
                            font.weight: Font.Medium
                            Layout.fillWidth: true
                            wrapMode: Text.Wrap
                        }

                        Label {
                            text: modelData.sub
                            font.pixelSize: 12
                            color: CommonProperties.colors.secondaryText
                            Layout.fillWidth: true
                            wrapMode: Text.Wrap
                        }
                    }

                    Label {
                        text: MaterialSymbolNames.chevronRight
                        font.family: syms.font.family
                        font.pixelSize: 20
                        color: CommonProperties.colors.secondaryText
                    }
                }

                TapHandler {
                    onTapped: CommonProperties.notifications.actionRequested(modelData.page ?? 'Process', modelData.target)
                }

                HoverHandler {
                    cursorShape: Qt.PointingHandCursor
                }
            }
        }
    }

    // latest warnings and errors; the bell opens all of them
    CollapsibleSection {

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
