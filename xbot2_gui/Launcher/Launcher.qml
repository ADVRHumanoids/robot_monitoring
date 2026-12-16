import QtQuick
import QtQuick.Layouts
import QtQuick.Controls

import Common
import Main
import Font

import "Launcher.js" as Logic

// The Process tab: processes and plugins on the left, their output on the
// right (on a phone, two views). State comes from client.system.
MultiPaneResponsiveLayout {

    property ClientEndpoint client

    // process name -> true when its output is muted
    property var processMutedState: ({})

    // processes the console shows; empty = all
    property var consoleSelection: []

    // open a process or plugin (from Home's Problems or a notification)
    function reveal(name) {
        panel.reveal(name)
    }

    //
    id: root

    Drawer {
        id: customProcPopup
        edge: Qt.BottomEdge
        width: parent.width
        height: Math.min(parent.height * 0.9, implicitHeight)
        interactive: false
        modal: true
        focus: true
        closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside
        padding: layout.expanded ? 16 : 4
        leftPadding: 16
        rightPadding: 16
        clip: true

        CustoCommand {
            id: custoCommand
            anchors.fill: parent
            availableMachines: [...new Set(Object.values(root.client.system.processes).map(p => p.machine))]
            availableContainers: [...new Set(Object.values(root.client.system.processes).map(p => p.docker))]
            onAddCustomProcess: function(name, machine, container, cmd, visible, edit, prevName) {
                Logic.addCustomProcess(name, machine, container, cmd, visible, edit, prevName)
                customProcPopup.close()
            }
            onCloseRequest: customProcPopup.close()
        }
    }

    ProcessPanel {

        property string iconText: 'Launcher'
        property string iconChar: MaterialSymbolNames.launcher

        id: panel
        objectName: 'processPanel'

        system: root.client.system
        robotConnected: root.client.robotConnected
        mutedProcesses: root.processMutedState
        showConsoleButton: !layout.expanded

        // the operation mode, when enabled in the GUI settings
        headerItem: CollapsibleSection {
            visible: CommonProperties.config.showLauncherDashboard
            title: 'Operation mode'
            collapsible: true
            Layout.fillWidth: true
            Layout.margins: 4
            Layout.bottomMargin: 8

            Dashboard {
                id: dashboard
                client: root.client
                enabled: CommonProperties.config.showLauncherDashboard
                Layout.fillWidth: true
            }
        }

        onProcessCommand: (name, command, options, force) => Logic.processCmd(name, command, options, force)
        onPluginCommand: (name, command) => Logic.pluginCmd(name, command)
        onMuteToggled: name => {
            let next = Object.assign({}, root.processMutedState)
            next[name] = !next[name]
            root.processMutedState = next
        }
        onAddProcessRequested: {
            custoCommand._editMode = false
            customProcPopup.open()
        }
        onEditProcessRequested: info => {
            custoCommand.setEditMode(info)
            customProcPopup.open()
        }
        onDeleteProcessRequested: name => Logic.deleteCustomProcess(name)
        // opening a process focuses the console on it
        onProcessSelected: name => root.consoleSelection = [name]
        onShowInConsole: name => {
            root.consoleSelection = [name]
            root.showPane(1)
        }
    }

    ConsolePane {

        property string iconText: 'Console'
        property string iconChar: MaterialSymbolNames.log

        id: consolePane
        objectName: 'consolePane'
        Layout.fillWidth: true
        Layout.fillHeight: true
        Layout.preferredWidth: 1
        Layout.preferredHeight: 1

        system: root.client.system
        mutedProcesses: root.processMutedState
        selected: root.consoleSelection
        onSelectionRequested: names => root.consoleSelection = names
    }

    // client.system loads the process and plugin lists on connection
    Component.onCompleted: {
        if(CommonProperties.config.showLauncherDashboard) dashboard.refresh()
    }

    Connections {

        target: root.client

        function onProcessOutputReceived(msg) {
            if(msg.out.length > 0) consolePane.append(msg.name, msg.out, false)
            if(msg.err.length > 0) consolePane.append(msg.name, msg.err, true)
        }
    }
}
