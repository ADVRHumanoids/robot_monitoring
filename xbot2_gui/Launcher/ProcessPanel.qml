import QtQuick
import QtQuick.Controls
import QtQuick.Controls.Material
import QtQuick.Layouts

import Common
import Font

import "Status.js" as S

// Left panel of the Process tab: the operation mode (when enabled), then
// Processes and Plugins, each list grouped by status with failures on top.
// Data comes from client.system; commands go out as signals.
Item {

    // client.system
    property var system
    property bool robotConnected: false
    // process name -> true when its output is muted
    property var mutedProcesses: ({})
    // on a phone the console is another view: rows offer a button to go there
    property bool showConsoleButton: false
    // the operation mode bar, above the lists
    property alias headerItem: header.data

    property string expandedProcess: ''
    property string expandedPlugin: ''
    property bool showHidden: false
    property alias currentTab: tabs.currentIndex

    // force: start although a process holds a resource it needs
    signal processCommand(string name, string command, var options, bool force)
    signal pluginCommand(string name, string command)
    signal processSelected(string name)
    signal showInConsole(string name)
    signal muteToggled(string name)
    signal addProcessRequested()
    signal editProcessRequested(var info)
    signal deleteProcessRequested(string name)

    // open the row of a process or plugin, and bring it into view
    function reveal(name) {
        if(system.processes[name] !== undefined) {
            tabs.currentIndex = 0
            processFilter.text = ''
            if(system.processes[name].visible === false) showHidden = true
            expandedProcess = name
            processSelected(name)
            Qt.callLater(scrollTo, procScroll, 'process:' + name)
        }
        else if(system.plugins[name] !== undefined) {
            tabs.currentIndex = 1
            pluginFilter.text = ''
            expandedPlugin = name
            Qt.callLater(scrollTo, pluginScroll, 'plugin:' + name)
        }
    }

    //
    id: root

    // narrowest a row gets before the list drops a column
    property int minRowWidth: 280

    // start options chosen per process; outlive the rows
    property var _optionValues: ({})

    readonly property var _processList: Object.values(system?.processes ?? {})
    readonly property var _pluginList: Object.values(system?.plugins ?? {})
    readonly property int _hiddenCount: _processList.filter(p => !p.visible).length

    function _matches(item, text) {
        const t = text.trim().toLowerCase()
        return t === '' || item.name.toLowerCase().includes(t)
                || (item.machine ?? '').toLowerCase().includes(t)
                || (item.category ?? '').toLowerCase().includes(t)
                || (item.resources ?? []).some(r => r.name.toLowerCase().includes(t))
    }

    // the other processes running with resource (they hold it)
    function _holdersOf(resource, except) {
        return _processList.filter(p => p.name !== except && S.processActive(p.status)
                                        && (p.resources ?? []).some(r => r.name === resource))
                           .map(p => p.name)
    }

    // in config order; processes that cannot start now come last
    function _processRows(statuses) {
        const rows = _processList.filter(p => statuses.includes(p.status)
                                         && (showHidden || p.visible)
                                         && _matches(p, processFilter.text))
        return rows.filter(p => !S.processBlocked(p)).concat(rows.filter(p => S.processBlocked(p)))
    }

    function _pluginRows(states) {
        return _pluginList.filter(p => states.includes(p.state) && _matches(p, pluginFilter.text))
                          .sort((a, b) => a.name.localeCompare(b.name))
    }

    function _names(rows) {
        return rows.map(r => r.name).join('\n')
    }

    function _toggleProcess(name) {
        expandedProcess = expandedProcess === name ? '' : name
        if(expandedProcess !== '') {
            processSelected(name)
            _ensureVisible(procScroll, 'process:' + name)
        }
    }

    function _togglePlugin(name) {
        expandedPlugin = expandedPlugin === name ? '' : name
        if(expandedPlugin !== '') _ensureVisible(pluginScroll, 'plugin:' + name)
    }

    // scroll an expanded row's details into view, once they are laid out
    function _ensureVisible(scroll, objectName) {
        ensureVisibleTimer.scroll = scroll
        ensureVisibleTimer.target = objectName
        ensureVisibleTimer.restart()
    }

    Timer {
        id: ensureVisibleTimer
        property var scroll
        property string target
        interval: 50
        onTriggered: {
            const item = root._findChild(scroll.contentItem, target)
            if(!item) return
            const flick = scroll.contentItem
            const top = item.mapToItem(flick.contentItem, 0, 0).y
            const bottom = top + item.height
            if(bottom <= flick.contentY + flick.height && top >= flick.contentY) return
            // the whole row if it fits, else its top
            const y = item.height + 32 < flick.height ? bottom - flick.height + 16 : top - 16
            const maxY = Math.max(0, flick.contentHeight - flick.height)
            flick.contentY = Math.min(maxY, Math.max(0, top < flick.contentY ? top - 16 : y))
        }
    }

    function scrollTo(scroll, objectName) {
        const item = _findChild(scroll.contentItem, objectName)
        if(!item) return
        const flick = scroll.contentItem
        const y = item.mapToItem(flick.contentItem, 0, 0).y
        const maxY = Math.max(0, flick.contentHeight - flick.height)
        flick.contentY = Math.min(maxY, Math.max(0, y - 16))
    }

    function _findChild(item, objectName) {
        for(const child of item.children) {
            if(child.objectName === objectName) return child
            const found = _findChild(child, objectName)
            if(found) return found
        }
        return null
    }

    MaterialSymbols {
        id: syms
    }

    Component {
        id: processDelegate
        ProcessRow {
            // the name: data is looked up, so that updates do not recreate rows
            required property string modelData
            Layout.alignment: Qt.AlignTop
            proc: root.system?.processes[modelData] ?? ({name: modelData, status: '', machine: '',
                                                          category: '', cmd: '', options: {}})
            Layout.fillWidth: true
            expanded: root.expandedProcess === modelData
            muted: !!root.mutedProcesses[modelData]
            showConsoleButton: root.showConsoleButton
            optionValues: root._optionValues[modelData] ?? {}
            statusOf: name => root.system.statusOf(name)
            holdersOf: resource => root._holdersOf(resource, modelData)
            onToggleRequested: root._toggleProcess(modelData)
            onStartRequested: root.processCommand(modelData, 'start', root._optionValues[modelData] ?? {}, false)
            onStopRequested: root.processCommand(modelData, 'stop', {}, false)
            onStopHolderRequested: holder => root.processCommand(holder, 'stop', {}, false)
            onForceStartRequested: {
                forceDialog.target = modelData
                forceDialog.reasons = S.blockedLines(proc)
                forceDialog.open()
            }
            onKillRequested: {
                killDialog.target = modelData
                killDialog.open()
            }
            onMuteToggled: root.muteToggled(modelData)
            onShowInConsoleRequested: root.showInConsole(modelData)
            onEditRequested: root.editProcessRequested(proc)
            onDeleteRequested: root.deleteProcessRequested(modelData)
            onOptionsEdited: values => {
                let next = Object.assign({}, root._optionValues)
                next[modelData] = values
                root._optionValues = next
            }
        }
    }

    Component {
        id: pluginDelegate
        PluginRow {
            required property string modelData
            Layout.alignment: Qt.AlignTop
            plugin: root.system?.plugins[modelData] ?? ({name: modelData, state: '', cpu: -1, period: 0})
            Layout.fillWidth: true
            expanded: root.expandedPlugin === modelData
            onToggleRequested: root._togglePlugin(modelData)
            onStartRequested: root.pluginCommand(modelData, 'start')
            onStopRequested: root.pluginCommand(modelData, 'stop')
            onAbortRequested: root.pluginCommand(modelData, 'abort')
        }
    }

    // kill asks first: it is not a clean stop
    Dialog {
        id: killDialog
        property string target
        parent: Overlay.overlay
        anchors.centerIn: parent
        modal: true
        title: `Kill ${target}?`
        readonly property int _width: Math.min(420, (parent?.width ?? 420) - 32)
        width: _width

        Label {
            width: killDialog._width - killDialog.leftPadding - killDialog.rightPadding
            wrapMode: Text.Wrap
            text: 'The process is terminated at once, without a clean shutdown.'
        }

        footer: DialogButtonBox {
            Button {
                text: 'Cancel'
                flat: true
                DialogButtonBox.buttonRole: DialogButtonBox.RejectRole
            }
            Button {
                text: 'Kill'
                flat: true
                Material.foreground: CommonProperties.colors.statusErr
                DialogButtonBox.buttonRole: DialogButtonBox.AcceptRole
            }
        }

        onAccepted: root.processCommand(target, 'kill', {}, false)
    }

    // force start asks first: two processes will use one resource
    Dialog {
        id: forceDialog
        objectName: 'forceStartDialog'
        property string target
        property var reasons: []
        parent: Overlay.overlay
        anchors.centerIn: parent
        modal: true
        title: `Start ${target} anyway?`
        readonly property int _width: Math.min(420, (parent?.width ?? 420) - 32)
        width: _width

        Label {
            width: forceDialog._width - forceDialog.leftPadding - forceDialog.rightPadding
            wrapMode: Text.Wrap
            // resource names stay as written in the config: no capitals
            text: forceDialog.reasons.join('\n') + '\n\n'
                  + 'Nothing is stopped: both will run and use it at the same time.'
        }

        footer: DialogButtonBox {
            Button {
                text: 'Cancel'
                flat: true
                DialogButtonBox.buttonRole: DialogButtonBox.RejectRole
            }
            Button {
                text: 'Start anyway'
                flat: true
                Material.foreground: CommonProperties.colors.statusWarn
                DialogButtonBox.buttonRole: DialogButtonBox.AcceptRole
            }
        }

        onAccepted: root.processCommand(target, 'start', root._optionValues[target] ?? {}, true)
    }

    // a tab with a count of failures
    component BadgeTab: TabButton {
        id: tab
        property int badge: 0
        contentItem: RowLayout {
            spacing: 6
            Item { Layout.fillWidth: true }
            Label {
                text: tab.text
                font: tab.font
                color: tab.checked ? tab.Material.accent : CommonProperties.colors.secondaryText
            }
            Rectangle {
                visible: tab.badge > 0
                implicitWidth: Math.max(18, badgeLabel.implicitWidth + 10)
                implicitHeight: 18
                radius: 9
                color: CommonProperties.colors.statusErr
                Label {
                    id: badgeLabel
                    anchors.centerIn: parent
                    text: tab.badge
                    font.pixelSize: 11
                    font.bold: true
                    color: '#3b0a0a'
                }
            }
            Item { Layout.fillWidth: true }
        }
        Accessible.name: tab.badge > 0 ? `${tab.text}, ${tab.badge} failed` : tab.text
    }

    // a list section: title, then rows; hidden when empty
    component Section: CollapsibleSection {
        id: section
        // the row names, one per line: a string changes only when the names
        // do, so status and stats updates do not recreate the rows
        property string names
        property alias delegate: repeater.delegate
        property string note
        // narrowest a row gets before the section drops a column
        property int minRowWidth: root.minRowWidth
        visible: repeater.count > 0
        collapsible: true
        summary: repeater.count
        Layout.fillWidth: true
        spacing: 6

        Label {
            visible: section.note !== ''
            text: section.note
            font.pixelSize: 12
            color: CommonProperties.colors.secondaryText
            wrapMode: Text.Wrap
            Layout.fillWidth: true
        }

        // as many columns as fit: rows are compact, the pane is often wide
        GridLayout {
            id: grid
            Layout.fillWidth: true
            columns: Math.max(1, Math.floor((width + columnSpacing) / (section.minRowWidth + columnSpacing)))
            columnSpacing: 8
            rowSpacing: 6
            uniformCellWidths: true

            Repeater {
                id: repeater
                model: section.names === '' ? [] : section.names.split('\n')
            }

            // empty cells complete the first line, so a section with fewer
            // rows than columns keeps rows one column wide
            Repeater {
                model: Math.max(0, grid.columns - repeater.count)
                Item { Layout.fillWidth: true }
            }
        }
    }

    ColumnLayout {

        anchors.fill: parent
        spacing: 0

        ColumnLayout {
            id: header
            Layout.fillWidth: true
            visible: children.length > 0
        }

        TabBar {
            id: tabs
            Layout.fillWidth: true

            BadgeTab {
                objectName: 'processesTab'
                text: 'Processes'
                badge: root.system?.failedProcesses.length ?? 0
            }

            BadgeTab {
                objectName: 'pluginsTab'
                text: 'Plugins'
                badge: root.system?.failedPlugins.length ?? 0
            }
        }

        StackLayout {

            currentIndex: tabs.currentIndex
            Layout.fillWidth: true
            Layout.fillHeight: true

            // processes
            ScrollView {

                id: procScroll
                contentWidth: availableWidth
                clip: true

                ColumnLayout {

                    width: procScroll.availableWidth
                    spacing: 16

                    RowLayout {
                        Layout.fillWidth: true
                        Layout.topMargin: 8
                        Layout.leftMargin: 4
                        spacing: 0

                        TextField {
                            id: processFilter
                            placeholderText: 'Filter by name, machine or category'
                            Layout.fillWidth: true
                        }

                        SmallToolButton {
                            glyph: MaterialSymbolNames.add
                            tip: 'Add custom process'
                            onClicked: root.addProcessRequested()
                        }

                        SmallToolButton {
                            glyph: MaterialSymbolNames.refresh
                            tip: 'Refresh process list'
                            onClicked: root.system.refreshProcessList()
                        }

                        SmallToolButton {
                            id: moreButton
                            glyph: MaterialSymbolNames.moreVert
                            tip: 'More'
                            onClicked: moreMenu.open()

                            Menu {
                                id: moreMenu
                                y: moreButton.height
                                MenuItem {
                                    text: 'Show hidden processes'
                                    checkable: true
                                    checked: root.showHidden
                                    onTriggered: root.showHidden = checked
                                }
                            }
                        }
                    }

                    ColumnLayout {

                        Layout.fillWidth: true
                        Layout.leftMargin: 4
                        Layout.rightMargin: 4
                        Layout.bottomMargin: 16
                        spacing: 16

                        Section {
                            title: 'Killed'
                            titleColor: CommonProperties.colors.statusErr
                            names: root._names(root._processRows(['Killed']))
                            delegate: processDelegate
                        }

                        Section {
                            title: 'Unreachable'
                            note: (root.system?.unreachableMachines ?? [])
                                  .map(m => m.machine).join(', ') + ' not answering'
                            names: root._names(root._processRows(['unknown', '']))
                            delegate: processDelegate
                        }

                        Section {
                            title: 'Running'
                            names: root._names(root._processRows(['Running', 'Waiting', 'Killing']))
                            delegate: processDelegate
                        }

                        Section {
                            title: 'Stopped'
                            names: root._names(root._processRows(['Stopped']))
                            delegate: processDelegate
                        }

                        Button {
                            visible: !root.showHidden && root._hiddenCount > 0
                            text: `Show ${root._hiddenCount} hidden ${root._hiddenCount === 1 ? 'process' : 'processes'}`
                            flat: true
                            onClicked: root.showHidden = true
                        }

                        Label {
                            visible: root._processList.length === 0
                            text: root.system ? 'No processes configured' : ''
                            color: CommonProperties.colors.secondaryText
                            Layout.alignment: Qt.AlignHCenter
                        }

                        Label {
                            visible: root._processList.length > 0 && processFilter.text !== ''
                                     && root._processRows(['Killed', 'unknown', '', 'Running', 'Waiting',
                                                           'Killing', 'Stopped']).length === 0
                            text: 'No process matches the filter'
                            color: CommonProperties.colors.secondaryText
                            Layout.alignment: Qt.AlignHCenter
                        }
                    }
                }
            }

            // plugins
            ScrollView {

                id: pluginScroll
                contentWidth: availableWidth
                clip: true

                ColumnLayout {

                    width: pluginScroll.availableWidth
                    spacing: 16

                    RowLayout {
                        visible: root.robotConnected
                        Layout.fillWidth: true
                        Layout.topMargin: 8
                        Layout.leftMargin: 4
                        spacing: 0

                        TextField {
                            id: pluginFilter
                            placeholderText: 'Filter plugins'
                            Layout.fillWidth: true
                        }

                        SmallToolButton {
                            glyph: MaterialSymbolNames.refresh
                            tip: 'Refresh plugin list'
                            onClicked: root.system.refreshPluginList()
                        }
                    }

                    ColumnLayout {

                        visible: root.robotConnected
                        Layout.fillWidth: true
                        Layout.leftMargin: 4
                        Layout.rightMargin: 4
                        Layout.bottomMargin: 16
                        spacing: 16

                        Section {
                            title: 'Failed'
                            titleColor: CommonProperties.colors.statusErr
                            names: root._names(root._pluginRows(['Aborted', 'InitFailed']))
                            delegate: pluginDelegate
                        }

                        Section {
                            title: 'Running'
                            names: root._names(root._pluginRows(['Running', 'Starting', 'Stopping']))
                            delegate: pluginDelegate
                        }

                        Section {
                            title: 'Stopped'
                            names: root._names(root._pluginRows(['Stopped', 'Initialized', '']))
                            delegate: pluginDelegate
                        }

                        Label {
                            visible: root._pluginList.length === 0
                            text: 'No plugins listed yet'
                            color: CommonProperties.colors.secondaryText
                            Layout.alignment: Qt.AlignHCenter
                        }
                    }

                    // instead of an endless spinner
                    OutlinedCard {

                        visible: !root.robotConnected
                        status: 'off'
                        Layout.fillWidth: true
                        Layout.margins: 4
                        Layout.topMargin: 12
                        padding: 16

                        contentItem: ColumnLayout {
                            spacing: 10
                            Label {
                                text: 'Robot not connected'
                                font.pixelSize: 16
                                font.weight: Font.Medium
                            }
                            Label {
                                text: 'Plugins are listed once xbot2 is running.'
                                color: CommonProperties.colors.secondaryText
                                wrapMode: Text.Wrap
                                Layout.fillWidth: true
                            }
                            Button {
                                text: 'Go to Processes'
                                onClicked: tabs.currentIndex = 0
                            }
                        }
                    }
                }
            }
        }
    }
}
